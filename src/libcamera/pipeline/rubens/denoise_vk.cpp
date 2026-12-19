/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "denoise_vk.h"
#include "denoise_motion.h"
#include "vulkan.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <errno.h>
#include <fcntl.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>
#include <unordered_map>
#include <utility>
#include <vector>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include "denoise_spv.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(Rubens)

namespace {

/* Keep in sync with the scalar push constants in shaders/denoise.comp. */
struct PushParams {
	int32_t width;
	int32_t height;
	int32_t stride;
	int32_t uvOffset;
	uint32_t historyOffset;
	int32_t resetHistory;
	int32_t dx;
	int32_t dy;
	float ySpace;
	float yRange;
	float yStrength;
	float yAlpha;
	float yMotion;
	float uvSpace;
	float uvLuma;
	float uvRange;
	float uvStrength;
	float uvAlpha;
	float uvMotion;
};

static_assert(sizeof(PushParams) == 19 * sizeof(uint32_t));

/* Keep in sync with the scalar push constants in shaders/tone.comp. */
struct ToneParams {
	int32_t width;
	int32_t height;
	int32_t stride;
	int32_t uvOffset;
	float toe;
	float lift;
	float sStrength;
	float sharp;
	float saturation;
};

static_assert(sizeof(ToneParams) == 9 * sizeof(uint32_t));

int allocDmaBuf(size_t len, int *outFd)
{
	static constexpr const char *kHeaps[] = {
		"/dev/dma_heap/mtk_mm",
		"/dev/dma_heap/system",
	};
	for (const char *path : kHeaps) {
		int hfd = ::open(path, O_RDWR | O_CLOEXEC);
		if (hfd < 0)
			continue;
		struct dma_heap_allocation_data data = {};
		data.len = len;
		data.fd_flags = O_RDWR | O_CLOEXEC;
		if (::ioctl(hfd, DMA_HEAP_IOCTL_ALLOC, &data) == 0) {
			::close(hfd);
			*outFd = static_cast<int>(data.fd);
			return 0;
		}
		::close(hfd);
	}
	return -errno;
}

void syncDmaBufRead(int fd)
{
	struct dma_buf_sync s = {};
	s.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
	::ioctl(fd, DMA_BUF_IOCTL_SYNC, &s);
	s.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
	::ioctl(fd, DMA_BUF_IOCTL_SYNC, &s);
}

} /* namespace */

struct RubensVulkanDenoise::Impl final : RubensVulkanContext {
	Impl()
		: RubensVulkanContext("3DNR")
	{
	}

	~Impl()
	{
		clearCaches();
		for (auto &buf : hist)
			destroyBuf(buf);
	}

	int modeEnv = 1; /* 0=off, 1=auto adaptive, 2=strong */
	int toneEnv = 1; /* 0=raw copy, 1=balanced tone+sharp+sat, 2=punchy */
	std::array<RubensGpuBuffer, 2> hist{};
	size_t histSize = 0;
	int ping = 0;
	bool hasHistory = false;
	Size lastSize;
	unsigned int lastStride = 0;
	uint64_t lastTimestampNs = 0;
	int lastExp = 0;
	int lastGain = 0;
	RubensMotionGrid motion;

	/* Cache app capture DMA-BUFs keyed by (inode, size). */
	std::unordered_map<uint64_t, RubensGpuBuffer> appCache;

	bool importDmaBuf(int fd, size_t size, VkFlags usage, bool takeFd, RubensGpuBuffer &out)
	{
		VkExternalMemoryBufferCreateInfo extBuf = {};
		extBuf.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO;
		extBuf.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;

		VkBufferCreateInfo bci = {};
		bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
		bci.pNext = &extBuf;
		bci.size = size;
		bci.usage = usage;
		bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;

		VkBuffer buf = VK_NULL_HANDLE;
		if (vkCreateBuffer(device, &bci, nullptr, &buf) != VK_SUCCESS)
			return false;

		VkMemoryRequirements req = {};
		vkGetBufferMemoryRequirements(device, buf, &req);

		VkMemoryFdPropertiesKHR fdProps = {};
		fdProps.sType = VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR;
		if (vkGetMemoryFdPropertiesKHR(device, VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT,
					       fd, &fdProps) != VK_SUCCESS) {
			vkDestroyBuffer(device, buf, nullptr);
			return false;
		}

		const uint32_t memoryTypes = req.memoryTypeBits & fdProps.memoryTypeBits;
		if (!memoryTypes) {
			vkDestroyBuffer(device, buf, nullptr);
			return false;
		}

		int dupFd = ::dup(fd);
		if (dupFd < 0) {
			vkDestroyBuffer(device, buf, nullptr);
			return false;
		}

		VkImportMemoryFdInfoKHR imp = {};
		imp.sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR;
		imp.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;
		imp.fd = dupFd;

		VkMemoryAllocateInfo mai = {};
		mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
		mai.pNext = &imp;
		mai.allocationSize = std::max<VkDeviceSize>(req.size, size);
		mai.memoryTypeIndex = std::countr_zero(memoryTypes);

		VkDeviceMemory mem = VK_NULL_HANDLE;
		if (vkAllocateMemory(device, &mai, nullptr, &mem) != VK_SUCCESS) {
			::close(dupFd);
			vkDestroyBuffer(device, buf, nullptr);
			return false;
		}
		if (vkBindBufferMemory(device, buf, mem, 0) != VK_SUCCESS) {
			vkFreeMemory(device, mem, nullptr);
			vkDestroyBuffer(device, buf, nullptr);
			return false;
		}

		out.buffer = buf;
		out.memory = mem;
		out.ownedFd = takeFd ? fd : -1;
		return true;
	}

	bool ensureHistory(size_t size)
	{
		size_t aligned = (size + 4095) & ~size_t(4095);
		if (histSize == aligned && hist[0].buffer && hist[1].buffer)
			return true;

		if (device)
			vkDeviceWaitIdle(device);
		destroyBuf(hist[0]);
		destroyBuf(hist[1]);
		histSize = 0;
		hasHistory = false;

		for (int i = 0; i < 2; ++i) {
			int fd = -1;
			if (allocDmaBuf(aligned, &fd) != 0)
				return false;
			VkFlags usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
					VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
			if (!importDmaBuf(fd, aligned, usage, true, hist[i])) {
				::close(fd);
				destroyBuf(hist[0]);
				destroyBuf(hist[1]);
				return false;
			}
		}
		histSize = aligned;
		ping = 0;
		return true;
	}

	void clearCaches()
	{
		if (device && vkDeviceWaitIdle)
			vkDeviceWaitIdle(device);
		for (auto &[key, buf] : appCache)
			destroyBuf(buf);
		appCache.clear();
		hasHistory = false;
		lastSize = {};
		lastStride = 0;
		lastTimestampNs = 0;
		lastExp = 0;
		lastGain = 0;
	}

	bool init()
	{
		if (attempted)
			return ready;

		if (const char *env = std::getenv("RUBENS_VULKAN_NR"))
			modeEnv = std::atoi(env);
		if (const char *env = std::getenv("RUBENS_VULKAN_TONE"))
			toneEnv = std::atoi(env);
		if (modeEnv <= 0) {
			attempted = true;
			LOG(Rubens, Info) << "Vulkan 3DNR disabled by RUBENS_VULKAN_NR=0";
			return false;
		}

		static constexpr const char *kDevExts[] = {
			VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME,
			VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME,
			VK_KHR_SHADER_FLOAT16_INT8_EXTENSION_NAME,
		};
		VkPhysicalDeviceShaderFloat16Int8Features f16 = {};
		f16.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SHADER_FLOAT16_INT8_FEATURES;
		f16.shaderFloat16 = VK_TRUE;

		const Shader shaders[] = {
			{ denoise_spv, denoise_spv_size, 3, sizeof(PushParams) },
			{ tone_spv, tone_spv_size, 2, sizeof(ToneParams) },
		};
		return initialize({ shaders, toneEnv > 0 ? 2u : 1u }, kDevExts, &f16);
	}
};

RubensVulkanDenoise::RubensVulkanDenoise() = default;

RubensVulkanDenoise::~RubensVulkanDenoise() = default;

void RubensVulkanDenoise::start()
{
	const char *backend = utils::secure_getenv("RUBENS_NR_BACKEND");
	if (backend && !std::strcmp(backend, "off")) {
		impl_.reset();
		LOG(Rubens, Info) << "Preview denoising disabled by RUBENS_NR_BACKEND";
		return;
	}
	if (backend && *backend && std::strcmp(backend, "vulkan"))
		LOG(Rubens, Warning) << "Unknown RUBENS_NR_BACKEND '" << backend << "', using Vulkan";

	/* Avoid delaying frame-start events with pipeline creation. */
	if (!impl_)
		impl_ = std::make_unique<Impl>();
	impl_->init();
}

void RubensVulkanDenoise::reset()
{
	if (impl_)
		impl_->clearCaches();
}

bool RubensVulkanDenoise::process(int dmaFd, size_t totalBytes, const Size &size,
				  unsigned int stride, uint64_t timestampNs,
				  int exposureLines, int gain, int gainUnity,
				  bool forceReset, const uint8_t *luma)
{
	if (!impl_ || !impl_->ready)
		return false;

	/* Only a completed frame can be the reference for the next call. */
	const bool hadHistory = std::exchange(impl_->hasHistory, false);
	if (dmaFd < 0 || !size.width || !size.height || stride < size.width ||
	    (size.width & 1u) || (size.height & 1u) || (stride & 3u) ||
	    uint64_t(stride) * size.height > INT32_MAX * 2ULL / 3)
		return false;

	const size_t ySize = static_cast<size_t>(stride) * size.height;
	const size_t uvSize = static_cast<size_t>(stride) * (size.height / 2);
	const size_t frameSize = ySize + uvSize;
	if (totalBytes < frameSize)
		return false;

	/* One workgroup covers 32x32 Y and 16x16 UV. Its confidence and
	 * noise estimates share one private word beyond the NV12 image. */
	const uint32_t groupsX = (size.width + 31) / 32;
	const uint32_t groupsY = (size.height + 31) / 32;
	const size_t historySize = frameSize + groupsX * groupsY * sizeof(uint32_t);
	if (!impl_->ensureHistory(historySize)) {
		impl_->warnOnce("history DMA-BUF allocation failed");
		impl_->ready = false;
		return false;
	}

	struct stat st = {};
	if (::fstat(dmaFd, &st) != 0)
		return false;
	const uint64_t key = (static_cast<uint64_t>(st.st_ino) << 1) ^ totalBytes;

	auto it = impl_->appCache.find(key);
	if (it == impl_->appCache.end()) {
		if (impl_->appCache.size() >= 16) {
			impl_->vkDeviceWaitIdle(impl_->device);
			for (auto &[k, b] : impl_->appCache)
				impl_->destroyBuf(b);
			impl_->appCache.clear();
		}
		RubensGpuBuffer imp;
		VkFlags usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
				VK_BUFFER_USAGE_TRANSFER_DST_BIT;
		if (!impl_->importDmaBuf(dmaFd, totalBytes, usage, false, imp)) {
			impl_->warnOnce("app DMA-BUF import failed");
			impl_->ready = false;
			return false;
		}
		it = impl_->appCache.emplace(key, imp).first;
	}

	bool resetHistory = forceReset || !hadHistory ||
			    impl_->lastSize != size || impl_->lastStride != stride;
	float dtScale = 1.0f;
	if (!resetHistory && timestampNs > 0 && impl_->lastTimestampNs > 0) {
		if (timestampNs <= impl_->lastTimestampNs) {
			resetHistory = true;
		} else {
			const float dtMs = static_cast<float>(timestampNs - impl_->lastTimestampNs) / 1e6f;
			if (dtMs > 150.0f) {
				resetHistory = true;
			} else {
				dtScale = std::clamp(dtMs / 33.333f, 0.5f, 3.0f);
			}
		}
	}
	if (!resetHistory && impl_->lastGain > 0 && gain > 0) {
		float gRatio = static_cast<float>(gain) / impl_->lastGain;
		if (gRatio > 1.35f || gRatio < 1.0f / 1.35f)
			resetHistory = true;
	}
	if (!resetHistory && impl_->lastExp > 0 && exposureLines > 0) {
		float eRatio = static_cast<float>(exposureLines) / impl_->lastExp;
		if (eRatio > 1.50f || eRatio < 1.0f / 1.50f)
			resetHistory = true;
	}

	/* Map analogue gain smoothly to spatial and temporal NR strength. */
	const float gainX = (gain > 0 && gainUnity > 0)
		? static_cast<float>(gain) / gainUnity
		: 2.0f;
	float t = (impl_->modeEnv >= 2)
		? 1.0f
		: std::clamp((std::log2(std::max(gainX, 1.0f)) - 0.30f) / 2.6f, 0.0f, 1.0f);

	const float sigmaRY = 4.0f + 3.8f * t;
	const float sigmaYY = 5.0f + 5.0f * t;
	const float sigmaCC = 7.0f + 7.0f * t;
	const float strengthY = 0.20f + 0.32f * t;
	const float strengthUV = 0.30f + 0.35f * t;
	/* Keep temporal decay consistent across variable frame intervals (ref: 30 fps).
	 * Favor stronger static temporal smoothing so spatial range can stay sharp. */
	const float baseAlphaY = 1.0f - std::pow(1.0f - (0.62f - 0.40f * t), dtScale);
	const float baseAlphaUV = 1.0f - std::pow(1.0f - (0.45f - 0.25f * t), dtScale);

	RubensGpuBuffer &currBuf = it->second;
	RubensGpuBuffer &prevBuf = impl_->hist[impl_->ping];
	RubensGpuBuffer &nextBuf = impl_->hist[1 - impl_->ping];

	Point shift{};
	if (luma) {
		struct dma_buf_sync s = {};
		s.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
		if (::ioctl(dmaFd, DMA_BUF_IOCTL_SYNC, &s) < 0)
			LOG(Rubens, Debug) << "Vulkan motion DMA_BUF_IOCTL_SYNC start failed: " << errno;
		shift = impl_->motion.estimate(luma, stride, size, resetHistory);
		s.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
		if (::ioctl(dmaFd, DMA_BUF_IOCTL_SYNC, &s) < 0)
			LOG(Rubens, Debug) << "Vulkan motion DMA_BUF_IOCTL_SYNC end failed: " << errno;
	} else {
		shift = impl_->motion.estimate(nullptr, stride, size, resetHistory);
	}
	PushParams params = {};
	params.width = size.width;
	params.height = size.height;
	params.stride = stride;
	params.uvOffset = ySize;
	params.historyOffset = frameSize / sizeof(uint32_t);
	params.resetHistory = resetHistory;
	params.dx = shift.x;
	params.dy = shift.y;
	params.ySpace = 1.0f / (2.0f * 1.2f * 1.2f);
	params.yRange = 1.0f / (2.0f * sigmaRY * sigmaRY);
	params.yStrength = strengthY;
	params.yAlpha = baseAlphaY;
	params.yMotion = 8.0f + 6.0f * t;
	params.uvSpace = 1.0f / (2.0f * 2.0f * 2.0f);
	params.uvLuma = 1.0f / (2.0f * sigmaYY * sigmaYY);
	params.uvRange = 1.0f / (2.0f * sigmaCC * sigmaCC);
	params.uvStrength = strengthUV;
	params.uvAlpha = baseAlphaUV;
	params.uvMotion = 9.0f + 6.0f * t;

	if (!impl_->begin())
		return false;
	const VkDescriptorBufferInfo inputs[] = {
		{ currBuf.buffer, 0, frameSize },
		{ prevBuf.buffer, 0, historySize },
		{ nextBuf.buffer, 0, historySize },
	};
	impl_->dispatch(impl_->passes[0], params, inputs, groupsX, groupsY);

	/* Publish the image to the copy and the entire history to the next dispatch. */
	VkBufferMemoryBarrier bar = {};
	bar.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
	bar.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
	bar.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT | VK_ACCESS_SHADER_READ_BIT;
	bar.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	bar.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	bar.buffer = nextBuf.buffer;
	bar.offset = 0;
	bar.size = historySize;

	VkBufferMemoryBarrier barIn = {};
	barIn.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
	barIn.srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
	barIn.dstAccessMask = (impl_->toneEnv > 0)
		? VK_ACCESS_SHADER_WRITE_BIT
		: VK_ACCESS_TRANSFER_WRITE_BIT;
	barIn.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	barIn.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	barIn.buffer = currBuf.buffer;
	barIn.offset = 0;
	barIn.size = frameSize;

	VkBufferMemoryBarrier bars[2] = { bar, barIn };
	impl_->vkCmdPipelineBarrier(impl_->cmd,
				    VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
				    VK_PIPELINE_STAGE_TRANSFER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
				    0, 0, nullptr, 2, bars, 0, nullptr);

	if (impl_->toneEnv > 0) {
		const bool punchy = impl_->toneEnv >= 2;
		ToneParams tp = {};
		tp.width = size.width;
		tp.height = size.height;
		tp.stride = stride;
		tp.uvOffset = ySize;
		tp.toe = punchy ? 0.035f : 0.025f;
		tp.lift = punchy ? 0.14f : 0.10f;
		tp.sStrength = punchy ? 0.36f : 0.26f;
		tp.sharp = punchy ? 0.60f : 0.50f;
		tp.saturation = punchy ? 1.18f : 1.13f;

		const VkDescriptorBufferInfo toneBuffers[] = {
			{ nextBuf.buffer, 0, frameSize },
			{ currBuf.buffer, 0, frameSize },
		};
		impl_->dispatch(impl_->passes[1], tp, toneBuffers, groupsX, groupsY);
	} else {
		VkBufferCopy region = { 0, 0, frameSize };
		impl_->vkCmdCopyBuffer(impl_->cmd, nextBuf.buffer, currBuf.buffer, 1, &region);
	}

	if (!impl_->submit(200000000ULL))
		return false;

	syncDmaBufRead(dmaFd);

	impl_->ping = 1 - impl_->ping;
	impl_->hasHistory = true;
	impl_->lastSize = size;
	impl_->lastStride = stride;
	impl_->lastTimestampNs = timestampNs;
	impl_->lastExp = exposureLines;
	impl_->lastGain = gain;
	return true;
}

} /* namespace libcamera */
