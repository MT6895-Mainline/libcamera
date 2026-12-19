/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "photo_vk.h"

#include <algorithm>
#include <array>
#include <cstring>

#include "photo.h"
#include "photo_spv.h"
#include "vulkan.h"

namespace libcamera {

namespace {

struct FusionParams {
	int32_t width, height, stride, tile;
	int32_t cols, rows, alternatives;
	float invThreshold;
};
static_assert(sizeof(FusionParams) == 32);

} /* namespace */

struct RubensVulkanFusion::Impl final : RubensVulkanContext {
	Impl()
		: RubensVulkanContext("fusion")
	{
	}

	~Impl()
	{
		if (device && vkDeviceWaitIdle)
			vkDeviceWaitIdle(device);
		for (auto &buf : buffers)
			destroyBuf(buf);
	}

	std::array<RubensGpuBuffer, 3> buffers{};

	bool init()
	{
		constexpr Shader shaders[] = {
			{ fuse_spv, fuse_spv_size, 3, sizeof(FusionParams) },
		};
		return initialize(shaders);
	}

	/* Uploads are sequential. The tone mapper reads luma several times,
	 * so require a CPU-cached result and invalidate it after the fence. */
	bool ensureMapped(RubensGpuBuffer &buf, size_t bytes, bool readback)
	{
		if (buf.capacity >= bytes)
			return true;
		destroyBuf(buf);
		VkBufferCreateInfo info{};
		info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
		info.size = bytes;
		info.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
		if (vkCreateBuffer(device, &info, nullptr, &buf.buffer) != VK_SUCCESS)
			return false;

		VkMemoryRequirements req{};
		vkGetBufferMemoryRequirements(device, buf.buffer, &req);
		VkMemoryPropertyFlags flags = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
			(readback ? VK_MEMORY_PROPERTY_HOST_CACHED_BIT : VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
		uint32_t type = UINT32_MAX;
		for (uint32_t i = 0; i < memoryProperties.memoryTypeCount; ++i) {
			auto props = memoryProperties.memoryTypes[i].propertyFlags;
			if (!(req.memoryTypeBits & (1u << i)) || (props & flags) != flags)
				continue;
			type = i;
			if (props & VK_MEMORY_PROPERTY_HOST_CACHED_BIT)
				break;
		}
		if (type == UINT32_MAX)
			return false;
		VkMemoryAllocateInfo alloc{};
		alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
		alloc.allocationSize = req.size;
		alloc.memoryTypeIndex = type;
		if (vkAllocateMemory(device, &alloc, nullptr, &buf.memory) != VK_SUCCESS ||
		    vkBindBufferMemory(device, buf.buffer, buf.memory, 0) != VK_SUCCESS ||
		    vkMapMemory(device, buf.memory, 0, VK_WHOLE_SIZE, 0, &buf.mapping) != VK_SUCCESS)
			return false;
		buf.capacity = bytes;
		return true;
	}
};

RubensVulkanFusion::RubensVulkanFusion()
	: impl_(std::make_unique<Impl>())
{
}

RubensVulkanFusion::~RubensVulkanFusion() = default;

const float *RubensVulkanFusion::merge(const RubensFusion &burst)
{
	const auto &[size, stride, invThreshold, frames, xs, ys, winY, winUV, origins] = burst;
	int tile = winY.size();
	if ((tile != 64 && tile != 128) || winUV.size() != winY.size() / 2 ||
	    size.width < winY.size() || size.height < winY.size() ||
	    frames.size() < 2 || frames.size() > 12 || !impl_->init())
		return nullptr;

	int cols = xs.size(), rows = ys.size();
	if (origins.size() != size_t(rows) * cols * (frames.size() - 1))
		return nullptr;
	FusionParams params{ int(size.width), int(size.height), int(stride), tile,
			     cols, rows, int(frames.size() - 1), invThreshold };

	/* Match the std430 alignment block in fuse.comp. Buffer ranges are
	 * checked before allocation, including long user-configured bursts. */
	static_assert(sizeof(Point) == 2 * sizeof(int32_t));
	constexpr size_t windows = (128 + 64) * sizeof(float);
	size_t frameBytes = size_t(stride) * size.height * 3 / 2;
	size_t bytes[] = {
		(frameBytes * frames.size() + 3) & ~size_t(3),
		windows + origins.size() * sizeof(Point),
		size_t(size.width) * size.height * 3 / 2 * sizeof(float)
	};
	if (*std::max_element(std::begin(bytes), std::end(bytes)) > impl_->maxRange)
		return nullptr;
	auto &buffers = impl_->buffers;
	VkDescriptorBufferInfo bindings[3]{};
	for (size_t i = 0; i < buffers.size(); ++i) {
		if (!impl_->ensureMapped(buffers[i], bytes[i], i == 2)) {
			impl_->warnOnce("no suitable host-visible storage for photo burst");
			impl_->ready = false;
			for (auto &buffer : buffers)
				impl_->destroyBuf(buffer);
			return nullptr;
		}
		bindings[i] = { buffers[i].buffer, 0, bytes[i] };
	}

	auto *input = static_cast<uint8_t *>(buffers[0].mapping);
	for (size_t i = 0; i < frames.size(); ++i)
		std::memcpy(input + i * frameBytes, frames[i], frameBytes);
	auto *meta = static_cast<uint8_t *>(buffers[1].mapping);
	std::memcpy(meta, winY.data(), winY.size() * sizeof(float));
	std::memcpy(meta + 128 * sizeof(float), winUV.data(), winUV.size() * sizeof(float));
	std::memcpy(meta + windows, origins.data(), origins.size() * sizeof(Point));

	if (!impl_->begin())
		return nullptr;
	impl_->dispatch(impl_->passes[0], params, bindings, (size.width + 15) / 16, (size.height + 15) / 16);
	VkMemoryBarrier barrier{};
	barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
	barrier.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
	barrier.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
	impl_->vkCmdPipelineBarrier(impl_->cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
				    VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &barrier, 0, nullptr, 0, nullptr);
	if (!impl_->submit(2000000000ULL))
		return nullptr;
	VkMappedMemoryRange range{};
	range.sType = VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE;
	range.memory = buffers[2].memory;
	range.size = VK_WHOLE_SIZE;
	if (impl_->vkInvalidateMappedMemoryRanges(impl_->device, 1, &range) != VK_SUCCESS) {
		impl_->warnOnce("cannot read back burst result");
		impl_->ready = false;
		return nullptr;
	}
	return static_cast<const float *>(buffers[2].mapping);
}

} /* namespace libcamera */
