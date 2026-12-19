/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Streaming Vulkan 3DNR for Rubens NV12 preview buffers.
 *
 * Uses minimal inline Vulkan 1.1 ABI declarations and dlopen("libvulkan.so.1")
 * so libcamera has no new build-time or link-time Vulkan dependencies.
 */

#include "denoise_vk.h"
#include "denoise_motion.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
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

#include "denoise_spv.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(Rubens)

namespace {

/* --- Minimal Vulkan 1.1 + external_memory_fd/dma_buf + float16 ABI --- */

using VkResult = int32_t;
using VkFlags = uint32_t;
using VkBool32 = uint32_t;
using VkDeviceSize = uint64_t;
using VkStructureType = uint32_t;

using VkInstance = struct VkInstance_T *;
using VkPhysicalDevice = struct VkPhysicalDevice_T *;
using VkDevice = struct VkDevice_T *;
using VkQueue = struct VkQueue_T *;
using VkCommandBuffer = struct VkCommandBuffer_T *;

using VkBuffer = uint64_t;
using VkDeviceMemory = uint64_t;
using VkShaderModule = uint64_t;
using VkDescriptorSetLayout = uint64_t;
using VkPipelineLayout = uint64_t;
using VkPipeline = uint64_t;
using VkPipelineCache = uint64_t;
using VkDescriptorPool = uint64_t;
using VkDescriptorSet = uint64_t;
using VkCommandPool = uint64_t;
using VkFence = uint64_t;

static constexpr VkResult VK_SUCCESS = 0;
static constexpr VkBool32 VK_TRUE = 1;
static constexpr uint64_t VK_NULL_HANDLE_U64 = 0;
static constexpr uint32_t VK_API_VERSION_1_1 = (1u << 22) | (1u << 12);

static constexpr VkStructureType VK_STRUCTURE_TYPE_APPLICATION_INFO = 0;
static constexpr VkStructureType VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO = 1;
static constexpr VkStructureType VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO = 2;
static constexpr VkStructureType VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO = 3;
static constexpr VkStructureType VK_STRUCTURE_TYPE_SUBMIT_INFO = 4;
static constexpr VkStructureType VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO = 5;
static constexpr VkStructureType VK_STRUCTURE_TYPE_FENCE_CREATE_INFO = 8;
static constexpr VkStructureType VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO = 12;
static constexpr VkStructureType VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO = 16;
static constexpr VkStructureType VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO = 18;
static constexpr VkStructureType VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO = 29;
static constexpr VkStructureType VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO = 30;
static constexpr VkStructureType VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO = 32;
static constexpr VkStructureType VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO = 33;
static constexpr VkStructureType VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO = 34;
static constexpr VkStructureType VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET = 35;
static constexpr VkStructureType VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO = 39;
static constexpr VkStructureType VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO = 40;
static constexpr VkStructureType VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO = 42;
static constexpr VkStructureType VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER = 44;
static constexpr VkStructureType VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SHADER_FLOAT16_INT8_FEATURES = 1000082000;
static constexpr VkStructureType VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO = 1000072001;
static constexpr VkStructureType VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR = 1000074000;
static constexpr VkStructureType VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR = 1000074001;

static constexpr uint32_t VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU = 1;
static constexpr uint32_t VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU = 2;
static constexpr VkFlags VK_QUEUE_COMPUTE_BIT = 0x00000002;
static constexpr VkFlags VK_BUFFER_USAGE_TRANSFER_SRC_BIT = 0x00000001;
static constexpr VkFlags VK_BUFFER_USAGE_TRANSFER_DST_BIT = 0x00000002;
static constexpr VkFlags VK_BUFFER_USAGE_STORAGE_BUFFER_BIT = 0x00000020;
static constexpr uint32_t VK_SHARING_MODE_EXCLUSIVE = 0;
static constexpr uint32_t VK_DESCRIPTOR_TYPE_STORAGE_BUFFER = 7;
static constexpr VkFlags VK_SHADER_STAGE_COMPUTE_BIT = 0x00000020;
static constexpr uint32_t VK_PIPELINE_BIND_POINT_COMPUTE = 1;
static constexpr VkFlags VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT = 0x00000002;
static constexpr uint32_t VK_COMMAND_BUFFER_LEVEL_PRIMARY = 0;
static constexpr VkFlags VK_PIPELINE_STAGE_TRANSFER_BIT = 0x00001000;
static constexpr VkFlags VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT = 0x00000800;
static constexpr VkFlags VK_ACCESS_SHADER_READ_BIT = 0x00000020;
static constexpr VkFlags VK_ACCESS_SHADER_WRITE_BIT = 0x00000040;
static constexpr VkFlags VK_ACCESS_TRANSFER_READ_BIT = 0x00000800;
static constexpr VkFlags VK_ACCESS_TRANSFER_WRITE_BIT = 0x00001000;
static constexpr VkFlags VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT = 0x00000200;
static constexpr uint32_t VK_QUEUE_FAMILY_IGNORED = ~0u;

struct VkApplicationInfo {
	VkStructureType sType;
	const void *pNext;
	const char *pApplicationName;
	uint32_t applicationVersion;
	const char *pEngineName;
	uint32_t engineVersion;
	uint32_t apiVersion;
};

struct VkInstanceCreateInfo {
	VkStructureType sType;
	const void *pNext;
	VkFlags flags;
	const VkApplicationInfo *pApplicationInfo;
	uint32_t enabledLayerCount;
	const char *const *ppEnabledLayerNames;
	uint32_t enabledExtensionCount;
	const char *const *ppEnabledExtensionNames;
};

struct VkDeviceQueueCreateInfo {
	VkStructureType sType;
	const void *pNext;
	VkFlags flags;
	uint32_t queueFamilyIndex;
	uint32_t queueCount;
	const float *pQueuePriorities;
};

struct VkDeviceCreateInfo {
	VkStructureType sType;
	const void *pNext;
	VkFlags flags;
	uint32_t queueCreateInfoCount;
	const VkDeviceQueueCreateInfo *pQueueCreateInfos;
	uint32_t enabledLayerCount;
	const char *const *ppEnabledLayerNames;
	uint32_t enabledExtensionCount;
	const char *const *ppEnabledExtensionNames;
	const void *pEnabledFeatures;
};

struct VkPhysicalDeviceShaderFloat16Int8Features {
	VkStructureType sType;
	void *pNext;
	VkBool32 shaderFloat16;
	VkBool32 shaderInt8;
};

struct VkPhysicalDevicePropertiesHead {
	uint32_t apiVersion;
	uint32_t driverVersion;
	uint32_t vendorID;
	uint32_t deviceID;
	uint32_t deviceType;
	char deviceName[256];
	uint8_t pipelineCacheUUID[16];
	uint8_t limitsAndSparse[4096]; /* oversized padding for safety */
};

struct VkExtent3D {
	uint32_t width;
	uint32_t height;
	uint32_t depth;
};

struct VkQueueFamilyProperties {
	VkFlags queueFlags;
	uint32_t queueCount;
	uint32_t timestampValidBits;
	VkExtent3D minImageTransferGranularity;
};

struct VkExtensionProperties {
	char extensionName[256];
	uint32_t specVersion;
};

struct VkMemoryType {
	VkFlags propertyFlags;
	uint32_t heapIndex;
};

struct VkMemoryHeap {
	VkDeviceSize size;
	VkFlags flags;
};

struct VkPhysicalDeviceMemoryProperties {
	uint32_t memoryTypeCount;
	VkMemoryType memoryTypes[32];
	uint32_t memoryHeapCount;
	VkMemoryHeap memoryHeaps[16];
};

struct VkMemoryRequirements {
	VkDeviceSize size;
	VkDeviceSize alignment;
	uint32_t memoryTypeBits;
};

struct VkExternalMemoryBufferCreateInfo {
	VkStructureType sType;
	const void *pNext;
	VkFlags handleTypes;
};

struct VkBufferCreateInfo {
	VkStructureType sType;
	const void *pNext;
	VkFlags flags;
	VkDeviceSize size;
	VkFlags usage;
	uint32_t sharingMode;
	uint32_t queueFamilyIndexCount;
	const uint32_t *pQueueFamilyIndices;
};

struct VkMemoryFdPropertiesKHR {
	VkStructureType sType;
	void *pNext;
	uint32_t memoryTypeBits;
};

struct VkImportMemoryFdInfoKHR {
	VkStructureType sType;
	const void *pNext;
	VkFlags handleType;
	int fd;
};

struct VkMemoryAllocateInfo {
	VkStructureType sType;
	const void *pNext;
	VkDeviceSize allocationSize;
	uint32_t memoryTypeIndex;
};

struct VkShaderModuleCreateInfo {
	VkStructureType sType;
	const void *pNext;
	VkFlags flags;
	size_t codeSize;
	const uint32_t *pCode;
};

struct VkDescriptorSetLayoutBinding {
	uint32_t binding;
	uint32_t descriptorType;
	uint32_t descriptorCount;
	VkFlags stageFlags;
	const void *pImmutableSamplers;
};

struct VkDescriptorSetLayoutCreateInfo {
	VkStructureType sType;
	const void *pNext;
	VkFlags flags;
	uint32_t bindingCount;
	const VkDescriptorSetLayoutBinding *pBindings;
};

struct VkPushConstantRange {
	VkFlags stageFlags;
	uint32_t offset;
	uint32_t size;
};

struct VkPipelineLayoutCreateInfo {
	VkStructureType sType;
	const void *pNext;
	VkFlags flags;
	uint32_t setLayoutCount;
	const VkDescriptorSetLayout *pSetLayouts;
	uint32_t pushConstantRangeCount;
	const VkPushConstantRange *pPushConstantRanges;
};

struct VkPipelineShaderStageCreateInfo {
	VkStructureType sType;
	const void *pNext;
	VkFlags flags;
	VkFlags stage;
	VkShaderModule module;
	const char *pName;
	const void *pSpecializationInfo;
};

struct VkComputePipelineCreateInfo {
	VkStructureType sType;
	const void *pNext;
	VkFlags flags;
	VkPipelineShaderStageCreateInfo stage;
	VkPipelineLayout layout;
	VkPipeline basePipelineHandle;
	int32_t basePipelineIndex;
};

struct VkDescriptorPoolSize {
	uint32_t type;
	uint32_t descriptorCount;
};

struct VkDescriptorPoolCreateInfo {
	VkStructureType sType;
	const void *pNext;
	VkFlags flags;
	uint32_t maxSets;
	uint32_t poolSizeCount;
	const VkDescriptorPoolSize *pPoolSizes;
};

struct VkDescriptorSetAllocateInfo {
	VkStructureType sType;
	const void *pNext;
	VkDescriptorPool descriptorPool;
	uint32_t descriptorSetCount;
	const VkDescriptorSetLayout *pSetLayouts;
};

struct VkDescriptorBufferInfo {
	VkBuffer buffer;
	VkDeviceSize offset;
	VkDeviceSize range;
};

struct VkWriteDescriptorSet {
	VkStructureType sType;
	const void *pNext;
	VkDescriptorSet dstSet;
	uint32_t dstBinding;
	uint32_t dstArrayElement;
	uint32_t descriptorCount;
	uint32_t descriptorType;
	const void *pImageInfo;
	const VkDescriptorBufferInfo *pBufferInfo;
	const void *pTexelBufferView;
};

struct VkCommandPoolCreateInfo {
	VkStructureType sType;
	const void *pNext;
	VkFlags flags;
	uint32_t queueFamilyIndex;
};

struct VkCommandBufferAllocateInfo {
	VkStructureType sType;
	const void *pNext;
	VkCommandPool commandPool;
	uint32_t level;
	uint32_t commandBufferCount;
};

struct VkCommandBufferBeginInfo {
	VkStructureType sType;
	const void *pNext;
	VkFlags flags;
	const void *pInheritanceInfo;
};

struct VkBufferMemoryBarrier {
	VkStructureType sType;
	const void *pNext;
	VkFlags srcAccessMask;
	VkFlags dstAccessMask;
	uint32_t srcQueueFamilyIndex;
	uint32_t dstQueueFamilyIndex;
	VkBuffer buffer;
	VkDeviceSize offset;
	VkDeviceSize size;
};

struct VkBufferCopy {
	VkDeviceSize srcOffset;
	VkDeviceSize dstOffset;
	VkDeviceSize size;
};

struct VkFenceCreateInfo {
	VkStructureType sType;
	const void *pNext;
	VkFlags flags;
};

struct VkSubmitInfo {
	VkStructureType sType;
	const void *pNext;
	uint32_t waitSemaphoreCount;
	const void *pWaitSemaphores;
	const VkFlags *pWaitDstStageMask;
	uint32_t commandBufferCount;
	const VkCommandBuffer *pCommandBuffers;
	uint32_t signalSemaphoreCount;
	const void *pSignalSemaphores;
};

using PFN_vkVoidFunction = void (*)();
using PFN_vkGetInstanceProcAddr = PFN_vkVoidFunction (*)(VkInstance, const char *);
using PFN_vkGetDeviceProcAddr = PFN_vkVoidFunction (*)(VkDevice, const char *);
using PFN_vkCreateInstance = VkResult (*)(const VkInstanceCreateInfo *, const void *, VkInstance *);
using PFN_vkDestroyInstance = void (*)(VkInstance, const void *);
using PFN_vkEnumeratePhysicalDevices = VkResult (*)(VkInstance, uint32_t *, VkPhysicalDevice *);
using PFN_vkGetPhysicalDeviceProperties = void (*)(VkPhysicalDevice, void *);
using PFN_vkGetPhysicalDeviceQueueFamilyProperties = void (*)(VkPhysicalDevice, uint32_t *, VkQueueFamilyProperties *);
using PFN_vkGetPhysicalDeviceMemoryProperties = void (*)(VkPhysicalDevice, VkPhysicalDeviceMemoryProperties *);
using PFN_vkEnumerateDeviceExtensionProperties = VkResult (*)(VkPhysicalDevice, const char *, uint32_t *, VkExtensionProperties *);
using PFN_vkCreateDevice = VkResult (*)(VkPhysicalDevice, const VkDeviceCreateInfo *, const void *, VkDevice *);
using PFN_vkDestroyDevice = void (*)(VkDevice, const void *);
using PFN_vkGetDeviceQueue = void (*)(VkDevice, uint32_t, uint32_t, VkQueue *);
using PFN_vkCreateBuffer = VkResult (*)(VkDevice, const VkBufferCreateInfo *, const void *, VkBuffer *);
using PFN_vkDestroyBuffer = void (*)(VkDevice, VkBuffer, const void *);
using PFN_vkGetBufferMemoryRequirements = void (*)(VkDevice, VkBuffer, VkMemoryRequirements *);
using PFN_vkGetMemoryFdPropertiesKHR = VkResult (*)(VkDevice, VkFlags, int, VkMemoryFdPropertiesKHR *);
using PFN_vkAllocateMemory = VkResult (*)(VkDevice, const VkMemoryAllocateInfo *, const void *, VkDeviceMemory *);
using PFN_vkFreeMemory = void (*)(VkDevice, VkDeviceMemory, const void *);
using PFN_vkBindBufferMemory = VkResult (*)(VkDevice, VkBuffer, VkDeviceMemory, VkDeviceSize);
using PFN_vkCreateShaderModule = VkResult (*)(VkDevice, const VkShaderModuleCreateInfo *, const void *, VkShaderModule *);
using PFN_vkDestroyShaderModule = void (*)(VkDevice, VkShaderModule, const void *);
using PFN_vkCreateDescriptorSetLayout = VkResult (*)(VkDevice, const VkDescriptorSetLayoutCreateInfo *, const void *, VkDescriptorSetLayout *);
using PFN_vkDestroyDescriptorSetLayout = void (*)(VkDevice, VkDescriptorSetLayout, const void *);
using PFN_vkCreatePipelineLayout = VkResult (*)(VkDevice, const VkPipelineLayoutCreateInfo *, const void *, VkPipelineLayout *);
using PFN_vkDestroyPipelineLayout = void (*)(VkDevice, VkPipelineLayout, const void *);
using PFN_vkCreateComputePipelines = VkResult (*)(VkDevice, VkPipelineCache, uint32_t, const VkComputePipelineCreateInfo *, const void *, VkPipeline *);
using PFN_vkDestroyPipeline = void (*)(VkDevice, VkPipeline, const void *);
using PFN_vkCreateDescriptorPool = VkResult (*)(VkDevice, const VkDescriptorPoolCreateInfo *, const void *, VkDescriptorPool *);
using PFN_vkDestroyDescriptorPool = void (*)(VkDevice, VkDescriptorPool, const void *);
using PFN_vkAllocateDescriptorSets = VkResult (*)(VkDevice, const VkDescriptorSetAllocateInfo *, VkDescriptorSet *);
using PFN_vkUpdateDescriptorSets = void (*)(VkDevice, uint32_t, const VkWriteDescriptorSet *, uint32_t, const void *);
using PFN_vkCreateCommandPool = VkResult (*)(VkDevice, const VkCommandPoolCreateInfo *, const void *, VkCommandPool *);
using PFN_vkDestroyCommandPool = void (*)(VkDevice, VkCommandPool, const void *);
using PFN_vkAllocateCommandBuffers = VkResult (*)(VkDevice, const VkCommandBufferAllocateInfo *, VkCommandBuffer *);
using PFN_vkBeginCommandBuffer = VkResult (*)(VkCommandBuffer, const VkCommandBufferBeginInfo *);
using PFN_vkEndCommandBuffer = VkResult (*)(VkCommandBuffer);
using PFN_vkResetCommandBuffer = VkResult (*)(VkCommandBuffer, VkFlags);
using PFN_vkCmdBindPipeline = void (*)(VkCommandBuffer, uint32_t, VkPipeline);
using PFN_vkCmdBindDescriptorSets = void (*)(VkCommandBuffer, uint32_t, VkPipelineLayout, uint32_t, uint32_t, const VkDescriptorSet *, uint32_t, const uint32_t *);
using PFN_vkCmdPushConstants = void (*)(VkCommandBuffer, VkPipelineLayout, VkFlags, uint32_t, uint32_t, const void *);
using PFN_vkCmdDispatch = void (*)(VkCommandBuffer, uint32_t, uint32_t, uint32_t);
using PFN_vkCmdPipelineBarrier = void (*)(VkCommandBuffer, VkFlags, VkFlags, VkFlags, uint32_t, const void *, uint32_t, const VkBufferMemoryBarrier *, uint32_t, const void *);
using PFN_vkCmdCopyBuffer = void (*)(VkCommandBuffer, VkBuffer, VkBuffer, uint32_t, const VkBufferCopy *);
using PFN_vkCreateFence = VkResult (*)(VkDevice, const VkFenceCreateInfo *, const void *, VkFence *);
using PFN_vkDestroyFence = void (*)(VkDevice, VkFence, const void *);
using PFN_vkResetFences = VkResult (*)(VkDevice, uint32_t, const VkFence *);
using PFN_vkWaitForFences = VkResult (*)(VkDevice, uint32_t, const VkFence *, VkBool32, uint64_t);
using PFN_vkQueueSubmit = VkResult (*)(VkQueue, uint32_t, const VkSubmitInfo *, VkFence);
using PFN_vkDeviceWaitIdle = VkResult (*)(VkDevice);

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

uint32_t findMemType(const VkPhysicalDeviceMemoryProperties &props,
		     uint32_t bits, VkFlags req)
{
	for (uint32_t i = 0; i < props.memoryTypeCount; ++i) {
		if ((bits & (1u << i)) &&
		    (props.memoryTypes[i].propertyFlags & req) == req)
			return i;
	}
	return UINT32_MAX;
}

bool hasExt(const std::vector<VkExtensionProperties> &exts, const char *name)
{
	return std::any_of(exts.begin(), exts.end(), [name](const auto &e) {
		return std::strcmp(e.extensionName, name) == 0;
	});
}

void syncDmaBufRead(int fd)
{
	struct dma_buf_sync s = {};
	s.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
	::ioctl(fd, DMA_BUF_IOCTL_SYNC, &s);
	s.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
	::ioctl(fd, DMA_BUF_IOCTL_SYNC, &s);
}

struct ImportedBuf {
	VkBuffer buffer = VK_NULL_HANDLE_U64;
	VkDeviceMemory memory = VK_NULL_HANDLE_U64;
	size_t size = 0;
	int ownedFd = -1;
};

} /* namespace */

struct RubensVulkanDenoise::Impl {
	int modeEnv = 1; /* 0=off, 1=auto adaptive, 2=strong */
	int toneEnv = 1; /* 0=raw copy, 1=balanced tone+sharp+sat, 2=punchy */
	bool attempted = false;
	bool ready = false;
	bool warned = false;

	void *dl = nullptr;
	VkInstance instance = nullptr;
	VkPhysicalDevice phys = nullptr;
	VkDevice device = nullptr;
	VkQueue queue = nullptr;
	uint32_t qf = UINT32_MAX;
	VkPhysicalDeviceMemoryProperties memProps = {};

	VkDescriptorSetLayout dsl = VK_NULL_HANDLE_U64;
	VkPipelineLayout pl = VK_NULL_HANDLE_U64;
	VkShaderModule shader = VK_NULL_HANDLE_U64;
	VkPipeline pipeline = VK_NULL_HANDLE_U64;
	VkDescriptorPool dp = VK_NULL_HANDLE_U64;
	VkDescriptorSet ds = VK_NULL_HANDLE_U64;
	VkDescriptorSetLayout toneDsl = VK_NULL_HANDLE_U64;
	VkPipelineLayout tonePl = VK_NULL_HANDLE_U64;
	VkShaderModule toneShader = VK_NULL_HANDLE_U64;
	VkPipeline tonePipeline = VK_NULL_HANDLE_U64;
	VkDescriptorSet toneDs = VK_NULL_HANDLE_U64;
	VkCommandPool cmdPool = VK_NULL_HANDLE_U64;
	VkCommandBuffer cmd = nullptr;
	VkFence fence = VK_NULL_HANDLE_U64;

	PFN_vkDestroyInstance vkDestroyInstance = nullptr;
	PFN_vkDestroyDevice vkDestroyDevice = nullptr;
	PFN_vkCreateBuffer vkCreateBuffer = nullptr;
	PFN_vkDestroyBuffer vkDestroyBuffer = nullptr;
	PFN_vkGetBufferMemoryRequirements vkGetBufferMemoryRequirements = nullptr;
	PFN_vkGetMemoryFdPropertiesKHR vkGetMemoryFdPropertiesKHR = nullptr;
	PFN_vkAllocateMemory vkAllocateMemory = nullptr;
	PFN_vkFreeMemory vkFreeMemory = nullptr;
	PFN_vkBindBufferMemory vkBindBufferMemory = nullptr;
	PFN_vkDestroyShaderModule vkDestroyShaderModule = nullptr;
	PFN_vkDestroyDescriptorSetLayout vkDestroyDescriptorSetLayout = nullptr;
	PFN_vkDestroyPipelineLayout vkDestroyPipelineLayout = nullptr;
	PFN_vkDestroyPipeline vkDestroyPipeline = nullptr;
	PFN_vkDestroyDescriptorPool vkDestroyDescriptorPool = nullptr;
	PFN_vkUpdateDescriptorSets vkUpdateDescriptorSets = nullptr;
	PFN_vkDestroyCommandPool vkDestroyCommandPool = nullptr;
	PFN_vkBeginCommandBuffer vkBeginCommandBuffer = nullptr;
	PFN_vkEndCommandBuffer vkEndCommandBuffer = nullptr;
	PFN_vkResetCommandBuffer vkResetCommandBuffer = nullptr;
	PFN_vkCmdBindPipeline vkCmdBindPipeline = nullptr;
	PFN_vkCmdBindDescriptorSets vkCmdBindDescriptorSets = nullptr;
	PFN_vkCmdPushConstants vkCmdPushConstants = nullptr;
	PFN_vkCmdDispatch vkCmdDispatch = nullptr;
	PFN_vkCmdPipelineBarrier vkCmdPipelineBarrier = nullptr;
	PFN_vkCmdCopyBuffer vkCmdCopyBuffer = nullptr;
	PFN_vkDestroyFence vkDestroyFence = nullptr;
	PFN_vkResetFences vkResetFences = nullptr;
	PFN_vkWaitForFences vkWaitForFences = nullptr;
	PFN_vkQueueSubmit vkQueueSubmit = nullptr;
	PFN_vkDeviceWaitIdle vkDeviceWaitIdle = nullptr;

	std::array<ImportedBuf, 2> hist{};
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
	std::unordered_map<uint64_t, ImportedBuf> appCache;

	void warnOnce(const std::string &msg)
	{
		if (!warned) {
			warned = true;
			LOG(Rubens, Warning) << "Vulkan 3DNR disabled: " << msg;
		}
	}

	void destroyBuf(ImportedBuf &b)
	{
		if (device) {
			if (b.buffer)
				vkDestroyBuffer(device, b.buffer, nullptr);
			if (b.memory)
				vkFreeMemory(device, b.memory, nullptr);
		}
		if (b.ownedFd >= 0)
			::close(b.ownedFd);
		b = {};
	}

	bool importDmaBuf(int fd, size_t size, VkFlags usage, bool takeFd, ImportedBuf &out)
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

		VkBuffer buf = VK_NULL_HANDLE_U64;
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

		uint32_t mt = findMemType(memProps, req.memoryTypeBits & fdProps.memoryTypeBits, 0);
		if (mt == UINT32_MAX) {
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
		mai.memoryTypeIndex = mt;

		VkDeviceMemory mem = VK_NULL_HANDLE_U64;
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
		out.size = size;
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
		if (device && ready)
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
		attempted = true;

		if (const char *env = std::getenv("RUBENS_VULKAN_NR"))
			modeEnv = std::atoi(env);
		if (const char *env = std::getenv("RUBENS_VULKAN_TONE"))
			toneEnv = std::atoi(env);
		if (modeEnv <= 0) {
			LOG(Rubens, Info) << "Vulkan 3DNR disabled by RUBENS_VULKAN_NR=0";
			return false;
		}

		dl = ::dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);
		if (!dl) {
			warnOnce("libvulkan.so.1 not found");
			return false;
		}

		auto gipa = reinterpret_cast<PFN_vkGetInstanceProcAddr>(
			::dlsym(dl, "vkGetInstanceProcAddr"));
		if (!gipa) {
			warnOnce("vkGetInstanceProcAddr missing");
			return false;
		}

		auto vkCreateInstance = reinterpret_cast<PFN_vkCreateInstance>(
			gipa(nullptr, "vkCreateInstance"));
		if (!vkCreateInstance) {
			warnOnce("vkCreateInstance missing");
			return false;
		}

		VkApplicationInfo app = {};
		app.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
		app.pApplicationName = "libcamera-rubens-3dnr";
		app.apiVersion = VK_API_VERSION_1_1;

		VkInstanceCreateInfo ici = {};
		ici.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
		ici.pApplicationInfo = &app;

		if (vkCreateInstance(&ici, nullptr, &instance) != VK_SUCCESS) {
			warnOnce("vkCreateInstance failed");
			return false;
		}

#define LOAD_I(fn) auto fn = reinterpret_cast<PFN_##fn>(gipa(instance, #fn))
		vkDestroyInstance = reinterpret_cast<PFN_vkDestroyInstance>(gipa(instance, "vkDestroyInstance"));
		LOAD_I(vkEnumeratePhysicalDevices);
		LOAD_I(vkGetPhysicalDeviceProperties);
		LOAD_I(vkGetPhysicalDeviceQueueFamilyProperties);
		LOAD_I(vkGetPhysicalDeviceMemoryProperties);
		LOAD_I(vkEnumerateDeviceExtensionProperties);
		LOAD_I(vkCreateDevice);
		LOAD_I(vkGetDeviceProcAddr);
#undef LOAD_I

		uint32_t gpuCount = 0;
		if (vkEnumeratePhysicalDevices(instance, &gpuCount, nullptr) != VK_SUCCESS || !gpuCount) {
			warnOnce("no Vulkan physical device");
			return false;
		}
		std::vector<VkPhysicalDevice> gpus(gpuCount);
		if (vkEnumeratePhysicalDevices(instance, &gpuCount, gpus.data()) != VK_SUCCESS) {
			warnOnce("vkEnumeratePhysicalDevices failed");
			return false;
		}

		VkPhysicalDevicePropertiesHead props = {};
		for (VkPhysicalDevice g : gpus) {
			VkPhysicalDevicePropertiesHead p = {};
			vkGetPhysicalDeviceProperties(g, &p);
			if (p.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU ||
			    p.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
				phys = g;
				props = p;
				break;
			}
		}
		if (!phys) {
			warnOnce("no hardware GPU device (skipping software Vulkan)");
			return false;
		}

		uint32_t qfCount = 0;
		vkGetPhysicalDeviceQueueFamilyProperties(phys, &qfCount, nullptr);
		std::vector<VkQueueFamilyProperties> qfs(qfCount);
		vkGetPhysicalDeviceQueueFamilyProperties(phys, &qfCount, qfs.data());
		for (uint32_t i = 0; i < qfCount; ++i) {
			if (qfs[i].queueFlags & VK_QUEUE_COMPUTE_BIT) {
				qf = i;
				break;
			}
		}
		if (qf == UINT32_MAX) {
			warnOnce("no Vulkan compute queue");
			return false;
		}

		uint32_t extCount = 0;
		vkEnumerateDeviceExtensionProperties(phys, nullptr, &extCount, nullptr);
		std::vector<VkExtensionProperties> exts(extCount);
		vkEnumerateDeviceExtensionProperties(phys, nullptr, &extCount, exts.data());

		if (!hasExt(exts, "VK_KHR_external_memory_fd") ||
		    !hasExt(exts, "VK_EXT_external_memory_dma_buf") ||
		    !hasExt(exts, "VK_KHR_shader_float16_int8")) {
			warnOnce("required dma_buf/float16 extensions missing");
			return false;
		}

		static constexpr const char *kDevExts[] = {
			"VK_KHR_external_memory_fd",
			"VK_EXT_external_memory_dma_buf",
			"VK_KHR_shader_float16_int8",
		};
		VkPhysicalDeviceShaderFloat16Int8Features f16 = {};
		f16.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SHADER_FLOAT16_INT8_FEATURES;
		f16.shaderFloat16 = VK_TRUE;

		float prio = 1.0f;
		VkDeviceQueueCreateInfo qci = {};
		qci.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
		qci.queueFamilyIndex = qf;
		qci.queueCount = 1;
		qci.pQueuePriorities = &prio;

		VkDeviceCreateInfo dci = {};
		dci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
		dci.pNext = &f16;
		dci.queueCreateInfoCount = 1;
		dci.pQueueCreateInfos = &qci;
		dci.enabledExtensionCount = 3;
		dci.ppEnabledExtensionNames = kDevExts;

		if (vkCreateDevice(phys, &dci, nullptr, &device) != VK_SUCCESS) {
			warnOnce("vkCreateDevice failed");
			return false;
		}

		vkGetPhysicalDeviceMemoryProperties(phys, &memProps);

#define LOAD_D(fn) fn = reinterpret_cast<PFN_##fn>(vkGetDeviceProcAddr(device, #fn))
		LOAD_D(vkDestroyDevice);
		LOAD_D(vkCreateBuffer);
		LOAD_D(vkDestroyBuffer);
		LOAD_D(vkGetBufferMemoryRequirements);
		LOAD_D(vkGetMemoryFdPropertiesKHR);
		LOAD_D(vkAllocateMemory);
		LOAD_D(vkFreeMemory);
		LOAD_D(vkBindBufferMemory);
		LOAD_D(vkDestroyShaderModule);
		LOAD_D(vkDestroyDescriptorSetLayout);
		LOAD_D(vkDestroyPipelineLayout);
		LOAD_D(vkDestroyPipeline);
		LOAD_D(vkDestroyDescriptorPool);
		LOAD_D(vkUpdateDescriptorSets);
		LOAD_D(vkDestroyCommandPool);
		LOAD_D(vkBeginCommandBuffer);
		LOAD_D(vkEndCommandBuffer);
		LOAD_D(vkResetCommandBuffer);
		LOAD_D(vkCmdBindPipeline);
		LOAD_D(vkCmdBindDescriptorSets);
		LOAD_D(vkCmdPushConstants);
		LOAD_D(vkCmdDispatch);
		LOAD_D(vkCmdPipelineBarrier);
		LOAD_D(vkCmdCopyBuffer);
		LOAD_D(vkDestroyFence);
		LOAD_D(vkResetFences);
		LOAD_D(vkWaitForFences);
		LOAD_D(vkQueueSubmit);
		LOAD_D(vkDeviceWaitIdle);
#undef LOAD_D

#define LOAD_TMP(fn) auto fn = reinterpret_cast<PFN_##fn>(vkGetDeviceProcAddr(device, #fn))
		LOAD_TMP(vkGetDeviceQueue);
		LOAD_TMP(vkCreateShaderModule);
		LOAD_TMP(vkCreateDescriptorSetLayout);
		LOAD_TMP(vkCreatePipelineLayout);
		LOAD_TMP(vkCreateComputePipelines);
		LOAD_TMP(vkCreateDescriptorPool);
		LOAD_TMP(vkAllocateDescriptorSets);
		LOAD_TMP(vkCreateCommandPool);
		LOAD_TMP(vkAllocateCommandBuffers);
		LOAD_TMP(vkCreateFence);
#undef LOAD_TMP

		vkGetDeviceQueue(device, qf, 0, &queue);

		VkDescriptorSetLayoutBinding bindings[3] = {};
		for (uint32_t i = 0; i < 3; ++i) {
			bindings[i].binding = i;
			bindings[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
			bindings[i].descriptorCount = 1;
			bindings[i].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
		}
		VkDescriptorSetLayoutCreateInfo dslci = {};
		dslci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
		dslci.bindingCount = 3;
		dslci.pBindings = bindings;
		if (vkCreateDescriptorSetLayout(device, &dslci, nullptr, &dsl) != VK_SUCCESS) {
			warnOnce("vkCreateDescriptorSetLayout failed");
			return false;
		}

		VkPushConstantRange pcr = {};
		pcr.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
		pcr.offset = 0;
		pcr.size = sizeof(PushParams);

		VkPipelineLayoutCreateInfo plci = {};
		plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
		plci.setLayoutCount = 1;
		plci.pSetLayouts = &dsl;
		plci.pushConstantRangeCount = 1;
		plci.pPushConstantRanges = &pcr;
		if (vkCreatePipelineLayout(device, &plci, nullptr, &pl) != VK_SUCCESS) {
			warnOnce("vkCreatePipelineLayout failed");
			return false;
		}

		VkShaderModuleCreateInfo sm = {};
		sm.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
		sm.codeSize = denoise_spv_size;
		sm.pCode = denoise_spv;
		if (vkCreateShaderModule(device, &sm, nullptr, &shader) != VK_SUCCESS) {
			warnOnce("vkCreateShaderModule failed");
			return false;
		}

		VkComputePipelineCreateInfo cpci = {};
		cpci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
		cpci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
		cpci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
		cpci.stage.module = shader;
		cpci.stage.pName = "main";
		cpci.layout = pl;
		if (vkCreateComputePipelines(device, VK_NULL_HANDLE_U64, 1, &cpci, nullptr,
					     &pipeline) != VK_SUCCESS) {
			warnOnce("vkCreateComputePipelines failed");
			return false;
		}

		VkDescriptorPoolSize dps = { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 5 };
		VkDescriptorPoolCreateInfo dpci = {};
		dpci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
		dpci.maxSets = 2;
		dpci.poolSizeCount = 1;
		dpci.pPoolSizes = &dps;
		if (vkCreateDescriptorPool(device, &dpci, nullptr, &dp) != VK_SUCCESS) {
			warnOnce("vkCreateDescriptorPool failed");
			return false;
		}

		VkDescriptorSetAllocateInfo dsai = {};
		dsai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
		dsai.descriptorPool = dp;
		dsai.descriptorSetCount = 1;
		dsai.pSetLayouts = &dsl;
		if (vkAllocateDescriptorSets(device, &dsai, &ds) != VK_SUCCESS) {
			warnOnce("vkAllocateDescriptorSets failed");
			return false;
		}

		/* Optional lightweight post-processing pass replacing the final copy. */
		VkDescriptorSetLayoutBinding toneBindings[2] = {};
		for (uint32_t i = 0; i < 2; ++i) {
			toneBindings[i].binding = i;
			toneBindings[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
			toneBindings[i].descriptorCount = 1;
			toneBindings[i].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
		}
		VkDescriptorSetLayoutCreateInfo tdslci = {};
		tdslci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
		tdslci.bindingCount = 2;
		tdslci.pBindings = toneBindings;
		if (vkCreateDescriptorSetLayout(device, &tdslci, nullptr, &toneDsl) != VK_SUCCESS) {
			warnOnce("tone vkCreateDescriptorSetLayout failed");
			return false;
		}

		VkPushConstantRange tpcr = {};
		tpcr.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
		tpcr.offset = 0;
		tpcr.size = sizeof(ToneParams);
		VkPipelineLayoutCreateInfo tplci = {};
		tplci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
		tplci.setLayoutCount = 1;
		tplci.pSetLayouts = &toneDsl;
		tplci.pushConstantRangeCount = 1;
		tplci.pPushConstantRanges = &tpcr;
		if (vkCreatePipelineLayout(device, &tplci, nullptr, &tonePl) != VK_SUCCESS) {
			warnOnce("tone vkCreatePipelineLayout failed");
			return false;
		}

		VkShaderModuleCreateInfo tsm = {};
		tsm.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
		tsm.codeSize = tone_spv_size;
		tsm.pCode = tone_spv;
		if (vkCreateShaderModule(device, &tsm, nullptr, &toneShader) != VK_SUCCESS) {
			warnOnce("tone vkCreateShaderModule failed");
			return false;
		}

		VkComputePipelineCreateInfo tcpci = {};
		tcpci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
		tcpci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
		tcpci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
		tcpci.stage.module = toneShader;
		tcpci.stage.pName = "main";
		tcpci.layout = tonePl;
		if (vkCreateComputePipelines(device, VK_NULL_HANDLE_U64, 1, &tcpci, nullptr,
					     &tonePipeline) != VK_SUCCESS) {
			warnOnce("tone vkCreateComputePipelines failed");
			return false;
		}

		VkDescriptorSetAllocateInfo tdsai = {};
		tdsai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
		tdsai.descriptorPool = dp;
		tdsai.descriptorSetCount = 1;
		tdsai.pSetLayouts = &toneDsl;
		if (vkAllocateDescriptorSets(device, &tdsai, &toneDs) != VK_SUCCESS) {
			warnOnce("tone vkAllocateDescriptorSets failed");
			return false;
		}

		VkCommandPoolCreateInfo cmdpci = {};
		cmdpci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
		cmdpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
		cmdpci.queueFamilyIndex = qf;
		if (vkCreateCommandPool(device, &cmdpci, nullptr, &cmdPool) != VK_SUCCESS) {
			warnOnce("vkCreateCommandPool failed");
			return false;
		}

		VkCommandBufferAllocateInfo cbai = {};
		cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
		cbai.commandPool = cmdPool;
		cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
		cbai.commandBufferCount = 1;
		if (vkAllocateCommandBuffers(device, &cbai, &cmd) != VK_SUCCESS) {
			warnOnce("vkAllocateCommandBuffers failed");
			return false;
		}

		VkFenceCreateInfo fci = {};
		fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
		if (vkCreateFence(device, &fci, nullptr, &fence) != VK_SUCCESS) {
			warnOnce("vkCreateFence failed");
			return false;
		}

		ready = true;
		LOG(Rubens, Info) << "Vulkan 3DNR initialized on " << props.deviceName
				  << " (mode=" << modeEnv << ", tone=" << toneEnv << ")";
		return true;
	}

	~Impl()
	{
		if (device) {
			if (vkDeviceWaitIdle)
				vkDeviceWaitIdle(device);
			clearCaches();
			destroyBuf(hist[0]);
			destroyBuf(hist[1]);
			if (fence && vkDestroyFence)
				vkDestroyFence(device, fence, nullptr);
			if (cmdPool && vkDestroyCommandPool)
				vkDestroyCommandPool(device, cmdPool, nullptr);
			if (tonePipeline && vkDestroyPipeline)
				vkDestroyPipeline(device, tonePipeline, nullptr);
			if (toneShader && vkDestroyShaderModule)
				vkDestroyShaderModule(device, toneShader, nullptr);
			if (tonePl && vkDestroyPipelineLayout)
				vkDestroyPipelineLayout(device, tonePl, nullptr);
			if (toneDsl && vkDestroyDescriptorSetLayout)
				vkDestroyDescriptorSetLayout(device, toneDsl, nullptr);
			if (dp && vkDestroyDescriptorPool)
				vkDestroyDescriptorPool(device, dp, nullptr);
			if (pipeline && vkDestroyPipeline)
				vkDestroyPipeline(device, pipeline, nullptr);
			if (shader && vkDestroyShaderModule)
				vkDestroyShaderModule(device, shader, nullptr);
			if (pl && vkDestroyPipelineLayout)
				vkDestroyPipelineLayout(device, pl, nullptr);
			if (dsl && vkDestroyDescriptorSetLayout)
				vkDestroyDescriptorSetLayout(device, dsl, nullptr);
			if (vkDestroyDevice)
				vkDestroyDevice(device, nullptr);
		}
		if (instance && vkDestroyInstance)
			vkDestroyInstance(instance, nullptr);
		if (dl)
			::dlclose(dl);
	}
};

RubensVulkanDenoise::RubensVulkanDenoise()
	: impl_(std::make_unique<Impl>())
{
}

RubensVulkanDenoise::~RubensVulkanDenoise() = default;

void RubensVulkanDenoise::reset()
{
	impl_->clearCaches();
}

bool RubensVulkanDenoise::process(int dmaFd, size_t totalBytes, const Size &size,
				  unsigned int stride, uint64_t timestampNs,
				  int exposureLines, int gain, int gainUnity,
				  bool forceReset, const uint8_t *luma)
{
	if (!impl_->init())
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
		ImportedBuf imp;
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

	const float sigmaRY = 5.0f + 7.5f * t;
	const float sigmaYY = 6.0f + 6.0f * t;
	const float sigmaCC = 8.0f + 8.0f * t;
	const float strengthY = 0.25f + 0.50f * t;
	const float strengthUV = 0.35f + 0.40f * t;
	/* Keep temporal decay consistent across variable frame intervals (ref: 30 fps). */
	const float baseAlphaY = 1.0f - std::pow(1.0f - (0.72f - 0.37f * t), dtScale);
	const float baseAlphaUV = 1.0f - std::pow(1.0f - (0.495f - 0.27f * t), dtScale);

	ImportedBuf &currBuf = it->second;
	ImportedBuf &prevBuf = impl_->hist[impl_->ping];
	ImportedBuf &nextBuf = impl_->hist[1 - impl_->ping];

	VkDescriptorBufferInfo dbi[3] = {
		{ currBuf.buffer, 0, frameSize },
		{ prevBuf.buffer, 0, historySize },
		{ nextBuf.buffer, 0, historySize },
	};
	VkWriteDescriptorSet writes[3] = {};
	for (uint32_t i = 0; i < 3; ++i) {
		writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
		writes[i].dstSet = impl_->ds;
		writes[i].dstBinding = i;
		writes[i].descriptorCount = 1;
		writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
		writes[i].pBufferInfo = &dbi[i];
	}
	impl_->vkUpdateDescriptorSets(impl_->device, 3, writes, 0, nullptr);

	if (impl_->toneEnv > 0) {
		VkDescriptorBufferInfo tdbi[2] = {
			{ nextBuf.buffer, 0, frameSize },
			{ currBuf.buffer, 0, frameSize },
		};
		VkWriteDescriptorSet twrites[2] = {};
		for (uint32_t i = 0; i < 2; ++i) {
			twrites[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
			twrites[i].dstSet = impl_->toneDs;
			twrites[i].dstBinding = i;
			twrites[i].descriptorCount = 1;
			twrites[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
			twrites[i].pBufferInfo = &tdbi[i];
		}
		impl_->vkUpdateDescriptorSets(impl_->device, 2, twrites, 0, nullptr);
	}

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

	if (impl_->vkResetCommandBuffer(impl_->cmd, 0) != VK_SUCCESS)
		return false;
	VkCommandBufferBeginInfo bi = {};
	bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
	if (impl_->vkBeginCommandBuffer(impl_->cmd, &bi) != VK_SUCCESS)
		return false;

	impl_->vkCmdBindDescriptorSets(impl_->cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
				       impl_->pl, 0, 1, &impl_->ds, 0, nullptr);
	impl_->vkCmdBindPipeline(impl_->cmd, VK_PIPELINE_BIND_POINT_COMPUTE, impl_->pipeline);
	impl_->vkCmdPushConstants(impl_->cmd, impl_->pl, VK_SHADER_STAGE_COMPUTE_BIT,
				  0, sizeof(params), &params);
	impl_->vkCmdDispatch(impl_->cmd, groupsX, groupsY, 1);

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
		tp.sharp = punchy ? 0.55f : 0.45f;
		tp.saturation = punchy ? 1.18f : 1.13f;

		impl_->vkCmdBindDescriptorSets(impl_->cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
					       impl_->tonePl, 0, 1, &impl_->toneDs, 0, nullptr);
		impl_->vkCmdBindPipeline(impl_->cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
					 impl_->tonePipeline);
		impl_->vkCmdPushConstants(impl_->cmd, impl_->tonePl, VK_SHADER_STAGE_COMPUTE_BIT,
					  0, sizeof(tp), &tp);
		impl_->vkCmdDispatch(impl_->cmd, groupsX, groupsY, 1);
	} else {
		VkBufferCopy region = { 0, 0, frameSize };
		impl_->vkCmdCopyBuffer(impl_->cmd, nextBuf.buffer, currBuf.buffer, 1, &region);
	}

	if (impl_->vkEndCommandBuffer(impl_->cmd) != VK_SUCCESS)
		return false;

	if (impl_->vkResetFences(impl_->device, 1, &impl_->fence) != VK_SUCCESS)
		return false;
	VkSubmitInfo si = {};
	si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
	si.commandBufferCount = 1;
	si.pCommandBuffers = &impl_->cmd;
	if (impl_->vkQueueSubmit(impl_->queue, 1, &si, impl_->fence) != VK_SUCCESS) {
		impl_->warnOnce("vkQueueSubmit failed");
		impl_->ready = false;
		return false;
	}
	if (impl_->vkWaitForFences(impl_->device, 1, &impl_->fence, VK_TRUE, 200000000ULL) != VK_SUCCESS) {
		impl_->warnOnce("vkWaitForFences timeout");
		impl_->ready = false;
		return false;
	}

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
