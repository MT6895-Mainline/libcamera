/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#define VK_NO_PROTOTYPES
#include <vulkan/vulkan_core.h>

#include <libcamera/base/span.h>

namespace libcamera {

struct RubensGpuBuffer {
	VkBuffer buffer = VK_NULL_HANDLE;
	VkDeviceMemory memory = VK_NULL_HANDLE;
	int ownedFd = -1;
	void *mapping = nullptr;
	size_t capacity = 0;
};

/* A thread owns one context. The caller supplies the compute shaders,
 * push constant layouts and device features needed for its workload. */
struct RubensVulkanContext {
	struct Shader {
		const uint32_t *code;
		size_t bytes;
		uint32_t bindings;
		uint32_t pushSize;
	};

	explicit RubensVulkanContext(const char *name)
		: label(name)
	{
	}
	~RubensVulkanContext();
	RubensVulkanContext(const RubensVulkanContext &) = delete;
	RubensVulkanContext &operator=(const RubensVulkanContext &) = delete;

	bool initialize(Span<const Shader> shaders, Span<const char *const> extensions = {},
			const void *features = nullptr);
	void warnOnce(const std::string &msg);
	void destroyBuf(RubensGpuBuffer &buffer);
	bool begin();
	bool submit(uint64_t timeout);

	const char *label;
	bool attempted = false;
	bool ready = false;
	bool warned = false;

	void *dl = nullptr;
	VkInstance instance = nullptr;
	VkPhysicalDevice phys = nullptr;
	VkDevice device = nullptr;
	VkQueue queue = nullptr;
	uint32_t qf = UINT32_MAX;

	struct ComputePass {
		VkDescriptorSetLayout setLayout = VK_NULL_HANDLE;
		VkDescriptorSet set = VK_NULL_HANDLE;
		VkPipelineLayout layout = VK_NULL_HANDLE;
		VkPipeline pipeline = VK_NULL_HANDLE;
	};
	std::vector<ComputePass> passes;
	VkPhysicalDeviceMemoryProperties memoryProperties{};
	size_t maxRange = 0;
	VkDescriptorPool dp = VK_NULL_HANDLE;
	VkCommandPool cmdPool = VK_NULL_HANDLE;
	VkCommandBuffer cmd = nullptr;
	VkFence fence = VK_NULL_HANDLE;

	PFN_vkDestroyInstance vkDestroyInstance = nullptr;
	PFN_vkDestroyDevice vkDestroyDevice = nullptr;
	PFN_vkCreateBuffer vkCreateBuffer = nullptr;
	PFN_vkDestroyBuffer vkDestroyBuffer = nullptr;
	PFN_vkGetBufferMemoryRequirements vkGetBufferMemoryRequirements = nullptr;
	PFN_vkGetMemoryFdPropertiesKHR vkGetMemoryFdPropertiesKHR = nullptr;
	PFN_vkAllocateMemory vkAllocateMemory = nullptr;
	PFN_vkFreeMemory vkFreeMemory = nullptr;
	PFN_vkMapMemory vkMapMemory = nullptr;
	PFN_vkInvalidateMappedMemoryRanges vkInvalidateMappedMemoryRanges = nullptr;
	PFN_vkUnmapMemory vkUnmapMemory = nullptr;
	PFN_vkBindBufferMemory vkBindBufferMemory = nullptr;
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

	template<typename T, size_t N>
	void dispatch(const ComputePass &pass, const T &constants,
		      const VkDescriptorBufferInfo (&bindings)[N], uint32_t groupsX, uint32_t groupsY)
	{
		VkWriteDescriptorSet writes[N] = {};
		for (uint32_t i = 0; i < N; ++i) {
			writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
			writes[i].dstSet = pass.set;
			writes[i].dstBinding = i;
			writes[i].descriptorCount = 1;
			writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
			writes[i].pBufferInfo = &bindings[i];
		}
		vkUpdateDescriptorSets(device, N, writes, 0, nullptr);
		vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
					pass.layout, 0, 1, &pass.set, 0, nullptr);
		vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pass.pipeline);
		vkCmdPushConstants(cmd, pass.layout, VK_SHADER_STAGE_COMPUTE_BIT,
				   0, sizeof(constants), &constants);
		vkCmdDispatch(cmd, groupsX, groupsY, 1);
	}
};

} /* namespace libcamera */
