/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "vulkan.h"

#include <algorithm>
#include <cstring>
#include <dlfcn.h>
#include <unistd.h>

#include <libcamera/base/log.h>

namespace libcamera {

LOG_DECLARE_CATEGORY(Rubens)

namespace {

bool hasExt(const std::vector<VkExtensionProperties> &exts, const char *name)
{
	return std::any_of(exts.begin(), exts.end(), [name](const auto &e) {
		return std::strcmp(e.extensionName, name) == 0;
	});
}

} /* namespace */

void RubensVulkanContext::warnOnce(const std::string &msg)
{
	if (!warned) {
		warned = true;
		LOG(Rubens, Warning) << "Vulkan " << label << " disabled: " << msg;
	}
}

void RubensVulkanContext::destroyBuf(RubensGpuBuffer &b)
{
	if (device) {
		if (b.mapping)
			vkUnmapMemory(device, b.memory);
		if (b.buffer)
			vkDestroyBuffer(device, b.buffer, nullptr);
		if (b.memory)
			vkFreeMemory(device, b.memory, nullptr);
	}
	if (b.ownedFd >= 0)
		::close(b.ownedFd);
	b = {};
}

bool RubensVulkanContext::initialize(Span<const Shader> shaders, Span<const char *const> extensions,
				 const void *features)
{
	if (attempted)
		return ready;
	attempted = true;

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
	app.pApplicationName = "libcamera-rubens";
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
	LOAD_I(vkGetPhysicalDeviceMemoryProperties);
	LOAD_I(vkGetPhysicalDeviceQueueFamilyProperties);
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

	VkPhysicalDeviceProperties props = {};
	for (VkPhysicalDevice g : gpus) {
		VkPhysicalDeviceProperties p = {};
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

	maxRange = props.limits.maxStorageBufferRange;
	vkGetPhysicalDeviceMemoryProperties(phys, &memoryProperties);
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

	for (const char *ext : extensions) {
		if (!hasExt(exts, ext)) {
			warnOnce(std::string("missing extension ") + ext);
			return false;
		}
	}

	float prio = 1.0f;
	VkDeviceQueueCreateInfo qci = {};
	qci.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
	qci.queueFamilyIndex = qf;
	qci.queueCount = 1;
	qci.pQueuePriorities = &prio;

	VkDeviceCreateInfo dci = {};
	dci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
	dci.pNext = features;
	dci.queueCreateInfoCount = 1;
	dci.pQueueCreateInfos = &qci;
	dci.enabledExtensionCount = extensions.size();
	dci.ppEnabledExtensionNames = extensions.data();

	if (vkCreateDevice(phys, &dci, nullptr, &device) != VK_SUCCESS) {
		warnOnce("vkCreateDevice failed");
		return false;
	}

#define LOAD_D(fn) fn = reinterpret_cast<PFN_##fn>(vkGetDeviceProcAddr(device, #fn))
	LOAD_D(vkDestroyDevice);
	LOAD_D(vkCreateBuffer);
	LOAD_D(vkDestroyBuffer);
	LOAD_D(vkGetBufferMemoryRequirements);
	LOAD_D(vkGetMemoryFdPropertiesKHR);
	LOAD_D(vkAllocateMemory);
	LOAD_D(vkFreeMemory);
	LOAD_D(vkMapMemory);
	LOAD_D(vkInvalidateMappedMemoryRanges);
	LOAD_D(vkUnmapMemory);
	LOAD_D(vkBindBufferMemory);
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
	LOAD_TMP(vkDestroyShaderModule);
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

	VkDescriptorPoolSize dps = { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 0 };
	for (const auto &shader : shaders)
		dps.descriptorCount += shader.bindings;
	VkDescriptorPoolCreateInfo dpci = {};
	dpci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
	dpci.maxSets = shaders.size();
	dpci.poolSizeCount = 1;
	dpci.pPoolSizes = &dps;
	if (vkCreateDescriptorPool(device, &dpci, nullptr, &dp) != VK_SUCCESS) {
		warnOnce("vkCreateDescriptorPool failed");
		return false;
	}

	auto createPass = [&](ComputePass &pass, const uint32_t *code, size_t bytes,
			      uint32_t count, uint32_t pushSize) {
		std::vector<VkDescriptorSetLayoutBinding> bindings(count);
		for (uint32_t i = 0; i < count; ++i) {
			bindings[i].binding = i;
			bindings[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
			bindings[i].descriptorCount = 1;
			bindings[i].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
		}
		VkDescriptorSetLayoutCreateInfo setInfo = {};
		setInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
		setInfo.bindingCount = count;
		setInfo.pBindings = bindings.data();
		if (vkCreateDescriptorSetLayout(device, &setInfo, nullptr, &pass.setLayout) != VK_SUCCESS)
			return false;

		VkDescriptorSetAllocateInfo alloc = {};
		alloc.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
		alloc.descriptorPool = dp;
		alloc.descriptorSetCount = 1;
		alloc.pSetLayouts = &pass.setLayout;
		if (vkAllocateDescriptorSets(device, &alloc, &pass.set) != VK_SUCCESS)
			return false;

		VkPushConstantRange range{ VK_SHADER_STAGE_COMPUTE_BIT, 0, pushSize };
		VkPipelineLayoutCreateInfo layout = {};
		layout.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
		layout.setLayoutCount = 1;
		layout.pSetLayouts = &pass.setLayout;
		layout.pushConstantRangeCount = 1;
		layout.pPushConstantRanges = &range;
		if (vkCreatePipelineLayout(device, &layout, nullptr, &pass.layout) != VK_SUCCESS)
			return false;

		VkShaderModuleCreateInfo sm = {};
		sm.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
		sm.codeSize = bytes;
		sm.pCode = code;
		VkShaderModule shader;
		if (vkCreateShaderModule(device, &sm, nullptr, &shader) != VK_SUCCESS)
			return false;

		VkComputePipelineCreateInfo info = {};
		info.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
		info.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
		info.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
		info.stage.module = shader;
		info.stage.pName = "main";
		info.layout = pass.layout;
		VkResult result = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1,
							 &info, nullptr, &pass.pipeline);
		vkDestroyShaderModule(device, shader, nullptr);
		return result == VK_SUCCESS;
	};

	passes.resize(shaders.size());
	for (size_t i = 0; i < shaders.size(); ++i) {
		const auto &s = shaders[i];
		if (!createPass(passes[i], s.code, s.bytes, s.bindings, s.pushSize)) {
			warnOnce("compute pipeline setup failed");
			return false;
		}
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
	LOG(Rubens, Info) << "Vulkan " << label << " initialized on " << props.deviceName;
	return true;
}

bool RubensVulkanContext::begin()
{
	if (vkResetCommandBuffer(cmd, 0) != VK_SUCCESS)
		return false;
	VkCommandBufferBeginInfo bi = {};
	bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
	if (vkBeginCommandBuffer(cmd, &bi) != VK_SUCCESS)
		return false;
	return true;
}

bool RubensVulkanContext::submit(uint64_t timeout)
{
	if (vkEndCommandBuffer(cmd) != VK_SUCCESS)
		return false;

	if (vkResetFences(device, 1, &fence) != VK_SUCCESS)
		return false;
	VkSubmitInfo si = {};
	si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
	si.commandBufferCount = 1;
	si.pCommandBuffers = &cmd;
	if (vkQueueSubmit(queue, 1, &si, fence) != VK_SUCCESS) {
		warnOnce("vkQueueSubmit failed");
		ready = false;
		return false;
	}
	if (vkWaitForFences(device, 1, &fence, VK_TRUE, timeout) != VK_SUCCESS) {
		warnOnce("vkWaitForFences timeout");
		ready = false;
		return false;
	}
	return true;
}

RubensVulkanContext::~RubensVulkanContext()
{
	if (device) {
		if (fence && vkDestroyFence)
			vkDestroyFence(device, fence, nullptr);
		if (cmdPool && vkDestroyCommandPool)
			vkDestroyCommandPool(device, cmdPool, nullptr);
		if (dp && vkDestroyDescriptorPool)
			vkDestroyDescriptorPool(device, dp, nullptr);
		for (const ComputePass &pass : passes) {
			if (pass.pipeline)
				vkDestroyPipeline(device, pass.pipeline, nullptr);
			if (pass.layout)
				vkDestroyPipelineLayout(device, pass.layout, nullptr);
			if (pass.setLayout)
				vkDestroyDescriptorSetLayout(device, pass.setLayout, nullptr);
		}
		if (vkDestroyDevice)
			vkDestroyDevice(device, nullptr);
	}
	if (instance && vkDestroyInstance)
		vkDestroyInstance(instance, nullptr);
	if (dl)
		::dlclose(dl);
}

} /* namespace libcamera */
