/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Streaming Vulkan 3DNR (spatial bilateral + motion-adaptive temporal EMA)
 * for Rubens NV12 preview buffers. Loads libvulkan.so.1 dynamically at runtime
 * and falls back cleanly when Vulkan or DMA-BUF import is unavailable.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

#include <libcamera/geometry.h>

namespace libcamera {

class RubensVulkanDenoise
{
public:
	RubensVulkanDenoise();
	~RubensVulkanDenoise();

	RubensVulkanDenoise(const RubensVulkanDenoise &) = delete;
	RubensVulkanDenoise &operator=(const RubensVulkanDenoise &) = delete;

	void start();
	void reset();
	bool process(int dmaFd, size_t totalBytes, const Size &size,
		     unsigned int stride, uint64_t timestampNs,
		     int exposureLines, int gain, int gainUnity,
		     bool forceReset, const uint8_t *luma = nullptr);

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} /* namespace libcamera */
