/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include "denoise_npu.h"
#include "denoise_vk.h"

namespace libcamera {

/* Select one backend per stream. Only NPU fusion needs a writable CPU map. */
class RubensDenoise
{
public:
	enum class Backend { Off, Vulkan, Npu };

	void start();
	void reset();
	Backend backend() const;
	void fallback();
	void process(int fd, uint8_t *pixels, size_t bytes, const Size &size,
		     unsigned int stride, uint64_t timestamp, int lines,
		     int gain, int unity, bool resetHistory);

private:
	bool off_ = true;
	RubensVulkanDenoise vulkan_;
	RubensNpuDenoise npu_;
};

} /* namespace libcamera */
