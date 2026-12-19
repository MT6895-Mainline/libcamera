/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "denoise.h"

#include <string_view>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

namespace libcamera {

LOG_DECLARE_CATEGORY(Rubens)

void RubensDenoise::start()
{
	reset();
	const char *env = utils::secure_getenv("RUBENS_NR_BACKEND");
	std::string_view name = env && *env ? env : "vulkan";
	if (name == "off") {
		LOG(Rubens, Info) << "Preview denoising disabled by RUBENS_NR_BACKEND";
		return;
	}

	off_ = false;
	if (name == "npu")
		npu_.start();
	else if (name != "vulkan")
		LOG(Rubens, Warning) << "Unknown RUBENS_NR_BACKEND '" << name << "', using Vulkan";
}

void RubensDenoise::reset()
{
	npu_.reset();
	vulkan_.reset();
	off_ = true;
}

RubensDenoise::Backend RubensDenoise::backend() const
{
	if (off_)
		return Backend::Off;
	return npu_.active() ? Backend::Npu : Backend::Vulkan;
}

void RubensDenoise::fallback()
{
	LOG(Rubens, Warning) << "No writable camera mapping for NPU, using Vulkan";
	npu_.reset();
}

void RubensDenoise::process(int fd, uint8_t *pixels, size_t bytes, const Size &size,
			    unsigned int stride, uint64_t timestamp, int lines,
			    int gain, int unity, bool resetHistory)
{
	if (off_)
		return;
	if (npu_.active()) {
		if (npu_.process(fd, pixels, bytes, size, stride, timestamp, lines, gain,
				 unity, resetHistory))
			return;
		resetHistory = true;
	}
	vulkan_.process(fd, bytes, size, stride, timestamp, lines, gain, unity,
			resetHistory, pixels);
}

} /* namespace libcamera */
