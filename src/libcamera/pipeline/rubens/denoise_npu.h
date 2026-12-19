/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

#include <libcamera/geometry.h>

namespace libcamera {

class RubensNpuDenoise
{
public:
	RubensNpuDenoise();
	~RubensNpuDenoise();

	void start();
	void reset();
	bool active() const { return !!impl_; }
	bool process(int fd, uint8_t *nv12, size_t length, const Size &size,
		     unsigned int stride, uint64_t timestamp, int lines, int gain,
		     int unity, bool resetHistory);

private:
	bool fail(const char *where);

	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} /* namespace libcamera */
