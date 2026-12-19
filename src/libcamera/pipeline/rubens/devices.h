/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <cerrno>
#include <memory>
#include <sys/mman.h>
#include <utility>

#include <libcamera/base/shared_fd.h>
#include <libcamera/framebuffer.h>

#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

namespace libcamera {

/*
 * Access to the raw ioctls the MTK driver needs.  Everything that libcamera's
 * V4L2 classes cannot express (vendor controls, subdevice formats with an
 * unknown mbus code, the busy-path S_FMT) goes through these.
 */
class RubensSubdevice : public V4L2Subdevice
{
public:
	using V4L2Subdevice::V4L2Subdevice;

	int rawIoctl(unsigned long request, void *argp)
	{
		return ioctl(request, argp);
	}
};

class RubensVideoDevice : public V4L2VideoDevice
{
public:
	using V4L2VideoDevice::V4L2VideoDevice;

	int rawIoctl(unsigned long request, void *argp)
	{
		return ioctl(request, argp);
	}
};

/* A dma-buf allocation, its CPU mapping and the libcamera FrameBuffer. */
struct RubensMem {
	RubensMem() = default;
	RubensMem(RubensMem &&other) noexcept
		: fd(std::move(other.fd)), va(other.va), len(other.len),
		  buffer(std::move(other.buffer))
	{
		other.va = nullptr;
	}
	~RubensMem()
	{
		if (va)
			munmap(va, len);
	}

	int map(int prot)
	{
		if (va)
			return 0;
		va = mmap(nullptr, len, prot, MAP_SHARED, fd.get(), 0);
		if (va != MAP_FAILED)
			return 0;
		va = nullptr;
		return -errno;
	}

	SharedFD fd;
	void *va = nullptr;
	size_t len = 0;
	std::unique_ptr<FrameBuffer> buffer;
};

int rubensHeapAlloc(size_t len, RubensMem *mem, bool map);
size_t rubensNv12Length(const FrameBuffer *buffer, unsigned int stride, const Size &size);

} /* namespace libcamera */
