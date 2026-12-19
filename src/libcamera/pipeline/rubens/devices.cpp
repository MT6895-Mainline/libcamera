/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "devices.h"

#include <cstring>
#include <fcntl.h>
#include <linux/dma-heap.h>
#include <sys/ioctl.h>

#include <libcamera/base/log.h>
#include <libcamera/base/unique_fd.h>
#include <libcamera/base/utils.h>

namespace libcamera {

LOG_DECLARE_CATEGORY(Rubens)

int rubensHeapAlloc(size_t len, RubensMem *mem, bool map)
{
	const char *heap = utils::secure_getenv("RUBENS_HEAP");
	if (!heap || !*heap)
		heap = "/dev/dma_heap/mtk_mm";

	UniqueFD fd(open(heap, O_RDWR | O_CLOEXEC));
	if (!fd.isValid()) {
		int ret = -errno;
		LOG(Rubens, Error) << "Failed to open " << heap << ": " << strerror(-ret);
		return ret;
	}

	dma_heap_allocation_data data{};
	data.len = len;
	data.fd_flags = O_RDWR | O_CLOEXEC;
	if (ioctl(fd.get(), DMA_HEAP_IOCTL_ALLOC, &data) < 0) {
		int ret = -errno;
		LOG(Rubens, Error) << "DMA_HEAP_IOCTL_ALLOC(" << len << "): " << strerror(-ret);
		return ret;
	}

	mem->fd = SharedFD(UniqueFD(data.fd));
	mem->len = len;
	if (map) {
		int ret = mem->map(PROT_READ | PROT_WRITE);
		if (ret)
			return ret;
	}

	FrameBuffer::Plane plane;
	plane.fd = mem->fd;
	plane.offset = 0;
	plane.length = len;
	mem->buffer = std::make_unique<FrameBuffer>(Span<const FrameBuffer::Plane>(&plane, 1));
	return 0;
}

/* ISP and software outputs use one contiguous NV12 DMA-BUF. The private
 * capture pool has a single plane, exported buffers have separate Y and UV. */
size_t rubensNv12Length(const FrameBuffer *buffer, unsigned int stride, const Size &size)
{
	const auto &p = buffer->planes();
	const size_t y = size_t(stride) * size.height;
	if (stride < size.width || p.empty() || p[0].offset)
		return 0;
	if (p.size() == 1)
		return p[0].length >= y + y / 2 ? p[0].length : 0;
	if (p.size() != 2 || p[0].fd != p[1].fd || p[0].length != y ||
	    p[1].offset != y || p[1].length < y / 2)
		return 0;
	return y + p[1].length;
}

} /* namespace libcamera */
