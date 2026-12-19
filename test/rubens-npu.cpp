/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Full NV12 processing test on Rubens. Requires the MDLA worker, no sensor. */

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <fcntl.h>
#include <iostream>
#include <linux/dma-heap.h>
#include <random>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <thread>
#include <unistd.h>

#include <libcamera/base/shared_fd.h>
#include <libcamera/base/unique_fd.h>

#include "libcamera/internal/dma_buf_allocator.h"

#include "../src/libcamera/pipeline/rubens/denoise.h"
#include "test.h"

using namespace libcamera;

class RubensNpuTest : public Test
{
	static constexpr unsigned int height = 1200, stride = 1664;
	static constexpr size_t bytes = stride * height * 3 / 2;
	SharedFD fd_;
	uint8_t *pixels_ = nullptr;

	int init() override
	{
		if (access("/run/npu-mt6895/npu.sock", W_OK))
			return TestSkip;

		UniqueFD heap(open("/dev/dma_heap/mtk_mm", O_RDWR | O_CLOEXEC));
		if (!heap.isValid())
			return TestSkip;
		dma_heap_allocation_data req{};
		req.len = bytes;
		req.fd_flags = O_RDWR | O_CLOEXEC;
		if (ioctl(heap.get(), DMA_HEAP_IOCTL_ALLOC, &req))
			return TestFail;
		fd_ = SharedFD(static_cast<int>(req.fd));
		void *ptr = mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd_.get(), 0);
		if (ptr == MAP_FAILED)
			return TestFail;
		pixels_ = static_cast<uint8_t *>(ptr);
		return TestPass;
	}

	void cleanup() override
	{
		munmap(pixels_, bytes);
	}

	int run() override
	{
		using Backend = RubensDenoise::Backend;
		RubensDenoise nr;

		unsetenv("RUBENS_NR_BACKEND");
		nr.start();
		if (nr.backend() != Backend::Vulkan)
			return TestFail;
		setenv("RUBENS_NR_BACKEND", "off", 1);
		nr.start();
		if (nr.backend() != Backend::Off)
			return TestFail;

		setenv("RUBENS_NR_BACKEND", "npu", 1);
		setenv("RUBENS_NPU_SOCKET", "/dev/null", 1);
		nr.start();
		if (nr.backend() != Backend::Vulkan)
			return TestFail;
		unsetenv("RUBENS_NPU_SOCKET");

		std::minstd_rand rng(17);
		for (unsigned int width : { 1604u, 1600u }) {
			nr.reset();
			/* Check the NPU guard directly. The dispatcher would otherwise
			 * also try the Vulkan fallback on the short buffer. */
			RubensNpuDenoise npu;
			npu.start();
			if (!npu.active() ||
			    npu.process(fd_.get(), pixels_, bytes - 1, { width, height },
					stride, 0, 640, 8192, 1024, false) ||
			    npu.active())
				return TestFail;

			nr.start();
			/* Allow a cold socket-activated worker to initialize. */
			for (unsigned int i = 0; i < 72; ++i) {
				std::this_thread::sleep_for(std::chrono::milliseconds(33));
				bool reset = i == 70;
				const uint8_t grey = i < 70 ? 128 : 134;
				{
					DmaSyncer sync(fd_, DmaSyncer::SyncType::Write);
					std::fill_n(pixels_, bytes, 0xa5);
					for (unsigned int y = 0; y < height; ++y) {
						uint8_t *row = pixels_ + y * stride;
						std::fill_n(row, width, grey);
						for (unsigned int x = 0; x < 128; ++x)
							row[x] = ((x ^ y) & 1) ? 140 : 116;
						for (unsigned int x = 256; x < 384; ++x)
							row[x] = grey - 12 + rng() % 25;
					}
					for (unsigned int y = height; y < height * 3 / 2; ++y)
						for (unsigned int x = 0; x < width; ++x)
							pixels_[y * stride + x] = x & 1 ? 152 : 104;
				}

				nr.process(fd_.get(), pixels_, bytes, { width, height }, stride,
					   (i + 1) * 33333333ULL, 640, 8192, 1024, reset);
				if (nr.backend() != Backend::Npu)
					return TestFail;

				DmaSyncer sync(fd_, DmaSyncer::SyncType::Read);
				for (unsigned int y = 0; y < height * 3 / 2; ++y) {
					const uint8_t *row = pixels_ + y * stride;
					if (!std::all_of(row + width, row + stride,
							 [](uint8_t v) { return v == 0xa5; }) ||
					    (y < height && row[width - 1] != grey) ||
					    (y >= height && (row[width - 2] != 104 || row[width - 1] != 152))) {
						std::cerr << "Invalid NV12 tail, reset or padding at row " << y << std::endl;
						return TestFail;
					}
				}
				if (i == 69) {
					unsigned int error = 0;
					for (unsigned int y = 0; y < height; ++y)
						for (unsigned int x = 264; x < 376; ++x)
							error += std::abs(pixels_[y * stride + x] - grey);
					if (error >= 4 * 112 * height || pixels_[17] - pixels_[16] < 20) {
						std::cerr << "Lost texture or insufficient noise removal" << std::endl;
						return TestFail;
					}
				}
			}
		}
		setenv("RUBENS_NR_BACKEND", "vulkan", 1);
		nr.start();
		return nr.backend() == Backend::Vulkan ? TestPass : TestFail;
	}
};

TEST_REGISTER(RubensNpuTest)
