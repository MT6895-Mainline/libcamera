/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Exercise Rubens preview denoising on the GPU without opening a sensor.
 */

#include <algorithm>
#include <array>
#include <cstdlib>
#include <fcntl.h>
#include <iostream>
#include <linux/dma-heap.h>
#include <random>
#include <sys/ioctl.h>
#include <sys/mman.h>

#include <libcamera/base/shared_fd.h>
#include <libcamera/base/unique_fd.h>

#include "libcamera/internal/dma_buf_allocator.h"

#include "../src/libcamera/pipeline/rubens/denoise_vk.h"
#include "test.h"

using namespace libcamera;

class RubensDenoiseTest : public Test
{
	/* Exercise partial workgroups on both axes and a padded stride. */
	static constexpr unsigned int width = 70, height = 70, stride = 76;
	static constexpr size_t frameSize = stride * height * 3 / 2;
	static constexpr size_t allocation = frameSize + 64;

	SharedFD fd_;
	uint8_t *pixels_ = nullptr;

	int init() override
	{
		UniqueFD heap(open("/dev/dma_heap/mtk_mm", O_RDWR | O_CLOEXEC));
		if (!heap.isValid())
			return TestSkip;

		dma_heap_allocation_data req = {};
		req.len = allocation;
		req.fd_flags = O_RDWR | O_CLOEXEC;
		if (ioctl(heap.get(), DMA_HEAP_IOCTL_ALLOC, &req))
			return TestFail;

		fd_ = SharedFD(static_cast<int>(req.fd));
		void *map = mmap(nullptr, allocation, PROT_READ | PROT_WRITE,
				 MAP_SHARED, fd_.get(), 0);
		if (map == MAP_FAILED)
			return TestFail;
		pixels_ = static_cast<uint8_t *>(map);
		return TestPass;
	}

	void cleanup() override
	{
		munmap(pixels_, allocation);
	}

	int run() override
	{
		setenv("RUBENS_VULKAN_NR", "1", 1);
		setenv("RUBENS_VULKAN_TONE", "0", 1);
		RubensVulkanDenoise nr;
		setenv("RUBENS_NR_BACKEND", "off", 1);
		nr.start();
		if (nr.process(fd_.get(), allocation, { width, height }, stride,
			       33333333ULL, 640, 8192, 1024, true, pixels_))
			return TestFail;
		unsetenv("RUBENS_NR_BACKEND");
		nr.start();
		std::minstd_rand noise(42);
		std::array<uint8_t, width> first;
		for (unsigned int i = 0; i < 32; ++i) {
			/* Static two-pixel stripes and a slowly moving low-contrast edge. */
			unsigned int edge = 36 + std::min(i, 11u);
			{
				DmaSyncer sync(fd_, DmaSyncer::SyncType::Write);
				std::fill_n(pixels_, allocation, 0xa5);
				for (unsigned int y = 0; y < height; ++y) {
					uint8_t *row = pixels_ + y * stride;
					for (unsigned int x = 0; x < 32; ++x) {
						if (i < 12)
							row[x] = x & 2 ? 134 : 122;
						else if (i < 20)
							row[x] = 96 + noise() % 65;
						else
							row[x] = (x ^ y) & 1 ? 140 : 116;
					}
					std::fill(row + 32, row + edge, 128);
					std::fill(row + edge, row + width, 140);
				}
				for (unsigned int y = height; y < height * 3 / 2; ++y)
					for (unsigned int x = 0; x < width; ++x)
						pixels_[y * stride + x] = x & 1 ? 152 : 104;
			}

			if (!nr.process(fd_.get(), allocation, { width, height }, stride,
					(i + 1) * 33333333ULL, 640, 8192, 1024, i == 8, pixels_))
				return TestFail;

			DmaSyncer sync(fd_, DmaSyncer::SyncType::Read);
			const uint8_t *row = pixels_ + (height - 1) * stride;
			if (!i)
				std::copy_n(row, width, first.begin());
			if (i == 7 && row[10] - row[8] <= first[10] - first[8]) {
				std::cerr << "Stable stripes never switched to the fast filter" << std::endl;
				return TestFail;
			}
			if (i == 8 && !std::equal(first.begin(), first.begin() + 24, row)) {
				std::cerr << "History survived a reset" << std::endl;
				return TestFail;
			}
			/* A noisy patch gives way to texture without a forced reset. */
			if (i >= 28 && pixels_[13 * stride + 12] - pixels_[13 * stride + 13] < 18) {
				std::cerr << "Checkerboard contrast lost at frame " << i << std::endl;
				return TestFail;
			}
			if (row[edge - 2] > 129 || row[edge - 1] > 132 ||
			    std::abs(row[width - 1] - 140) > 1 ||
			    std::abs(pixels_[frameSize - stride + width - 2] - 104) > 1 ||
			    std::abs(pixels_[frameSize - stride + width - 1] - 152) > 1 ||
			    !std::all_of(pixels_ + frameSize, pixels_ + allocation,
					 [](uint8_t v) { return v == 0xa5; })) {
				std::cerr << "Edge, NV12 layout or guard failed at frame " << i << std::endl;
				return TestFail;
			}
		}

		/* Exercise the default tone/sharpen/saturation pass as well. */
		{
			setenv("RUBENS_VULKAN_TONE", "1", 1);
			setenv("RUBENS_NR_BACKEND", "vulkan", 1);
			RubensVulkanDenoise toneNr;
			toneNr.start();
			{
				DmaSyncer sync(fd_, DmaSyncer::SyncType::Write);
				std::fill_n(pixels_, allocation, 0xa5);
				for (unsigned int y = 0; y < height; ++y) {
					uint8_t *row = pixels_ + y * stride;
					std::fill(row, row + width / 2, 32);
					std::fill(row + width / 2, row + width, 160);
				}
				for (unsigned int y = height; y < height * 3 / 2; ++y)
					for (unsigned int x = 0; x < width; ++x)
						pixels_[y * stride + x] = x & 1 ? 152 : 104;
			}
			if (!toneNr.process(fd_.get(), allocation, { width, height }, stride,
					    33333333ULL, 640, 2048, 1024, true, pixels_))
				return TestFail;
			DmaSyncer sync(fd_, DmaSyncer::SyncType::Read);
			const uint8_t *row = pixels_ + (height / 2) * stride;
			if (row[width - 1] - row[0] <= 128 ||
			    !std::all_of(pixels_ + frameSize, pixels_ + allocation,
					 [](uint8_t v) { return v == 0xa5; })) {
				std::cerr << "Tone pass failed contrast or guard check" << std::endl;
				return TestFail;
			}
		}

		return TestPass;
	}
};

TEST_REGISTER(RubensDenoiseTest)
