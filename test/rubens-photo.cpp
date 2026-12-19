/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Exercise burst ownership and NV12 fusion without a sensor or DMA heap. */

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <vector>

#include "../src/libcamera/pipeline/rubens/photo.h"
#include "test.h"

using namespace libcamera;

class RubensPhotoTest : public Test
{
	/* A patterned burst exercises odd-pixel alignment, motion weights,
	 * colour, partial edge tiles, unrelated input/output row padding and
	 * GPU buffer reuse. Never count a CPU fallback as Vulkan coverage. */
	bool compare(Size size, int runs)
	{
		const unsigned int stride = size.width + 12;
		const unsigned int outputStride = size.width + 20;
		const size_t bytes = size_t(outputStride) * size.height * 3 / 2;
		RubensPhoto cpu, gpu;
		RubensPhoto::Burst burst;
		uint32_t seed = 1234;
		for (int n = 0; n < 4; ++n) {
			auto frame = std::make_shared<RubensPhoto::Frame>(stride * size.height * 3 / 2, 0x5a);
			for (unsigned int y = 0; y < size.height; ++y) {
				for (unsigned int x = 0; x < size.width; ++x) {
					seed = seed * 1664525 + 1013904223;
					/* Irregular edges avoid aliasing the sharpness sampler. */
					uint32_t hash = ((x + n) / 5 + ((y + 2 * n) / 7) * 1009) * 0x9e3779b9u;
					hash ^= hash >> 16;
					hash *= 0x85ebca6bu;
					(*frame)[y * stride + x] = 42 + (hash >> 25) + (seed >> 28);
					if (y < size.height / 2)
						(*frame)[(size.height + y) * stride + x] =
							88 + (x % 2) * 40 + (x / 5 + y + n) % 32;
				}
			}
			burst.push_back(frame);
		}
		std::vector<uint8_t> a(bytes, 0xa5), b(bytes, 0xa5);
		auto render = [&](bool vk) {
			if (vk && size.width == 4000)
				unsetenv("RUBENS_PHOTO_BACKEND");
			else
				setenv("RUBENS_PHOTO_BACKEND", vk ? "vulkan" : "cpu", 1);
			auto &worker = vk ? gpu : cpu;
			return worker.fuseSnapshot(burst, size, stride, (vk ? b : a).data(), bytes, outputStride) &&
			       worker.usedVulkan() == vk;
		};
		for (int i = 0; i < runs; ++i) {
			if (!render(i % 2 == 1) || !render(i % 2 == 0))
				return false;
			unsigned int peak = 0;
			uint64_t sum = 0;
			for (size_t j = 0; j < bytes; ++j) {
				if (j % outputStride >= size.width && (a[j] != 0xa5 || b[j] != 0xa5))
					return false;
				unsigned int delta = std::abs(int(a[j]) - int(b[j]));
				peak = std::max(peak, delta);
				sum += delta;
			}
			double mae = double(sum) / (size.width * size.height * 3 / 2);
			std::cout << size << " CPU/Vulkan peak=" << peak << " MAE=" << mae << std::endl;
			if (peak > 1 || mae > 0.001)
				return false;
		}
		/* After a reset the first capture has no alternatives. */
		burst.resize(1);
		return gpu.fuseSnapshot(burst, size, stride, b.data(), bytes, outputStride) &&
		       !gpu.usedVulkan();
	}

	int run() override
	{
		const Size size{ 160, 120 };
		const unsigned int stride = 176;
		const size_t y = stride * size.height;
		const size_t bytes = y * 3 / 2;
		std::vector<uint8_t> pixels(bytes, 128);
		RubensPhoto photo;
		unsetenv("RUBENS_PHOTO_FRAMES");
		photo.start();
		auto push = [&](uint8_t value, bool reset = false, int gain = 2048) {
			std::fill_n(pixels.begin(), y, value);
			return photo.pushFrame(pixels.data(), bytes, size, stride, 300, gain, reset);
		};

		if (photo.pushFrame(pixels.data(), bytes - 1, size, stride, 300, 2048, false) ||
		    !photo.snapshot().empty())
			return TestFail;
		for (int n = 0; n < 4; ++n)
			if (!push(100 + n))
				return TestFail;
		auto first = photo.snapshot();
		push(104);
		auto second = photo.snapshot();
		if (first.size() != 4 || second.size() != 4 ||
		    first[1] != second[0] || first[3] != second[2] ||
		    second[3]->front() != 104) {
			std::cerr << "Overlapping requests did not share the expected frames" << std::endl;
			return TestFail;
		}

		/* Keep two pending jobs pinned while capture wraps and resets. */
		for (int n = 0; n < 20; ++n)
			push(105 + n);
		push(125, false, 8192);
		if (photo.snapshot().size() != 1)
			return TestFail;
		push(126, false, 8192);
		push(127, true, 8192);
		if (photo.snapshot().size() != 1 || photo.snapshot()[0]->front() != 127)
			return TestFail;
		photo.reset();
		if (!photo.snapshot().empty())
			return TestFail;
		for (size_t n = 0; n < first.size(); ++n) {
			if (first[n]->front() != 100 + n || second[n]->front() != 101 + n ||
			    first[n]->back() != 128)
				return TestFail;
		}

		RubensPhoto fusion;
		std::vector<uint8_t> out(bytes + 16, 0xa5);
		if (fusion.fuseSnapshot(first, size, stride, out.data(), bytes - 1, stride) ||
		    !fusion.fuseSnapshot(first, size, stride, out.data(), bytes, stride))
			return TestFail;
		for (unsigned int row = 0; row < size.height * 3 / 2; ++row) {
			auto start = out.begin() + row * stride;
			if (!std::all_of(start + size.width, start + stride,
					 [](uint8_t v) { return v == 0xa5; }))
				return TestFail;
			if (row >= size.height &&
			    !std::all_of(start, start + size.width, [](uint8_t v) { return v == 128; }))
				return TestFail;
		}
		if (out[0] == 0xa5 || out[bytes] != 0xa5)
			return TestFail;

		setenv("RUBENS_PHOTO_FRAMES", "8", 1);
		photo.start();
		for (int n = 0; n < 9; ++n)
			push(120 + n);
		if (photo.snapshot().size() != 8)
			return TestFail;
		if (const char *test = std::getenv("RUBENS_TEST_VULKAN")) {
			int runs = std::clamp(std::atoi(test), 1, 10);
			if (!compare({ 182, 134 }, 2) || !compare({ 1604, 1200 }, 2) ||
			    !compare({ 4000, 3000 }, runs))
				return TestFail;
		}
		return TestPass;
	}
};

TEST_REGISTER(RubensPhotoTest)
