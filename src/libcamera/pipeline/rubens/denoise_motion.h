/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <algorithm>
#include <array>
#include <cstdlib>
#include <cstring>

#include <libcamera/geometry.h>

namespace libcamera {

/* Match a sparse grid of 4x4 luma means. The ISP frame is already mapped
 * for metering. Keep only 96 means and avoid a GPU prepass or a frame copy. */
class RubensMotionGrid
{
public:
	Point estimate(const uint8_t *y, int stride, const Size &size, bool reset)
	{
		/* A 14-pixel search radius plus room for the averaging window. */
		if (!y || size.width < 64 || size.height < 64) {
			valid_ = false;
			return {};
		}

		std::array<int, count> offsets;
		std::array<int, count> current;
		int zeroCost = 0, changed = 0;
		for (int i = 0; i < count; ++i) {
			int x = 16 + (2 * (i % cols) + 1) * (int(size.width) - 32) / (2 * cols);
			int row = 16 + (2 * (i / cols) + 1) * (int(size.height) - 32) / (2 * rows);
			offsets[i] = row * stride + x;
			current[i] = mean(y + offsets[i], stride);
			int diff = std::abs(current[i] - previous_[i]);
			zeroCost += std::min(diff, 32);
			changed += diff > 4;
		}

		/* Small local changes rarely indicate camera movement. */
		Point best;
		int bestCost = zeroCost;
		if (valid_ && !reset && zeroCost > count * 4 && changed * 3 >= count) {
			auto compare = [&](int dx, int dy) {
				int cost = 0;
				for (int i = 0; i < count; ++i) {
					int value = mean(y + offsets[i] + dy * stride + dx, stride);
					cost += std::min(std::abs(value - previous_[i]), 32);
					if (cost >= bestCost)
						return;
				}
				bestCost = cost;
				best = { dx, dy };
			};
			for (int dy = -12; dy <= 12; dy += 4)
				for (int dx = -12; dx <= 12; dx += 4)
					compare(dx, dy);

			const Point coarse = best;
			for (int dy = -2; dy <= 2; ++dy)
				for (int dx = -2; dx <= 2; ++dx)
					compare(coarse.x + dx, coarse.y + dy);
		}

		previous_ = current;
		valid_ = true;
		/* Reject weak matches and scene cuts. The shader maps current
		 * coordinates back to the reference, reversing the search shift. */
		if (4 * bestCost + 2 * count >= 3 * zeroCost || bestCost > 10 * count)
			return {};
		return { -best.x, -best.y };
	}

private:
	static constexpr int cols = 12, rows = 8, count = cols * rows;

	static int mean(const uint8_t *p, int stride)
	{
		/* Sum alternating bytes in two independent 16-bit lanes. */
		uint32_t even = 0, odd = 0;
		for (int i = 0; i < 4; ++i) {
			uint32_t word;
			std::memcpy(&word, p + i * stride, sizeof(word));
			even += word & 0x00ff00ff;
			odd += (word >> 8) & 0x00ff00ff;
		}
		uint32_t sum = even + odd;
		return ((sum & 0xffff) + (sum >> 16) + 8) / 16;
	}

	std::array<int, count> previous_{};
	bool valid_ = false;
};

} /* namespace libcamera */
