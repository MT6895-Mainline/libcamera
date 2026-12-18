/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "phase.h"

#include <algorithm>
#include <cmath>

namespace libcamera {

RubensPhase::RubensPhase(const uint8_t *data, unsigned int stride, size_t length)
	: data_(stride >= lineBytes && length >= size_t(stride) * height ? data : nullptr),
	  stride_(stride)
{
}

/* Sampling across the frame detects unwritten buffers and reuse of the
 * previous contents of a DMA slot. A stationary scene still has shot noise. */
uint64_t RubensPhase::fingerprint() const
{
	if (!data_)
		return 0;
	uint64_t hash = 0;
	for (unsigned int y = 1; y < height; y += 19)
		for (unsigned int x = 3; x < lineBytes; x += 31)
			hash = hash * 131 + data_[y * stride_ + x];
	return hash;
}

void RubensPhase::unpack(uint16_t *dst, unsigned int aperture) const
{
	if (!data_ || !dst || aperture > 1)
		return;
	for (unsigned int y = 0; y < height; ++y) {
		const uint8_t *p = data_ + y * stride_;
		for (unsigned int x = 0; x < width; x += 2, p += 5) {
			*dst++ = (p[aperture] << 2) | ((p[4] >> (2 * aperture)) & 3);
			*dst++ = (p[aperture + 2] << 2) | ((p[4] >> (4 + 2 * aperture)) & 3);
		}
	}
}

/* Normalized cross-correlation of horizontal gradients. Integrate two
 * block rows vertically for noise rejection. Both apertures have the
 * same row-dependent offset, so it cancels when comparing the profiles. */
std::optional<double> RubensPhase::disparity(Rectangle window) const
{
	if (!data_)
		return std::nullopt;
	if (!window.width || !window.height)
		window = { 1000, 750, 2000, 1500 };

	constexpr int radius = 4;
	constexpr int border = radius + 2;
	/* The first PDAF block starts at (17,12) in sensor coordinates. */
	int x0 = std::max(border, (window.x - 17) / 8);
	int x1 = std::min(int(width) - border, (window.x + int(window.width) - 17) / 8);
	int y0 = std::max(0, (window.y - 12) / 2);
	int y1 = std::min(int(height), (window.y + int(window.height) - 12) / 2);
	if (x1 - x0 < 24 || y1 - y0 < 32)
		return std::nullopt;

	double energy = 0, other[2 * radius + 1]{}, cross[2 * radius + 1]{};
	for (int y = y0; y + 16 <= y1; y += 16) {
		int a[width]{}, b[width]{};
		for (int v = y; v < y + 16; ++v) {
			const uint8_t *line = data_ + v * stride_;
			for (int x = x0 - border; x < x1 + border; ++x) {
				/* The high eight bits suffice for correlation. */
				const uint8_t *pair = line + 2 * x + x / 2;
				a[x] += pair[0];
				b[x] += pair[1];
			}
		}
		for (int x = x0; x < x1; ++x) {
			int left = a[x + 2] + a[x + 1] - a[x - 2] - a[x - 1];
			energy += left * left;
			for (int k = 0; k <= 2 * radius; ++k) {
				int i = x + k - radius;
				int right = b[i + 2] + b[i + 1] - b[i - 2] - b[i - 1];
				cross[k] += left * right;
				other[k] += right * right;
			}
		}
	}

	if (energy < (x1 - x0) * ((y1 - y0) / 16) * 256.)
		return std::nullopt;
	int peak = 0;
	for (int k = 0; k <= 2 * radius; ++k) {
		cross[k] /= std::sqrt(energy * other[k] + 1.);
		if (cross[k] > cross[peak])
			peak = k;
	}
	if (peak == 0 || peak == 2 * radius || cross[peak] < 0.78)
		return std::nullopt;
	for (int k = 0; k <= 2 * radius; ++k)
		if (std::abs(k - peak) > 1 && cross[peak] - cross[k] < 0.04)
			return std::nullopt;
	double curvature = 2 * cross[peak] - cross[peak - 1] - cross[peak + 1];
	if (curvature < 0.025)
		return std::nullopt;

	return peak - radius + 0.5 * (cross[peak + 1] - cross[peak - 1]) / curvature;
}

} /* namespace libcamera */
