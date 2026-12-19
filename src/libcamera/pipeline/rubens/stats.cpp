/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "stats.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace libcamera {

namespace {

bool inside(const Rectangle &rect, const Point &point)
{
	return static_cast<unsigned int>(point.x - rect.x) < rect.width &&
	       static_cast<unsigned int>(point.y - rect.y) < rect.height;
}

uint32_t word(const uint8_t *p)
{
	uint32_t value;
	std::memcpy(&value, p, sizeof(value));
	return value;
}

/* MT6895 mtk_cam_uapi_meta_hw_buf descriptors. The composer uses fixed
 * DMA offsets, so a different layout must fall back to image metering. */
const uint8_t *payload(const uint8_t *p, size_t len, size_t descriptor,
		       size_t offset, size_t required)
{
	if (!p || len < offset || word(p + descriptor) != offset)
		return nullptr;
	size_t bytes = word(p + descriptor + 4);
	if (bytes < required || bytes > len - offset)
		return nullptr;
	return p + offset;
}

} /* namespace */

bool RubensStats::matches(const FrameMetadata &metadata, uint32_t requestSequence)
{
	/* Metadata nodes can retain a slot's first timestamp on reuse.
	 * V4L2VideoDevice normalises sequence to zero, while the media
	 * request counter starts at one. */
	return metadata.status == FrameMetadata::FrameSuccess &&
	       metadata.sequence == requestSequence - 1;
}

void RubensStats::readAao(const uint8_t *data, size_t length, const Size &sensor,
			  const rubens_frame &isp)
{
	exposureError.reset();
	cast.reset();
	/* ISP 7.1 single-exposure AAO. CQ 0x32850 sets the grid and 0x34b50
	 * programs a 4096-byte pitch. Ignore the unused rows in the allocation. */
	constexpr unsigned int cols = 128, rows = 96, block = 32;
	const uint8_t *grid = payload(data, length, 36, 0x478, rows * cols * block);
	const Rectangle crop(isp.x, isp.y, isp.width, isp.height);
	if (!grid || !isp.red || !isp.blue || !crop.width || !crop.height)
		return;

	/* Sony RAW counts horizontal pairs. The other modules use the
	 * single-pixel grid from the macro and ultra-wide programs. */
	const bool sony = isp.sensor == RUBENS_SENSOR_IMX582 || isp.sensor == RUBENS_SENSOR_IMX596;
	const unsigned int unit = sony ? 4 : 2;
	const unsigned int dx = sensor.width / cols / unit * unit;
	const unsigned int dy = sensor.height / rows / 2 * 2;
	if (!dx || !dy)
		return;
	const int left = (sensor.width - dx * cols + dx) / 2;
	const int top = (sensor.height - dy * rows + dy) / 2;
	const Rectangle centre = Size(crop.width / 2, crop.height / 2).centeredTo(crop.center());
	unsigned int samples = 0, illuminated = 0, weight = 0, valid = 0;
	double sumY = 0, sumR = 0, sumG = 0, sumB = 0, neutral = 0;
	for (unsigned int y = 0; y < rows; ++y) {
		for (unsigned int x = 0; x < cols; ++x) {
			Point pos(left + x * dx, top + y * dy);
			if (!inside(crop, pos))
				continue;
			const uint8_t *p = grid + (y * cols + x) * block;
			/* First three 18-bit fields are R/G/B averages. The high
			 * bits carry counters. LE luminance is the low 12 bits of word 6. */
			unsigned int r = word(p) & 0x3ffff;
			unsigned int g = word(p + 4) & 0x3ffff;
			unsigned int b = word(p + 8) & 0x3ffff;
			unsigned int luma = word(p + 24) & 0xfff;
			unsigned int w = inside(centre, pos) ? 2 : 1;
			sumY += w * luma;
			weight += w;
			illuminated += luma != 0;
			++samples;
			if (!r || !g || !b || std::max({ r, g, b }) == 0x3ffff)
				continue;
			++valid;
			/* RGB average depth is programmable. Gate on the 12-bit
			 * Y field and use only ratios between colour channels. */
			if (luma < 64 || luma >= 4000)
				continue;
			/* Assume pre-WB RGB. Select near-neutrals after applying
			 * this request's gains, then estimate G/R and G/B. */
			const double dr = double(r) * isp.red / (512. * g) - 1.;
			const double db = double(b) * isp.blue / (512. * g) - 1.;
			const double distance = (dr * dr + db * db) / (0.45 * 0.45);
			if (distance >= 1.)
				continue;
			const double confidence = (1. - distance) * (1. - distance);
			sumR += confidence * r;
			sumG += confidence * g;
			sumB += confidence * b;
			neutral += confidence;
		}
	}
	if (samples < 48 || valid < samples / 4 || illuminated < samples / 4)
		return;

	/* The hardware exposure target is linear, unlike NV12 luma. */
	exposureError = std::log2(0.18 * 4095. * weight / sumY);
	if (neutral >= std::max(48., samples * 0.03))
		cast = std::array<double, 2>{
			std::log(sumR * isp.red / (512. * sumG)),
			std::log(sumB * isp.blue / (512. * sumG))
		};
}

void RubensStats::readAfo(const uint8_t *data, size_t length, const Size &sensor,
			  const Rectangle &window)
{
	contrast.reset();
	/* The IMX582 AF ROI is centred by geometry.c, register 0x326d4. */
	constexpr unsigned int cols = 107, rows = 82, block = 16;
	const uint8_t *grid = payload(data, length, 12, 0x14, rows * cols * 32);
	if (!grid || !data[0] || word(data + 4) != cols || word(data + 8) != rows ||
	    sensor.width < cols * block || sensor.height < rows * block)
		return;
	const int left = (sensor.width - cols * block) / 2 + block / 2;
	const int top = (sensor.height - rows * block) / 2 + block / 2;
	uint64_t energy = 0, light = 0;
	unsigned int count = 0;
	for (unsigned int y = 0; y < rows; ++y) {
		for (unsigned int x = 0; x < cols; ++x) {
			if (!inside(window, Point(left + x * block, top + y * block)))
				continue;
			const uint8_t *p = grid + (y * cols + x) * 32;
			unsigned int luma = word(p) & 0xffff;
			if (luma < 4 || luma >= 250)
				continue;
			energy += word(p + 8);
			light += luma;
			++count;
		}
	}
	if (count >= 16 && energy)
		contrast = double(energy) / light;
}

} /* namespace libcamera */
