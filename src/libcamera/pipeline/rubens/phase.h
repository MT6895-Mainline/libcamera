/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

#include <libcamera/geometry.h>

namespace libcamera {

struct RubensPdafGain {
	double left[80];  /* 4 x 20 normalized inverse gain (center ~= 1.0) */
	double right[80]; /* 4 x 20 normalized inverse gain (center ~= 1.0) */
};

/* IMX582 preview VC1, CSI-2 packed RAW10. Each 8 x 16 sensor block
 * supplies eight pairs. Each row interleaves the two apertures in X. */
class RubensPhase
{
public:
	static constexpr unsigned int width = 496;
	static constexpr unsigned int height = 1488;
	static constexpr unsigned int lineBytes = width * 2 * 10 / 8;
	static constexpr unsigned int planeBytes = width * height * 2;

	RubensPhase(const uint8_t *data, unsigned int stride, size_t length);
	uint64_t fingerprint() const;
	void unpack(uint16_t *dst, unsigned int aperture) const;
	std::optional<double> disparity(Rectangle window,
					const RubensPdafGain *gain = nullptr) const;

private:
	const uint8_t *data_;
	unsigned int stride_;
};

} /* namespace libcamera */
