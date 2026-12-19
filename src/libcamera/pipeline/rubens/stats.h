/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include <libcamera/framebuffer.h>
#include <libcamera/geometry.h>

#include "isp.h"

namespace libcamera {

/* Measurements belong to one media request and expire with it. */
struct RubensStats {
	std::optional<double> exposureError;
	std::optional<std::array<double, 2>> cast;
	std::optional<double> contrast;

	static bool matches(const FrameMetadata &metadata, uint32_t requestSequence);
	void readAao(const uint8_t *data, size_t length, const Size &sensor,
		     const rubens_frame &isp);
	void readAfo(const uint8_t *data, size_t length, const Size &sensor,
		     const Rectangle &window);
};

} /* namespace libcamera */
