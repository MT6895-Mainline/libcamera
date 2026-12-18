/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

/* All four modules use their native binned or full preview readout.
 * Sony cameras need the two-pixel ISP program. Main AF verifies phase estimates with contrast.
 */
static const RubensCameraInfo rubensCameras[] = {
	{ "Main (IMX582)", 0, 0, { 1604, 1200 }, { 4000, 3000 }, 2, false, true, true, 1488 },
	{ "Front (IMX596)", 1, 0, { 1600, 1200 }, { 2592, 1952 }, 2, true, false },
	{ "Macro (GC02M1)", 2, 0, { 1600, 1200 }, { 1600, 1200 }, 2, false, false },
	{ "Ultra Wide (S5K4H7)", 3, 0, { 1604, 1200 }, { 3264, 2448 }, 2, false, false },
};

static constexpr uint32_t rubensBayer[] = {
	MEDIA_BUS_FMT_SBGGR10_1X10, MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SRGGB10_1X10, MEDIA_BUS_FMT_SGRBG10_1X10,
};
