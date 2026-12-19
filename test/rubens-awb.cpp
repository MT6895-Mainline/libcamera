/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Exercise the NV12 feedback loop without opening a camera. */

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <iostream>
#include <vector>

#include "../src/libcamera/pipeline/rubens/controls.h"
#include "../src/libcamera/pipeline/rubens/isp.h"
#include "test.h"

using namespace libcamera;

class RubensAwbTest : public Test
{
	using Gains = std::array<unsigned int, 2>;
	static constexpr Size size{ 640, 480 };
	static constexpr unsigned int stride = 704;
	static constexpr unsigned int pixels = stride * size.height;
	std::vector<uint8_t> frame_ = std::vector<uint8_t>(pixels * 3 / 2);
	RubensControls control_;

	void fill(int y, int u, int v)
	{
		std::fill_n(frame_.begin(), pixels, y);
		for (size_t i = pixels; i < frame_.size(); i += 2) {
			frame_[i] = u;
			frame_[i + 1] = v;
		}
	}

	Gains update(Gains applied)
	{
		control_.update(frame_.data(), frame_.size(), size, stride, Rectangle(size), applied);
		return control_.colourGains();
	}

	/* Simulate a grey subject under a step in illuminant. A frame's residual
	 * depends on the gain at the front of the queue, not the latest estimate. */
	bool converge(unsigned int depth, Gains target)
	{
		Gains previous = control_.colourGains();
		std::deque<Gains> queue(depth, previous);
		for (unsigned int n = 0; n < 120; ++n) {
			const Gains applied = queue.front();
			queue.pop_front();
			auto chroma = [&](unsigned int i) {
				return 128 + std::lround(64 * std::log(double(applied[i]) / target[i]));
			};
			fill(144, chroma(1), chroma(0));
			const Gains next = update(applied);
			for (unsigned int i = 0; i < 2; ++i) {
				if (std::abs(double(next[i]) / previous[i] - 1) > 0.012 ||
				    (n >= 90 && (next[i] != previous[i] ||
						 std::abs(double(next[i]) / target[i] - 1) > 0.035))) {
					std::cerr << "AWB depth " << depth << " frame " << n
						  << " channel " << i << " gain " << previous[i]
						  << " -> " << next[i] << " target " << target[i] << std::endl;
					return false;
				}
			}
			queue.push_back(next);
			previous = next;
		}
		return true;
	}

	int run() override
	{
		/* The ultra-wide camera crossed ct2 twice after changing blue
		 * by one Q9 unit. Keep the slot on either side until a real step. */
		int slot = rubens_lsc_slot(RUBENS_SENSOR_S5K4H7, 785, 966, -1);
		if (slot != 1 || rubens_lsc_slot(RUBENS_SENSOR_S5K4H7, 785, 965, slot) != 1 ||
		    rubens_lsc_slot(RUBENS_SENSOR_S5K4H7, 785, 966, 2) != 2 ||
		    rubens_lsc_slot(RUBENS_SENSOR_S5K4H7, 800, 965, 1) != 2 ||
		    rubens_lsc_slot(RUBENS_SENSOR_S5K4H7, 770, 965, 2) != 1 ||
		    rubens_lsc_slot(RUBENS_SENSOR_IMX582, 569, 1518, -1) != 0 ||
		    rubens_lsc_slot(RUBENS_SENSOR_IMX582, 1019, 831, 0) != 3) {
			std::cerr << "LSCI slot hysteresis failed" << std::endl;
			return TestFail;
		}

		control_.start();
		const Gains base = control_.colourGains();
		for (unsigned int n = 0; n < 60; ++n) {
			/* Brief casts, alternating colour, clipped or mostly dark
			 * frames and a saturated field must leave the estimate alone. */
			if (n < 20)
				fill(128, n % 2 ? 135 : 121, n % 2 ? 121 : 135);
			else if (n < 30)
				fill(128, 160, 125);
			else if (n < 40)
				fill(240, 122, 134);
			else if (n < 50) {
				fill(20, 122, 134);
				std::fill_n(frame_.begin(), stride * 4, 144);
			} else
				fill(128, 128, n == 55 ? 138 : 129);
			if (update(base) != base) {
				std::cerr << "Spurious AWB correction at frame " << n << std::endl;
				return TestFail;
			}
		}

		/* Large AE steps every three frames must not let the first few
		 * lit patches steer the gains while exposure is still rising. */
		int lines = 100, gain = 1024;
		fill(64, 124, 132);
		for (unsigned int n = 0; n < 12; ++n) {
			control_.meter(frame_.data(), stride, size, 10000., lines, gain);
			if (update(base) != base) {
				std::cerr << "AWB followed an exposure transient" << std::endl;
				return TestFail;
			}
		}

		for (unsigned int depth : { 1u, 4u, 8u }) {
			control_.start();
			if (control_.colourGains() != base ||
			    !converge(depth, { 740, 1020 }) ||
			    !converge(depth, { 920, 820 }))
				return TestFail;
		}

		/* Lock to gains queued before the latest estimate and resume
		 * on a neutral frame without restoring an old correction. */
		ControlList ctl(controls::controls);
		ctl.set(controls::AwbEnable, false);
		control_.apply(ctl, {});
		fill(128, 120, 136);
		for (unsigned int i = 0; i < 16; ++i)
			if (update(base) != base)
				return TestFail;
		ctl.set(controls::AwbEnable, true);
		control_.apply(ctl, {});
		fill(128, 128, 128);
		if (update(base) != base || !converge(8, { 740, 1020 }))
			return TestFail;

		return TestPass;
	}
};

TEST_REGISTER(RubensAwbTest)
