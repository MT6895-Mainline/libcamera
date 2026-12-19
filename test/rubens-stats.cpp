/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Exercise MT6895 statistics and request-delayed feedback without an ISP. */
#include <cmath>
#include <cstring>
#include <deque>
#include <iostream>
#include <vector>

#include "../src/libcamera/pipeline/rubens/controls.h"
#include "test.h"

using namespace libcamera;

class RubensStatsTest : public Test
{
	int run() override
	{
		/* In the 12-slot pool the first two metadata buffers retained
		 * their original timestamp, while the rest reported zero. */
		FrameMetadata md{};
		md.status = FrameMetadata::FrameSuccess;
		for (uint32_t seq = 0; seq < 48; ++seq) {
			md.sequence = seq;
			md.timestamp = seq % 12 < 2 ? 1000 + seq % 12 : 0;
			if (!RubensStats::matches(md, seq + 1) || RubensStats::matches(md, seq + 13))
				return TestFail;
		}
		md.status = FrameMetadata::FrameError;
		if (RubensStats::matches(md, md.sequence + 1))
			return TestFail;

		const Size sensor{ 4000, 3000 };
		const Rectangle left(0, 0, 2000, 3000);
		const Rectangle right(2000, 0, 2000, 3000);
		constexpr size_t offset = 0x478;
		std::vector<uint8_t> data(offset + 0x80000);
		auto put = [&](size_t index, uint32_t value) {
			std::memcpy(data.data() + index, &value, sizeof(value));
		};
		RubensControls control;
		control.start();
		const auto initial = control.colourGains();
		RubensStats stats;
		auto settings = [](const Rectangle &crop, std::array<unsigned int, 2> gains) {
			return rubens_frame{ uint32_t(crop.x), uint32_t(crop.y), crop.width, crop.height,
					     1604, 1200, gains[0], gains[1], 1024, RUBENS_SENSOR_IMX582 };
		};
		auto parse = [&](const Rectangle &crop) {
			stats.readAao(data.data(), data.size(), sensor, settings(crop, initial));
		};
		put(36, offset);
		put(40, 0x80000);
		parse(left);
		if (stats.exposureError || stats.cast)
			return TestFail;

		/* Left half needs less red and more blue. Right half is clipped.
		 * The upper counter bits must not enter any average. */
		for (size_t i = 0; i < 128 * 96; ++i) {
			size_t p = offset + i * 32;
			bool clip = i % 128 >= 64;
			put(p, 0xfffc0000 | (clip ? 4095 : 700));
			put(p + 4, 1024);
			put(p + 8, 512);
			put(p + 24, 0xfffff000 | (clip ? 4095 : 368));
		}
		parse(right);
		if (!stats.exposureError || *stats.exposureError >= 0 || stats.cast)
			return TestFail;
		parse(left);
		if (!stats.cast || (*stats.cast)[0] <= 0 || (*stats.cast)[1] >= 0 ||
		    !stats.exposureError || std::abs(*stats.exposureError - 1.) > 0.01)
			return TestFail;

		const Size size{ 640, 480 };
		std::vector<uint8_t> image(size.width * size.height * 3 / 2, 200);
		/* Bright NV12 would lower exposure. Valid AAO must take priority. */
		int lines = 100, gain = 1024;
		for (int i = 0; i < 3; ++i)
			control.meter(image.data(), size.width, size, 10000., lines, gain, stats);
		if (lines <= 100)
			return TestFail;
		/* 30 ms on the ultra-wide is 2277 lines. The sensor accepts
		 * 2278. At maximum gain AE must stop requesting the odd value. */
		RubensControls limited;
		limited.start();
		int shutter = 2278, maxGain = 1024;
		for (int n = 0; n < 8; ++n)
			if (limited.meter(image.data(), size.width, size, 1e9 / 30 / 2530,
					  shutter, maxGain, stats))
				return TestFail;
		std::deque queue(8, initial);
		for (int n = 0; n < 96; ++n) {
			const auto applied = queue.front();
			queue.pop_front();
			stats.readAao(data.data(), data.size(), sensor, settings(left, applied));
			control.update(image.data(), image.size(), size, size.width, left, applied, stats);
			queue.push_back(control.colourGains());
		}
		const auto settled = queue.back();
		if (std::abs(settled[0] / (512. * 1024 / 700) - 1.) > 0.02 ||
		    std::abs(settled[1] / 1024. - 1.) > 0.02 || queue.front() != settled) {
			std::cerr << "AAO failed to converge " << settled[0] << " " << settled[1] << std::endl;
			return TestFail;
		}
		/* A valid but clipped AAO region holds WB, even if downstream
		 * NV12 contains a persistent colour cast. */
		for (size_t i = size.width * size.height; i < image.size(); i += 2) {
			image[i] = 122;
			image[i + 1] = 134;
		}
		stats.readAao(data.data(), data.size(), sensor, settings(right, settled));
		for (int n = 0; n < 12; ++n)
			control.update(image.data(), image.size(), size, size.width, right, settled, stats);
		if (control.colourGains() != settled)
			return TestFail;
		ControlList ctl(controls::controls);
		ctl.set(controls::AwbEnable, false);
		control.apply(ctl, left);
		parse(left);
		for (int i = 0; i < 8; ++i)
			control.update(image.data(), image.size(), size, size.width, left, initial, stats);
		if (control.colourGains() != initial)
			return TestFail;

		stats.readAao(data.data(), offset + 0x80000 - 1, sensor, settings(left, initial));
		if (stats.exposureError || stats.cast)
			return TestFail;
		put(36, 0xfffffff0);
		parse(left);
		if (stats.exposureError || stats.cast)
			return TestFail;

		/* Invalid AAO restores image metering on this request. */
		ctl.set(controls::AwbEnable, true);
		control.apply(ctl, left);
		int before = lines;
		for (int i = 0; i < 8; ++i) {
			control.meter(image.data(), size.width, size, 10000., lines, gain, stats);
			control.update(image.data(), image.size(), size, size.width, left, initial, stats);
		}
		if (lines >= before)
			return TestFail;
		for (int i = 0; i < 8; ++i)
			control.update(image.data(), image.size(), size, size.width, left, initial, stats);
		if (control.colourGains() == initial)
			return TestFail;

		put(0, 1);
		put(4, 107);
		put(8, 82);
		put(12, 20);
		put(16, 0x80000);
		for (size_t i = 0; i < 107 * 82; ++i) {
			put(20 + i * 32, 80);
			put(28 + i * 32, 160);
		}
		stats.readAfo(data.data(), data.size(), sensor, left);
		if (stats.contrast != 2.)
			return TestFail;
		stats.readAfo(data.data(), data.size(), sensor, { 0, 0, 256, 256 });
		if (stats.contrast)
			return TestFail;
		put(8, 83);
		stats.readAfo(data.data(), data.size(), sensor, left);
		return stats.contrast ? TestFail : TestPass;
	}
};

TEST_REGISTER(RubensStatsTest)
