/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "xaga_3a.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include <libcamera/base/log.h>

namespace libcamera {

LOG_DEFINE_CATEGORY(Xaga3A)

namespace {

constexpr double kFlickerNs = 10e6;	/* 100 Hz mains half period */
constexpr int kGainUnity = 1024;	/* the sensor's BASEGAIN unit */
constexpr int kGainMax = 32 * kGainUnity;
/*
 * The ISP output carries a black pedestal of ~21 DN, so the servo targets the
 * pedestal-corrected mean rather than the raw one.
 */
constexpr double kBlackPedestal = 21.0;
/*
 * Pedestal-corrected luma the servo aims at.  The frame is delivered to the
 * application exactly as measured, so this is also the mean the image has.
 * Overridden by XAGA_AE_TARGET.
 */
constexpr double kTargetDefault = 92.0;

} /* namespace */

Xaga3A::Xaga3A() = default;

void Xaga3A::configure(unsigned int width, unsigned int height, unsigned int fps)
{
	width_ = width;
	height_ = height;
	fps_ = fps ? fps : 30;

	/*
	 * Default metering window: the centre of the frame (half the linear
	 * size, i.e. a quarter of the pixels).  Scanning the whole frame costs
	 * four times the CPU and lets corner texture and the border dominate
	 * the focus figure; a client that wants something else says so with
	 * AfWindows/AfMetering.  XAGA_AF_WINDOW_PCT changes the fraction.
	 */
	{
		const char *pct = getenv("XAGA_AF_WINDOW_PCT");
		double fraction = pct && *pct ? atof(pct) / 100.0 : 0.5;

		fraction = std::clamp(fraction, 0.05, 1.0);

		unsigned int w = std::max(64u, static_cast<unsigned int>(width_ * fraction));
		unsigned int h = std::max(64u, static_cast<unsigned int>(height_ * fraction));

		w = std::min(w, width_);
		h = std::min(h, height_);

		afX_ = (width_ - w) / 2;
		afY_ = (height_ - h) / 2;
		afW_ = w;
		afH_ = h;
	}

	const char *target = getenv("XAGA_AE_TARGET");

	target_ = target && *target ? atof(target) : kTargetDefault;
	if (target_ < 8.0)
		target_ = 8.0;
}

void Xaga3A::setSensorTiming(unsigned int frameLength, double lineTimeNs)
{
	if (frameLength)
		frameLength_ = static_cast<int>(frameLength);
	if (lineTimeNs > 0.0)
		lineTimeNs_ = lineTimeNs;
}

void Xaga3A::setAfWindow(int x, int y, unsigned int w, unsigned int h)
{
	afX_ = std::max(0, x);
	afY_ = std::max(0, y);
	afW_ = w;
	afH_ = h;
}

bool Xaga3A::processFrame(uint8_t *frame, unsigned int bytes,
			  int *exposureLines, int *gain)
{
	const size_t lumaSize = static_cast<size_t>(width_) * height_;
	bool changed = false;

	if (!frame || bytes < lumaSize)
		return false;

	/*
	 * 1. Software sharpness over the AF window: a brightness-normalised
	 * gradient, so it tracks focus and not exposure.  Saturated samples
	 * are skipped - a clipped block has no contrast.
	 */
	{
		unsigned int x0 = 0, y0 = 0, x1 = width_, y1 = height_;
		unsigned long long grad = 0, luma = 0;
		unsigned int cnt = 0;

		if (width_ && height_ && afW_ && afH_) {
			x0 = std::min<unsigned int>(afX_, width_ - 1);
			y0 = std::min<unsigned int>(afY_, height_ - 1);
			x1 = std::min(width_, x0 + afW_);
			y1 = std::min(height_, y0 + afH_);
		}
		for (unsigned int y = y0 + 1; width_ && y + 1 < y1; y += 2) {
			const uint8_t *row = frame + static_cast<size_t>(y) * width_;

			for (unsigned int x = x0 + 1; x + 1 < x1; x += 2) {
				const uint8_t *px = row + x;
				unsigned int c0 = px[0];
				unsigned int l = px[-1], r = px[1];
				unsigned int u = px[-(int)width_];
				unsigned int d = px[(int)width_];

				if (c0 >= 250 || l >= 250 || r >= 250 || u >= 250 ||
				    d >= 250)
					continue;
				grad += (c0 > r ? c0 - r : r - c0) +
					(c0 > l ? c0 - l : l - c0) +
					(c0 > d ? c0 - d : d - c0) +
					(c0 > u ? c0 - u : u - c0);
				luma += c0;
				cnt++;
			}
		}

		swSharp_ = cnt ? static_cast<double>(grad) /
				 static_cast<double>(luma ? luma : cnt)
			       : 0.0;
	}

	/*
	 * 2. AE.  Applied on every frame with a damped step: the sensor takes
	 * an exposure about two frames later and the frames in flight still
	 * carry the old one, so a full-strength correction oscillates.  A 60 %
	 * step is stable against that delay and still converges in a handful of
	 * frames.
	 */
	{
		unsigned long long sum = 0;
		unsigned int n = 0;

		for (size_t i = 0; i < lumaSize; i += 8) {
			sum += frame[i];
			n++;
		}

		if (n) {
			double mean = static_cast<double>(sum) / n - kBlackPedestal;

			if (mean < 1.0)
				mean = 1.0;

			double err = std::log2(target_ / mean);

			err = std::clamp(err, -0.6, 0.6);

			if (std::fabs(err) > 0.10) {
				const double maxShutter = kFlickerNs / lineTimeNs_;
				const double maxTotal = maxShutter * kGainMax /
							kGainUnity;
				double next = expLog2_ + err * 0.6;
				double total, shutter, gainF;

				next = std::clamp(next, std::log2(8.0),
						  std::log2(maxTotal));
				total = std::exp2(next);
				shutter = std::min(total, maxShutter);
				gainF = total / shutter;

				expLog2_ = next;
				exposure_ = std::clamp((int)(shutter + 0.5), 6,
						       frameLength_ - 8);
				gain_ = std::clamp((int)(gainF * kGainUnity + 0.5),
						   kGainUnity, kGainMax);
				*exposureLines = exposure_;
				*gain = gain_;
				changed = true;

				if ((aeFrames_++ % 4) == 0)
					LOG(Xaga3A, Info) << "AE mean " << mean
							  << " -> " << exposure_
							  << " lines, gain " << gain_
							  << " (" << gainF << "x)";
			} else if ((aeFrames_++ % 60) == 0) {
				LOG(Xaga3A, Info) << "AE settled, mean " << mean
						  << " exposure " << exposure_
						  << " gain " << gain_;
			}
		}
	}

	return changed;
}

} /* namespace libcamera */
