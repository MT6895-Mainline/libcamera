/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "xaga_3a.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <libcamera/base/log.h>

namespace libcamera {

LOG_DEFINE_CATEGORY(Xaga3A)

namespace {

/* The server's defaults (server/xaga_serve.c.inc). */
constexpr double kToneGamma = 2.2;
constexpr double kTonePedestal = 21.0;
constexpr double kToneBlack = 0.012;
constexpr double kToneContrast = 1.10;
constexpr double kAwbSmooth = 0.25;	/* fraction of the residual per frame */
constexpr double kAwbClamp = 40.0;
constexpr double kFlickerNs = 10e6;	/* 100 Hz mains half period */
constexpr int kGainUnity = 8192;	/* the sensor's BASEGAIN unit */
constexpr int kGainMax = 32 * kGainUnity;
/*
 * Linear (ISP output, pedestal included) luma the servo aims at: the tone
 * curve maps ~55 DN above black to a comfortable mid-bright display.
 */
constexpr double kTargetLinear = 120.0;

} /* namespace */

Xaga3A::Xaga3A() = default;

void Xaga3A::configure(unsigned int width, unsigned int height, unsigned int fps)
{
	width_ = width;
	height_ = height;
	fps_ = fps ? fps : 30;

	/* Tone LUT, exactly the server's default curve. */
	toneLut_.resize(256);
	for (unsigned int v = 0; v < 256; v++) {
		double x = (static_cast<double>(v) - kTonePedestal) /
			   (255.0 - kTonePedestal);

		x = std::clamp(x, 0.0, 1.0);
		if (x > kToneBlack)
			x = (x - kToneBlack) / (1.0 - kToneBlack);
		else
			x = 0.0;

		x = x > 0.0 ? 255.0 * std::exp(std::log(x) / kToneGamma) : 0.0;
		x = (x - 128.0) * kToneContrast + 128.0;
		x = std::clamp(x, 0.0, 255.0);
		toneLut_[v] = static_cast<uint8_t>(x + 0.5);
	}
}

void Xaga3A::setAfWindow(int x, int y, unsigned int w, unsigned int h)
{
	afX_ = std::max(0, x);
	afY_ = std::max(0, y);
	afW_ = w;
	afH_ = h;
}

bool Xaga3A::postProcess(uint8_t *frame, unsigned int bytes,
			 int *exposureLines, int *gain)
{
	const size_t lumaSize = static_cast<size_t>(width_) * height_;
	bool changed = false;

	if (!frame || bytes < lumaSize + 2)
		return false;

	/*
	 * 0a. Software sharpness over the AF window, before the tone curve
	 * touches the frame: a brightness-normalised gradient, so it tracks
	 * focus and not exposure.  Saturated samples are skipped for the same
	 * reason the server skips them - a clipped block has no contrast.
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
	 * 0. AE.  Applied on every frame with a damped step: the sensor takes
	 * an exposure about two frames later and the frames in flight still
	 * carry the old one, so a full-strength correction oscillates.  A 60 %
	 * step is stable against that delay and still converges in a handful of
	 * frames, which is what makes it feel like the server's per-frame AE
	 * again (the earlier version averaged eight frames and then waited
	 * eight more, which was correct but visibly slow).
	 */
	{
		unsigned long long sum = 0;
		unsigned int n = 0;

		for (size_t i = 0; i < lumaSize; i += 8) {
			sum += frame[i];
			n++;
		}

		if (n) {
			double mean = static_cast<double>(sum) / n - kTonePedestal;

			if (mean < 1.0)
				mean = 1.0;

			double err = std::log2(kTargetLinear / mean);

			err = std::clamp(err, -0.6, 0.6);

			if (std::fabs(err) > 0.10) {
				const double lineNs =
					1e9 / (static_cast<double>(fps_) *
					       frameLength_);
				const double maxShutter = kFlickerNs / lineNs;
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

	/* 1. Grey-world chroma offset (the ISP white balance is fixed). */
	uint8_t *uv = frame + lumaSize;
	const unsigned int uvLen = bytes - lumaSize;
	double sumU = 0.0, sumV = 0.0;
	size_t n = 0;

	for (size_t i = 0; i + 1 < uvLen; i += 16) {
		sumU += static_cast<int>(uv[i]) - 128;
		sumV += static_cast<int>(uv[i + 1]) - 128;
		n++;
	}

	if (n) {
		/*
		 * The ISP writes a fresh (uncorrected) chroma plane every frame,
		 * so the offset must converge on the absolute value that nulls
		 * the measured cast - integrating the residual would wind it up
		 * to the clamp.
		 */
		const double targetU = -(sumU / n);
		const double targetV = -(sumV / n);

		awbOffU_ += (targetU - awbOffU_) * kAwbSmooth;
		awbOffV_ += (targetV - awbOffV_) * kAwbSmooth;
		awbOffU_ = std::clamp(awbOffU_, -kAwbClamp, kAwbClamp);
		awbOffV_ = std::clamp(awbOffV_, -kAwbClamp, kAwbClamp);

		for (size_t i = 0; i + 1 < uvLen; i += 2) {
			int u = static_cast<int>(uv[i]) - 128 +
				static_cast<int>(awbOffU_ + 0.5);
			int v = static_cast<int>(uv[i + 1]) - 128 +
				static_cast<int>(awbOffV_ + 0.5);

			uv[i] = static_cast<uint8_t>(std::clamp(u, -128, 127) + 128);
			uv[i + 1] = static_cast<uint8_t>(std::clamp(v, -128, 127) + 128);
		}
	}

	/* 2. Tone curve on luma. */
	for (size_t i = 0; i < lumaSize; i++)
		frame[i] = toneLut_[frame[i]];

	return changed;
}

} /* namespace libcamera */
