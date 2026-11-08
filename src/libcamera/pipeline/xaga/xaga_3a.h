/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <cstdint>
#include <cstdio>
#include <string>

namespace libcamera {

/*
 * The measurements the pipeline runs on every delivered frame: the AE servo
 * and the software sharpness used by click-to-focus and continuous AF.
 *
 * The frame is only read, never modified.  The ISP output is taken as the
 * image - that is what matches the stock rendering - so the display tone
 * curve and the grey-world chroma offset the earlier port applied here are
 * gone.  Tone and white balance belong in the ISP blocks of the composed CQ.
 */
class Xaga3A
{
public:
	Xaga3A();

	void configure(unsigned int width, unsigned int height, unsigned int fps);

	/*
	 * Sensor timing for the active mode: the exposure is expressed in lines,
	 * so the AE can only turn lines into a time with the mode's line length.
	 * Passing the real frame length and line time keeps the 100 Hz flicker
	 * cap at a true 10 ms in every mode instead of assuming 30/60 fps on a
	 * fixed frame length.
	 */
	void setSensorTiming(unsigned int frameLength, double lineTimeNs);

	/*
	 * Measure one delivered frame.  Returns true when the exposure/gain
	 * changed, with the new values in the sensor's units (lines, BASEGAIN
	 * with 8192 = 1x).
	 */
	bool processFrame(uint8_t *frame, unsigned int bytes,
			  int *exposureLines, int *gain);

	/*
	 * Software sharpness over the autofocus window, measured on the
	 * delivered frame.  Unlike the ISP's AFO statistics it is not limited
	 * to the fixed hardware ROI: any part of the image can be metered,
	 * which is what makes a click on an off-centre subject work.
	 */
	void setAfWindow(int x, int y, unsigned int w, unsigned int h);
	double swSharpness() const { return swSharp_; }
	std::string afWindow() const
	{
		char b[64];

		snprintf(b, sizeof(b), "%d,%d %ux%u", afX_, afY_, afW_, afH_);
		return std::string(b);
	}
	void afWindowRect(int *x, int *y, unsigned int *w, unsigned int *h) const
	{
		*x = afX_;
		*y = afY_;
		*w = afW_;
		*h = afH_;
	}
	unsigned int width() const { return width_; }
	unsigned int height() const { return height_; }

private:
	unsigned int width_ = 0;
	unsigned int height_ = 0;

	/* AE state */
	int exposure_ = 976;
	int gain_ = 8192;
	int frameLength_ = 4760;
	double lineTimeNs_ = 7003.0;	/* 4:3 30 fps default until set */
	double target_ = 92.0;
	unsigned int fps_ = 30;
	unsigned int aeFrames_ = 0;
	double expLog2_ = 11.8;	/* log2(3570 lines): start bright, converge down */

	/* AF window (image pixels) and its last sharpness measurement. */
	int afX_ = 0, afY_ = 0;
	unsigned int afW_ = 0, afH_ = 0;
	double swSharp_ = 0.0;
};

} /* namespace libcamera */
