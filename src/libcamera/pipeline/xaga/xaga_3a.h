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
	unsigned int width() const { return width_; }
	unsigned int height() const { return height_; }

private:
	unsigned int width_ = 0;
	unsigned int height_ = 0;

	/* AE state */
	int exposure_ = 976;
	int gain_ = 8192;
	int frameLength_ = 4760;
	unsigned int fps_ = 30;
	unsigned int aeFrames_ = 0;
	double expLog2_ = 11.8;	/* log2(3570 lines): start bright, converge down */

	/* AF window (image pixels) and its last sharpness measurement. */
	int afX_ = 0, afY_ = 0;
	unsigned int afW_ = 0, afH_ = 0;
	double swSharp_ = 0.0;
};

} /* namespace libcamera */
