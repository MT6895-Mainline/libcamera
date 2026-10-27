/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <cstdint>

namespace libcamera {

/*
 * The MT6895 AF: AFO statistics (partial-meta-1) drive a lens sweep over the
 * VCM subdev, and libcamera controls (AfMode/AfTrigger/AfMetering/AfWindows/
 * LensPosition) are the only interface - the server's /run/xaga-af* files are
 * gone.
 *
 * A manual trigger always runs the full calibrated sweep (16 probes over
 * 430..821, four settle frames each) because a narrow window around a stale
 * position looks confident while the frame is still soft; continuous mode
 * re-triggers the same sweep when the focus value falls 25 % for 3 frames.
 */
class XagaAf
{
public:
	enum State {
		Idle,
		Scanning,
		Focused,
		Failed,
	};

	void configure(unsigned int width, unsigned int height, bool hasAf);
	void start();
	void stop();

	void setMode(int mode);
	void trigger();
	void cancel();
	void setWindow(bool valid, int x, int y, unsigned int w, unsigned int h);
	void setManualLens(int pos);

	/* One AFO statistics frame (partial-meta-1). */
	void process(const uint8_t *stats, unsigned int len);

	/* One software-sharpness measurement for the requested window. */
	void processSw(double fv);

	bool hasWindow() const { return windowValid_; }
	/*
	 * Which meter drives the sweep.  The hardware AFO statistic only
	 * exists inside the ISP's fixed ROI, so a clicked window outside it
	 * cannot be measured; the software meter reads the delivered frame and
	 * covers the whole image.  Software is the default, XAGA_AF_HW=1
	 * switches back to the hardware statistic.
	 */
	bool swMeter() const { return swMeter_; }
	void setSwMeter(bool on) { swMeter_ = on; }
	int state() const { return state_; }
	int lensPosition() const { return lens_; }

private:
	void setLens(int pos);
	double measure(const uint8_t *stats, unsigned int len) const;
	void finish();
	void tick(double fv);

	int fd_ = -1;
	bool hasAf_ = false;
	unsigned int width_ = 0;
	unsigned int height_ = 0;
	int mode_ = 0;
	int state_ = Idle;
	int lens_ = 512;

	bool swMeter_ = true;
	bool winChanged_ = false;
	bool windowValid_ = false;
	int winX_ = 0;
	int winY_ = 0;
	unsigned int winW_ = 0;
	unsigned int winH_ = 0;

	/* Continuous AF: hill climb around the focused position. */
	bool caf_ = false;
	int cafDir_ = 0;
	int cafStep_ = 0;
	int cafBest_ = -1;
	double cafBestFv_ = 0.0;
	double cafRef_ = 0.0;
	int cafHold_ = 0;
	int cafReversals_ = 0;
	int cafCool_ = 0;
	unsigned int cafLog_ = 0;

	bool scanning_ = false;
	int probeIndex_ = 0;
	int hold_ = 0;
	double fv_[16] = {};
	int best_ = -1;
	double bestFv_ = 0.0;
	int parkPos_ = 512;
	int sweepFrames_ = 0;
	int monitor_ = 0;
};

} /* namespace libcamera */
