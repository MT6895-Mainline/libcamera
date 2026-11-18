/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <cstdint>
#include <utility>
#include <vector>

namespace libcamera {

/*
 * The MT6895 AF: AFO statistics (partial-meta-1) drive a lens sweep over the
 * VCM subdev, and libcamera controls (AfMode/AfTrigger/AfMetering/AfWindows/
 * LensPosition) are the only interface - the server's /run/xaga-af* files are
 * gone.
 *
 * A trigger runs a coarse-to-fine sweep by default: six wide probes over
 * 430..821, a parabola through the best three to jump at the estimated peak,
 * then three fine probes around it (nine probes, about 2 s at 30 fps).  The
 * calibrated 16-probe sweep is still available with XAGA_AF_FULL_SWEEP=1.
 * A short warm-up before the first probe lets the AE settle, since the
 * sharpness meter reads extra gain as extra detail.  Continuous mode
 * re-triggers the same search when the focus value falls 25 % for 3 frames.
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
	/*
	 * XAGA_AF_PD_REF: the PD loop owns the lens and its reference is an
	 * absolute constant, so a contrast sweep would move the lens behind its
	 * back.  Distinct from pdOnly_ so the PD scan mode keeps its meaning.
	 */
	void setPdRef(bool on);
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
	void finishFast();
	void buildRefinePlan();
	void tick(double fv);

	int fd_ = -1;
	bool hasAf_ = false;
	unsigned int width_ = 0;
	unsigned int height_ = 0;
	int mode_ = 0;
	int state_ = Idle;
	int lens_ = 512;

	/*
	 * XAGA_AF_PD=1: the pipeline drives the lens from PDAF, so this engine
	 * must stay out of the way - no contrast sweep, and AfMode from the
	 * application may not restart one (mode 0 only).
	 */
	bool pdOnly_ = false;
	bool pdRef_ = false;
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

	/*
	 * Coarse-to-fine search (XAGA_AF_FAST): a few wide probes, a parabola
	 * through the best three to jump at the estimated peak, then a short
	 * fine pass around it.  Replaces the 16-probe full sweep.
	 */
	bool fast_ = false;
	int phase_ = 0;
	std::vector<int> plan_;
	size_t planIndex_ = 0;
	std::vector<std::pair<int, double>> probeResults_;

	bool scanning_ = false;
	int warmup_ = 0;
	int probeIndex_ = 0;
	int hold_ = 0;
	double fv_[16] = {};
	int best_ = -1;
	double bestFv_ = 0.0;
	int parkPos_ = 512;
	int sweepFrames_ = 0;
	int monitor_ = 0;

	/*
	 * XAGA_AF_RAMP=<start>:<step>:<every> pins AF and walks the VCM by
	 * itself while the stream runs, so a PDAF lens sweep needs one camera
	 * session instead of one per position.  Each step is logged with the
	 * frame counter, next to the PD offset log lines.
	 */
	bool rampActive_ = false;
	int rampPos_ = 0;
	int rampStep_ = 0;
	unsigned int rampEvery_ = 0;
	unsigned int rampCount_ = 0;
};

} /* namespace libcamera */
