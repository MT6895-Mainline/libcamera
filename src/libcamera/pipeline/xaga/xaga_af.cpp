/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "xaga_af.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <linux/videodev2.h>

#include <libcamera/base/log.h>

namespace libcamera {

LOG_DEFINE_CATEGORY(XagaAf)

namespace {

constexpr const char *kLensDevice = "/dev/v4l-subdev32";
constexpr int kLensMin = 0;
constexpr int kLensMax = 1023;
constexpr int kSweepFar = 430;	/* OTP: 430 = far (10 m) */
constexpr int kSweepNear = 821;	/* OTP: 821 = macro (10 cm) */
constexpr int kProbes = 16;
constexpr int kSettle = 4;	/* frames per probe */
/* Coarse-to-fine search (XAGA_AF_FAST). */
constexpr int kCoarseProbes = 6;
constexpr int kFineStep = 25;
/* A probe grid with no contrast at all (flat subject) scores this little. */
constexpr double kMinUsableFv = 0.02;
/* Frame budget for one sweep; a stalled statistics stream must not hang it. */
constexpr int kSweepTimeout = kProbes * (kSettle + 2) + 60;
/*
 * The AF statistics ROI the blob's af_param asks for: 1716x1319 at (1462,1077)
 * with 16 px per block, i.e. the 107x82 grid the AFO header reports.
 */
constexpr int kRoiX = 1462;
constexpr int kRoiY = 1077;
constexpr int kRoiW = 1716;
constexpr int kRoiH = 1319;
constexpr int kBlkPx = 16;
constexpr int kGainUnity = 8192;
/* Continuous AF (hill climb around the focused position). */
constexpr int kCafStep = 16;		/* first fine step, lens units */
constexpr int kCafMinStep = 2;
constexpr int kCafSettle = 2;		/* frames to let the lens settle */
constexpr double kCafTrigger = 0.90;	/* FV drop that starts tracking */
constexpr int kCafReversals = 3;
constexpr int kCafConfirm = 3;		/* frames below threshold to act */

} /* namespace */

void XagaAf::configure(unsigned int width, unsigned int height, bool hasAf)
{
	width_ = width;
	height_ = height;
	hasAf_ = hasAf;
	/*
	 * Scan mode (XAGA_AF_PD=1) owns the lens completely; jump mode (=2 or
	 * "jump") lets this engine acquire the first lock and then hands the
	 * lens to the PD loop, so it must keep working.
	 */
	const char *pd = getenv("XAGA_AF_PD");
	pdOnly_ = pd && atoi(pd) == 1;
	/*
	 * Continuous is the default: applications that do not implement AF at
	 * all (plasma-camera) still get a camera that keeps itself focused,
	 * and one that follows a new metering block when the user clicks.
	 * An application that does send AfMode overrides this in setMode().
	 */
	mode_ = 2;
}

void XagaAf::start()
{
	if (!hasAf_ || fd_ >= 0)
		return;

	fd_ = open(kLensDevice, O_RDWR);
	if (fd_ < 0) {
		LOG(XagaAf, Error) << "Cannot open " << kLensDevice << ": "
				   << strerror(errno);
		return;
	}

	/*
	 * Park at the driver default, then focus the stream by itself.
	 * XAGA_AF_FIXED=<0..1023> pins the lens (manual mode, no sweep): the
	 * PDAF calibration sweeps use one capture per lens position.
	 */
	const char *fixed = getenv("XAGA_AF_FIXED");
	const char *ramp = getenv("XAGA_AF_RAMP");
	int rampStart = 0, rampStep = 0, rampEvery = 0;

	if (ramp && sscanf(ramp, "%d:%d:%d", &rampStart, &rampStep,
			   &rampEvery) == 3 && rampEvery > 0) {
		rampActive_ = true;
		rampPos_ = rampStart;
		rampStep_ = rampStep;
		rampEvery_ = rampEvery;
		mode_ = 0;
		setLens(rampPos_);
		LOG(XagaAf, Info) << "AF ramp from lens " << lens_ << " step "
				  << rampStep_ << " every " << rampEvery_
				  << " frames (XAGA_AF_RAMP)";
	} else if (fixed) {
		mode_ = 0;
		setLens(atoi(fixed));
		LOG(XagaAf, Info) << "AF pinned at lens " << lens_
				  << " (XAGA_AF_FIXED)";
	} else {
		setLens(512);
	}
	if (pdOnly_) {
		mode_ = 0;
		LOG(XagaAf, Info) << "PD-only AF (XAGA_AF_PD): contrast engine idle,"
				     " lens left at " << lens_;
	} else if (pdRef_) {
		/*
		 * The PD loop drives the lens from an absolute reference, so a
		 * contrast acquisition would only move the subject away from
		 * under it.  It can still be asked for one explicit recovery
		 * sweep later, see XagaCameraData::pdRefStuckTick().
		 */
		mode_ = 0;
		LOG(XagaAf, Info) << "PD-REF: contrast engine idle, lens left at "
				  << lens_;
	} else if (mode_ == 2) {
		trigger();
		LOG(XagaAf, Info) << "continuous AF: initial scan from the stream start";
	}
}

void XagaAf::stop()
{
	if (fd_ >= 0) {
		close(fd_);
		fd_ = -1;
	}
	scanning_ = false;
	state_ = Idle;
}

void XagaAf::setLens(int pos)
{
	struct v4l2_control ctrl = {};

	pos = std::clamp(pos, kLensMin, kLensMax);
	lens_ = pos;
	if (fd_ < 0)
		return;

	ctrl.id = V4L2_CID_FOCUS_ABSOLUTE;
	ctrl.value = pos;
	if (ioctl(fd_, VIDIOC_S_CTRL, &ctrl) < 0)
		LOG(XagaAf, Debug) << "lens set " << pos << ": " << strerror(errno);
}

void XagaAf::setMode(int mode)
{
	int prev = mode_;

	/* PD-only AF: the application cannot hand the lens back to contrast. */
	if ((pdOnly_ || pdRef_) && mode != 0)
		return;

	if (mode != prev)
		LOG(XagaAf, Info) << "af mode " << prev << " -> " << mode
				  << " (0 manual, 1 auto, 2 continuous)";
	mode_ = mode;

	/*
	 * Continuous mode keeps the scene in focus by itself: the first request
	 * that selects it starts a scan, and process() re-triggers when the
	 * focus value collapses (the server re-triggered the same way).
	 */
	if (mode_ == 2 && prev != 2 && !scanning_)
		trigger();
}

void XagaAf::setPdRef(bool on)
{
	if (pdRef_ == on)
		return;

	pdRef_ = on;
	if (!on)
		return;

	/*
	 * Called before start() in the normal flow (configure() sets it from
	 * the XAGA_AF_PD_REF env); if a scan is already running, cancel it so
	 * the lens is not left mid-sweep.
	 */
	if (scanning_) {
		cancel();
		scanning_ = false;
		state_ = Idle;
	}
	mode_ = 0;
	LOG(XagaAf, Info) << "PD-REF: contrast engine idle, lens left at "
			  << lens_;
}

void XagaAf::trigger()
{
	if (!hasAf_)
		return;

	/*
	 * One sweeping scan at a time: a click sends AfWindows and AfTrigger
	 * together, and restarting the sweep for the second of them throws
	 * away the probes already measured.
	 */
	if (scanning_ && !winChanged_)
		return;

	/*
	 * A sweep supersedes any climb in progress: the new window may be on a
	 * completely different subject, so start from a clean state and let
	 * the continuous engine resume once the sweep has parked.
	 */
	caf_ = false;
	cafCool_ = 0;
	cafReversals_ = 0;
	scanning_ = true;
	state_ = Scanning;
	probeIndex_ = 0;
	monitor_ = 0;
	parkPos_ = lens_;	/* where to go back to if the sweep fails */
	sweepFrames_ = 0;

	/*
	 * The coarse-to-fine search is the default: six wide probes, a parabola
	 * through the best three to jump at the estimated peak, then a short
	 * fine pass - nine probes instead of sixteen.  XAGA_AF_FULL_SWEEP=1
	 * selects the old calibrated 16-probe sweep, and XAGA_AF_FAST=1 stays
	 * accepted as an explicit request for the new one.
	 */
	/*
	 * Let the AE settle before scoring anything: the first probes run while
	 * the gain is still ramping, and extra gain means extra noise, which the
	 * sharpness meter reads as extra "detail".  Without this the first probe
	 * (the far end) systematically outscores the real peak.
	 */
	warmup_ = getenv("XAGA_AF_WARMUP") ? atoi(getenv("XAGA_AF_WARMUP")) : 15;

	fast_ = getenv("XAGA_AF_FULL_SWEEP") == nullptr;
	phase_ = 0;
	plan_.clear();
	planIndex_ = 0;
	probeResults_.clear();

	if (fast_) {
		for (int i = 0; i < kCoarseProbes; i++)
			plan_.push_back(kSweepFar + i * (kSweepNear - kSweepFar) /
						     (kCoarseProbes - 1));
		setLens(plan_[0]);
		hold_ = kSettle;
		LOG(XagaAf, Info) << "coarse sweep " << kSweepFar << ".."
				  << kSweepNear << " in " << kCoarseProbes
				  << " steps";
	} else {
		setLens(kSweepFar);
		hold_ = kSettle;
		LOG(XagaAf, Info) << "full sweep " << kSweepFar << ".." << kSweepNear;
	}
}

void XagaAf::cancel()
{
	scanning_ = false;
	state_ = Idle;
}

void XagaAf::setManualLens(int pos)
{
	scanning_ = false;
	state_ = Idle;
	setLens(pos);
}

void XagaAf::setWindow(bool valid, int x, int y, unsigned int w, unsigned int h)
{
	windowValid_ = valid;
	/*
	 * A click only retargets the metering block; the scan it triggers is
	 * the continuous engine's, not a separate mode the application has to
	 * implement.
	 */
	if (valid != windowValid_ || x != winX_ || y != winY_ ||
	    w != winW_ || h != winH_)
		winChanged_ = true;
	windowValid_ = valid;
	winX_ = x;
	winY_ = y;
	winW_ = w;
	winH_ = h;
}

double XagaAf::measure(const uint8_t *stats, unsigned int len) const
{
	unsigned int bx, by, off, size, n, k;
	unsigned long long sumW = 0, sumSrc = 0;
	int x0 = 0, y0 = 0, x1, y1;
	const uint8_t *p;

	if (!stats || len < 0x14)
		return 0.0;

	memcpy(&bx, stats + 0x04, 4);
	memcpy(&by, stats + 0x08, 4);
	memcpy(&off, stats + 0x0c, 4);
	memcpy(&size, stats + 0x10, 4);
	if (!bx || !by || off + size > len || size < bx * by * 32) {
		LOG(XagaAf, Debug) << "afo bad header bx " << bx << " by " << by
				   << " off " << off << " size " << size
				   << " len " << len;
		return 0.0;
	}

	n = bx * by;
	p = stats + off;

	/* Restrict to the clicked window, expressed in sensor pixels. */
	x1 = bx;
	y1 = by;
	if (windowValid_) {
		int wx0 = std::max(winX_, kRoiX);
		int wy0 = std::max(winY_, kRoiY);
		int wx1 = std::min<int>(winX_ + winW_, kRoiX + kRoiW);
		int wy1 = std::min<int>(winY_ + winH_, kRoiY + kRoiH);

		if (wx1 > wx0 && wy1 > wy0) {
			x0 = (wx0 - kRoiX) / kBlkPx;
			y0 = (wy0 - kRoiY) / kBlkPx;
			x1 = (wx1 - kRoiX + kBlkPx - 1) / kBlkPx;
			y1 = (wy1 - kRoiY + kBlkPx - 1) / kBlkPx;
		}
	}

	for (unsigned int y = y0; y < static_cast<unsigned int>(y1); y++) {
		for (unsigned int x = x0; x < static_cast<unsigned int>(x1); x++) {
			const uint8_t *q;
			uint32_t w;
			uint16_t src;

			k = y * bx + x;
			if (k >= n)
				continue;
			q = p + static_cast<size_t>(k) * 32;
			memcpy(&w, q + 0x08, 4);
			memcpy(&src, q + 0x00, 2);

			/* A saturated block flattens the focus curve: skip it. */
			if (src >= 250)
				continue;
			sumW += w;
			sumSrc += src;
		}
	}

	if (!sumSrc) {
		LOG(XagaAf, Debug) << "afo no src, sumW " << sumW << " blocks "
				   << (x1 - x0) * (y1 - y0);
		return 0.0;
	}

	return static_cast<double>(sumW) / static_cast<double>(sumSrc);
}

/*
 * Refine plan: take the best coarse probe, fit a parabola through it and its
 * two neighbours to estimate where the peak really is, then probe the
 * estimate and one step to each side.  A one-sided bracket (the peak is at an
 * end of the range) keeps the coarse position.
 */
void XagaAf::buildRefinePlan()
{
	plan_.clear();

	if (probeResults_.empty())
		return;

	size_t best = 0;
	for (size_t i = 1; i < probeResults_.size(); i++)
		if (probeResults_[i].second > probeResults_[best].second)
			best = i;

	int est = probeResults_[best].first;

	if (best == 0 && probeResults_.size() >= 2) {
		/*
		 * The peak is at (or beyond) the far end, so there is no left
		 * neighbour to fit: the real maximum lies between this probe and
		 * the next one, so aim at the middle of that gap.
		 */
		est = (probeResults_[0].first + probeResults_[1].first) / 2;
	} else if (best + 1 == probeResults_.size() && best > 0) {
		est = (probeResults_[best].first + probeResults_[best - 1].first) / 2;
	} else if (best > 0 && best + 1 < probeResults_.size()) {
		const double x0 = probeResults_[best - 1].first;
		const double y0 = probeResults_[best - 1].second;
		const double x1 = probeResults_[best].first;
		const double y1 = probeResults_[best].second;
		const double x2 = probeResults_[best + 1].first;
		const double y2 = probeResults_[best + 1].second;
		const double d = (x1 - x0) * (x1 - x2) * (x0 - x2);

		if (d != 0.0) {
			const double a = (x2 * (y1 - y0) + x1 * (y0 - y2) +
					  x0 * (y2 - y1)) / d;

			if (a > 0.0) {
				const double b = (x2 * x2 * (y0 - y1) +
						  x1 * x1 * (y2 - y0) +
						  x0 * x0 * (y1 - y2)) / d;
				const double vertex = -b / (2.0 * a);

				if (vertex > kSweepFar && vertex < kSweepNear)
					est = static_cast<int>(std::lround(vertex));
			}
		}
	}

	est = std::clamp(est, kSweepFar, kSweepNear);
	plan_.push_back(est);
	if (est - kFineStep >= kSweepFar)
		plan_.push_back(est - kFineStep);
	if (est + kFineStep <= kSweepNear)
		plan_.push_back(est + kFineStep);
}

void XagaAf::finishFast()
{
	if (probeResults_.empty()) {
		scanning_ = false;
		state_ = Failed;
		setLens(parkPos_);
		return;
	}

	size_t best = 0;
	for (size_t i = 1; i < probeResults_.size(); i++)
		if (probeResults_[i].second > probeResults_[best].second)
			best = i;

	if (probeResults_[best].second < kMinUsableFv) {
		/* Flat subject: no maximum, go back where we were. */
		scanning_ = false;
		state_ = Failed;
		setLens(parkPos_);
		LOG(XagaAf, Info) << "coarse sweep found no usable focus value (best "
				  << probeResults_[best].second << "), lens back to "
				  << parkPos_;
		return;
	}

	/*
	 * The last three probes bracket the estimate; a parabola through them
	 * gives a sub-step position.  Fall back to the best probe when the fit
	 * is not a maximum.
	 */
	int pos = probeResults_[best].first;

	/*
	 * Fit the neighbours that are adjacent in *position*, not in the order
	 * the probes were taken: the refine plan appends [est, est-25, est+25],
	 * so the last three results are not sorted and a fit through them can
	 * point anywhere.
	 */
	std::vector<size_t> order(probeResults_.size());
	for (size_t i = 0; i < order.size(); i++)
		order[i] = i;
	std::sort(order.begin(), order.end(), [this](size_t a, size_t b) {
		return probeResults_[a].first < probeResults_[b].first;
	});

	size_t at = 0;
	while (at < order.size() && order[at] != best)
		at++;

	if (at > 0 && at + 1 < order.size()) {
		const size_t lo = order[at - 1];
		const size_t hi = order[at + 1];
		const double x0 = probeResults_[lo].first;
		const double y0 = probeResults_[lo].second;
		const double x1 = probeResults_[best].first;
		const double y1 = probeResults_[best].second;
		const double x2 = probeResults_[hi].first;
		const double y2 = probeResults_[hi].second;
		const double d = (x1 - x0) * (x1 - x2) * (x0 - x2);

		if (d != 0.0) {
			const double a = (x2 * (y1 - y0) + x1 * (y0 - y2) +
					  x0 * (y2 - y1)) / d;

			if (a > 0.0) {
				const double b = (x2 * x2 * (y0 - y1) +
						  x1 * x1 * (y2 - y0) +
						  x0 * x0 * (y1 - y2)) / d;
				const double vertex = -b / (2.0 * a);

				if (vertex >= kSweepFar && vertex <= kSweepNear)
					pos = static_cast<int>(std::lround(vertex));
			}
		}
	}

	best_ = static_cast<int>(best);
	bestFv_ = probeResults_[best].second;
	cafRef_ = bestFv_;
	caf_ = false;
	cafReversals_ = 0;
	cafCool_ = 0;
	scanning_ = false;
	state_ = Focused;
	setLens(pos);

	LOG(XagaAf, Info) << "coarse sweep done: " << probeResults_.size()
			  << " probes, fv " << bestFv_ << " lens " << lens_;
}

void XagaAf::finish()
{
	if (fast_) {
		finishFast();
		return;
	}

	int best = -1;

	for (int i = 0; i < kProbes; i++)
		if (fv_[i] > 0.0 && (best < 0 || fv_[i] > fv_[best]))
			best = i;

	if (best < 0 || fv_[best] < kMinUsableFv) {
		/*
		 * No block in the metering window had any focus response (a flat
		 * subject - a wall, the sky), so the sweep has no maximum.  Watch
		 * out: leaving the lens at the last probe would park it at the
		 * near end, which looks like "the scan never parks" and is far
		 * out of focus for everything else.  Go back to where it was.
		 */
		scanning_ = false;
		state_ = Failed;
		setLens(parkPos_);
		LOG(XagaAf, Info) << "sweep found no usable focus value (best "
				  << (best < 0 ? 0.0 : fv_[best])
				  << "), lens back to " << parkPos_;
		return;
	}

	best_ = best;
	bestFv_ = fv_[best];
	cafRef_ = bestFv_;
	caf_ = false;
	cafReversals_ = 0;
	cafCool_ = 0;
	scanning_ = false;
	state_ = Focused;
	setLens(kSweepFar + best * (kSweepNear - kSweepFar) / (kProbes - 1));

	LOG(XagaAf, Info) << "sweep done: best probe " << best << " fv "
			  << bestFv_ << " lens " << lens_;
}

void XagaAf::process(const uint8_t *stats, unsigned int len)
{
	if (!hasAf_ || swMeter_)
		return;

	tick(measure(stats, len));
}

void XagaAf::processSw(double fv)
{
	if (!hasAf_ || !swMeter_)
		return;

	tick(fv);
}

void XagaAf::tick(double fv)
{
	if (rampActive_) {
		if (!(rampCount_++ % rampEvery_)) {
			setLens(rampPos_);
			LOG(XagaAf, Info) << "XAGA-AF-RAMP lens " << lens_
					  << " n " << rampCount_ - 1;
			rampPos_ = std::clamp(rampPos_ + rampStep_, kLensMin,
					      kLensMax);
		}
		return;
	}


	/*
	 * A click (a new AfWindows from the application) only moves the
	 * metering block; the engine re-runs its scan on the new block, so an
	 * application without AF support gets "click to focus" for free.
	 */
	if (winChanged_) {
		winChanged_ = false;
		if (mode_ != 0 && hasAf_) {
			LOG(XagaAf, Debug) << "metering window changed, rescan";
			trigger();
			return;
		}
	}

	LOG(XagaAf, Debug) << "fv " << fv << " scanning " << scanning_
			   << " hold " << hold_ << " probe " << probeIndex_;

	/*
	 * While sweeping, a frame without usable AFO data must still advance the
	 * settle counter: the probe then simply scores zero and the sweep moves
	 * on instead of stalling on one bad statistics frame.
	 */
	if (!scanning_ && fv <= 0.0)
		return;

	if (scanning_) {
		if (++sweepFrames_ > kSweepTimeout) {
			LOG(XagaAf, Info) << "sweep timed out at probe "
					  << probeIndex_;
			finish();
			return;
		}

		if (warmup_ > 0) {
			warmup_--;
			return;
		}

		if (hold_ > 0) {
			hold_--;
			return;
		}

		if (fast_) {
			probeResults_.emplace_back(lens_, fv > 0.0 ? fv : 0.0);
			LOG(XagaAf, Debug) << "probe " << probeResults_.size() - 1
					   << " lens " << lens_ << " fv " << fv;

			if (++planIndex_ < plan_.size()) {
				setLens(plan_[planIndex_]);
				hold_ = kSettle;
				return;
			}

			if (phase_ == 0) {
				buildRefinePlan();
				phase_ = 1;
				planIndex_ = 0;
				if (!plan_.empty()) {
					setLens(plan_[0]);
					hold_ = kSettle;
					return;
				}
			}

			finish();
			return;
		}

		fv_[probeIndex_] = fv > 0.0 ? fv : 0.0;
		LOG(XagaAf, Debug) << "probe " << probeIndex_ << " lens " << lens_
				   << " fv " << fv;
		probeIndex_++;
		if (probeIndex_ >= kProbes) {
			finish();
			return;
		}

		setLens(kSweepFar + probeIndex_ * (kSweepNear - kSweepFar) /
			(kProbes - 1));
		hold_ = kSettle;
		return;
	}

	/*
	 * Continuous AF: after the initial scan, keep the lens on the subject
	 * with a hill climb instead of re-sweeping the whole range.
	 *
	 * The subject moving (or the phone being moved) shows up as the
	 * window's sharpness dropping; step the lens in the direction that
	 * last improved it, and when a step makes it worse reverse with half
	 * the step.  A few reversals, or a step below kCafMinStep, mean we are
	 * sitting on the peak: park there and go back to monitoring.  This is
	 * the cheap, local part of what the vendor does continuously.
	 */
	if (mode_ == 2 && state_ == Focused && swMeter_) {
		static const struct {
			double trig;
			int step, settle, rev;
			double full, recover;
		} cfg = {
			getenv("XAGA_AF_CAF_TRIG") ?
				atof(getenv("XAGA_AF_CAF_TRIG")) : kCafTrigger,
			getenv("XAGA_AF_CAF_STEP") ?
				atoi(getenv("XAGA_AF_CAF_STEP")) : kCafStep,
			getenv("XAGA_AF_CAF_SETTLE") ?
				atoi(getenv("XAGA_AF_CAF_SETTLE")) : kCafSettle,
			getenv("XAGA_AF_CAF_REVERSALS") ?
				atoi(getenv("XAGA_AF_CAF_REVERSALS")) : kCafReversals,
			/* Fraction of the reference lost before a full sweep
			 * replaces the local climb. */
			getenv("XAGA_AF_CAF_FULL") ?
				atof(getenv("XAGA_AF_CAF_FULL")) : 0.80,
			/* Fraction the climb must recover, else it escalates. */
			getenv("XAGA_AF_CAF_RECOVER") ?
				atof(getenv("XAGA_AF_CAF_RECOVER")) : 0.60,
		};

		if (getenv("XAGA_AF_LOG") && (++cafLog_ % 30) == 0)
			LOG(XagaAf, Info) << "caf monitor fv " << fv
					  << " ref " << cafRef_
					  << " trig " << cfg.trig
					  << " state " << state_
					  << " mode " << mode_
					  << " scanning " << scanning_
					  << " caf " << caf_
					  << " confirm " << monitor_
					  << " cool " << cafCool_
					  << " lens " << lens_;

		if (!caf_) {
			/*
			 * The reference follows the scene brightness with a slow
			 * rise.  It must NOT jump to every high sample: the
			 * metric jitters with AE, and a reference that chases the
			 * noise ratchets up until no real defocus can reach it -
			 * which is exactly how the continuous AF went quiet after
			 * a while.  Upward movement is 2 % per frame; a genuine
			 * change settles in over a second.
			 */
			if (cafCool_ > 0) {
				cafCool_--;
				return;
			}
			if (fv > cafRef_)
				cafRef_ += (fv - cafRef_) * 0.02;
			if (cafRef_ > 0.0 && fv < cafRef_ * cfg.trig) {
				if (++monitor_ < kCafConfirm)
					return;
				monitor_ = 0;
				/*
				 * How far out of focus we are decides how to look
				 * for the subject again.  A small drop is the
				 * subject drifting: a local climb finds it.  A
				 * large one means the subject (or the camera)
				 * moved a long way, and no local step can cross
				 * that - sweep the range instead.  Between the
				 * two, scale the stride with the delta so a big
				 * move is covered in a few steps rather than
				 * dozens.
				 */
				double drop = cafRef_ > 0.0 ?
					      1.0 - fv / cafRef_ : 1.0;

				if (drop > cfg.full) {
					LOG(XagaAf, Info) << "caf lost focus (fv "
							  << fv << " ref " << cafRef_
							  << "), full rescan";
					trigger();
					return;
				}

				caf_ = true;
				cafDir_ = 0;
				cafStep_ = std::clamp<int>(
					static_cast<int>(cfg.step * (1.0 + drop * 3.0)),
					2, 96);
				cafBest_ = lens_;
				cafBestFv_ = fv;
				cafReversals_ = 0;
				cafHold_ = std::max(1, cfg.settle);
				LOG(XagaAf, Info) << "caf start fv " << fv
						   << " ref " << cafRef_
						   << " trig " << cfg.trig;
			} else {
				monitor_ = 0;
			}
			return;
		}

		if (cafHold_ > 0) {
			cafHold_--;
			return;
		}

		if (fv > cafBestFv_) {
			cafBestFv_ = fv;
			cafBest_ = lens_;
		} else if (cafDir_) {
			cafDir_ = -cafDir_;
			cafStep_ = std::max(kCafMinStep, cafStep_ / 2);
			if (++cafReversals_ >= std::max(1, cfg.rev) ||
			    cafStep_ <= kCafMinStep) {
				/* On the peak: park and monitor again. */
				setLens(cafBest_);
				caf_ = false;
				cafCool_ = 30;
				if (cafRef_ > 0.0 &&
				    cafBestFv_ < cafRef_ * cfg.recover) {
					LOG(XagaAf, Info) << "caf did not recover ("
							  << cafBestFv_ << " vs "
							  << cafRef_ << "), full rescan";
					trigger();
					return;
				}
				bestFv_ = cafBestFv_;
				cafRef_ = std::max(cafRef_, cafBestFv_);
				state_ = Focused;
				LOG(XagaAf, Info) << "caf done fv " << cafBestFv_
						  << " lens " << cafBest_;
				return;
			}
		}

		if (!cafDir_)
			cafDir_ = 1;

		setLens(std::clamp(cafBest_ + cafDir_ * cafStep_,
				   kSweepFar, kSweepNear));
		cafHold_ = std::max(1, cfg.settle);
		LOG(XagaAf, Debug) << "caf step dir " << cafDir_ << " step "
				   << cafStep_ << " lens " << lens_
				   << " best " << cafBest_ << "/" << cafBestFv_;
	}
}

} /* namespace libcamera */
