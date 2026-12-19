/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "controls.h"
#include "isp.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <vector>
#include <linux/media.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <libcamera/base/log.h>
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/media_object.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(Rubens)

namespace {

std::string lensFor(MediaDevice *media, const MediaEntity *sensor)
{
	for (const auto *entity : sensor->ancillaryEntities())
		if (entity->function() == MEDIA_ENT_F_LENS)
			return entity->deviceNode();

	/* The vendor ISP can register the main lens without an ancillary link.
	 * On Rubens the DW9800V actuator is driven by the compatible dw9768
	 * driver and appears as "dw9768 8-000c". Accept a single match on
	 * known DW9768/DW9800 compatible names. */
	std::string path;
	for (const auto *entity : media->entities()) {
		if (entity->function() != MEDIA_ENT_F_LENS)
			continue;
		const std::string &name = entity->name();
		if (name.rfind("dw9768 ", 0) != 0 && name.rfind("dw9800 ", 0) != 0)
			continue;
		if (!path.empty())
			return {};
		path = entity->deviceNode();
	}
	return path;
}

} /* namespace */

void RubensControls::describe(MediaDevice *media, unsigned int sensor, const Size &size,
			      bool motor, ControlInfoMap::Map &map)
{
	/* Per-sensor neutral WB baseline from Rubens ISP_param.db entry[0] ct2. */
	static constexpr double rubensWbFactory[4][2] = {
		{ 742., 1252. }, /* IMX582 */
		{ 813., 1243. }, /* IMX596 */
		{ 791., 1055. }, /* GC02M1 */
		{ 842., 1036. }, /* S5K4H7 */
	};
	if (sensor < 4) {
		factory_[0] = rubensWbFactory[sensor][0];
		factory_[1] = rubensWbFactory[sensor][1];
	}
	sensorSize_ = size;
	/* The two Sony modules show a larger residual warm cast. Keep
	 * the narrower neutral range on Macro and Ultra Wide. */
	neutralRadius_ = sensor < 2 ? 0.14 : 0.10;
	minGain_ = rubensMinGain[sensor];
	maxGain_ = rubensMaxGain[sensor];
	map[&controls::AeEnable] = ControlInfo(false, true, true);
	map[&controls::AwbEnable] = ControlInfo(false, true, true);
	MediaEntity *entity = media->getEntityByName("sensor" + std::to_string(sensor));
	if (!entity || entity->deviceNode().empty())
		return;

	std::string prefix = "/sys/class/video4linux/" +
		entity->deviceNode().substr(entity->deviceNode().find_last_of('/') + 1) +
		"/device/rubens_";
	std::ifstream wb(prefix + "awb");
	double r, gr, gb, b, refR, refGr, refGb, refB;
	if (wb >> r >> gr >> gb >> b >> refR >> refGr >> refGb >> refB &&
	    std::min({ r, gr, gb, b, refR, refGr, refGb, refB }) > 0) {
		const double green = (gr + gb) / (refGr + refGb);
		/* Correct the base ISP gains for module-to-reference variation. */
		factory_[0] *= std::clamp(refR * green / r, 0.85, 1.15);
		factory_[1] *= std::clamp(refB * green / b, 0.85, 1.15);
	}
	std::ifstream lsc(prefix + "lsc", std::ios::binary);
	if (lsc) {
		std::vector<uint8_t> buf((std::istreambuf_iterator<char>(lsc)),
					 std::istreambuf_iterator<char>());
		if (!rubens_set_otp_lsc(size.width, size.height, buf.data(), buf.size()))
			LOG(Rubens, Info) << "Applied per-unit OTP LSC calibration for sensor" << sensor;
	}
	if (!motor)
		return;

	std::ifstream af(prefix + "focus");
	int nearCm, farCm;
	if (!(af >> nearCm >> near_ >> farCm >> far_) || nearCm < 3 ||
	    nearCm >= farCm || far_ <= 0 || near_ > 1023 || near_ - far_ < 32) {
		LOG(Rubens, Warning) << "No valid focus calibration, leaving the lens parked";
		return;
	}
	lensDevice_ = lensFor(media, entity);
	if (!hasFocus()) {
		LOG(Rubens, Warning) << "No lens attached to sensor0";
		return;
	}
	minD_ = 100.f / farCm;
	maxD_ = 100.f / nearCm;
	map[&controls::AfMode] = ControlInfo(controls::AfModeValues, controls::AfModeContinuous);
	map[&controls::AfTrigger] = ControlInfo(controls::AfTriggerValues);
	map[&controls::AfMetering] = ControlInfo(controls::AfMeteringValues);
	map[&controls::AfPause] = ControlInfo(controls::AfPauseValues);
	map[&controls::AfWindows] = ControlInfo(Rectangle{}, Rectangle(size), Span<const Rectangle, 1>{ { Rectangle{} } });
	map[&controls::LensPosition] = ControlInfo(minD_, maxD_, std::clamp(2.f, minD_, maxD_));

	/* Load per-unit PDAF PD01 4x20 optical GainMap and PD02 8x8 DCC grid. */
	pdafSlope_ = 0;
	pdafGridValid_ = false;
	pdafGainValid_ = false;
	std::ifstream pd(prefix + "pdaf", std::ios::binary);
	if (pd) {
		std::vector<uint8_t> buf((std::istreambuf_iterator<char>(pd)),
					 std::istreambuf_iterator<char>());
		const char m1[] = "PD01";
		if (buf.size() >= 16 + 240 * 2 &&
		    std::equal(m1, m1 + 4, buf.begin()) &&
		    buf[12] == 4 && buf[13] == 0 && buf[14] == 20 && buf[15] == 0) {
			auto u16le = [&](size_t idx) -> uint16_t {
				size_t o = 16 + idx * 2;
				return uint16_t(buf[o] | (buf[o + 1] << 8));
			};
			bool ok = true;
			double peakL = 0, peakR = 0;
			for (size_t i = 0; i < 80; ++i) {
				double left = u16le(80 + i);
				double right = u16le(160 + i);
				if (left < 100 || left > 2048 || right < 100 || right > 2048) {
					ok = false;
					break;
				}
				peakL = std::max(peakL, left);
				peakR = std::max(peakR, right);
			}
			if (ok) {
				/* Keep centre gain ~= 1.0 and flatten corner vignetting. */
				double ref = 0.5 * (peakL + peakR);
				for (size_t i = 0; i < 80; ++i) {
					pdafGain_.left[i] = ref / double(u16le(80 + i));
					pdafGain_.right[i] = ref / double(u16le(160 + i));
				}
				pdafGainValid_ = true;
			}
		}
		const char magic[] = "PD02";
		auto it = std::search(buf.begin(), buf.end(), magic, magic + 4);
		if (it != buf.end()) {
			size_t pos = static_cast<size_t>(it - buf.begin());
			if (pos + 16 + 64 * 2 <= buf.size()) {
				uint8_t gx = buf[pos + 12];
				uint8_t gy = buf[pos + 13];
				if (gx == 8 && gy == 8) {
					auto u16le = [&](size_t idx) -> uint16_t {
						size_t o = pos + 16 + idx * 2;
						return uint16_t(buf[o] | (buf[o + 1] << 8));
					};
					double fallback = (near_ - far_) / 2.0;
					bool ok = true;
					for (size_t i = 0; i < 64; ++i) {
						double s = u16le(i) / 64.0;
						if (s < fallback * 0.4 || s > fallback * 2.5) {
							ok = false;
							break;
						}
						pdafGrid_[i] = s;
					}
					if (ok) {
						pdafGridValid_ = true;
						pdafSlope_ = (pdafGrid_[27] + pdafGrid_[28] +
							      pdafGrid_[35] + pdafGrid_[36]) / 4.0;
					}
				}
			}
		}
	}
	LOG(Rubens, Info) << "Main lens " << lensDevice_ << " calibrated " << far_ << ".." << near_
			  << " pdaf_center_slope=" << (pdafSlope_ > 0 ? pdafSlope_ : (near_ - far_) / 2.0)
			  << (pdafGridValid_ ? " (8x8 DCC)" : " (fallback)")
			  << (pdafGainValid_ ? " +PD01 GainMap" : "");
}

void RubensControls::start()
{
	stop();
	ae_ = awb_ = true;
	settle_ = 2;
	metering_ = controls::AfMeteringAuto;
	gains_ = factory_;
	wbDirection_ = {};
	window_ = {};
	score_ = reference_ = 0;
	afo_ = aao_ = false;
	mode_ = controls::AfModeContinuous;
	pause_ = controls::AfPauseStateRunning;
	if (!hasFocus())
		return;

	lens_.reset(open(lensDevice_.c_str(), O_RDWR | O_CLOEXEC));
	v4l2_queryctrl query{};
	query.id = V4L2_CID_FOCUS_ABSOLUTE;
	if (!lens_.isValid() || ioctl(lens_.get(), VIDIOC_QUERYCTRL, &query) ||
	    (query.flags & V4L2_CTRL_FLAG_DISABLED) || far_ < query.minimum || near_ > query.maximum) {
		LOG(Rubens, Error) << "Cannot control " << lensDevice_;
		lens_.reset();
		state_ = controls::AfStateFailed;
		return;
	}
	v4l2_control pos{};
	pos.id = V4L2_CID_FOCUS_ABSOLUTE;
	dac_ = ioctl(lens_.get(), VIDIOC_G_CTRL, &pos) ? query.default_value : pos.value;
	dac_ = std::clamp(dac_, far_, near_);
	move(far_ + (near_ - far_) / 5);
	warmup_ = 10;
	trigger();
}

void RubensControls::stop()
{
	lens_.reset();
	plan_.clear();
	state_ = controls::AfStateIdle;
	low_ = cooldown_ = hold_ = warmup_ = 0;
	stable_ = defocus_ = 0;
	guided_ = selectScan_ = phaseFresh_ = false;
	settling_ = controls::AfStateIdle;
}

void RubensControls::move(int target)
{
	target_ = std::clamp(target, far_, near_);
	first_ = -1;
}

/* Never issue a burst of writes while the DW9800V is still moving.
 * One bounded step per frame also keeps the camera thread responsive. */
void RubensControls::advanceLens()
{
	if (!lens_.isValid() || target_ == dac_ || pause_ == controls::AfPauseStatePaused)
		return;
	const int next = dac_ + std::clamp(target_ - dac_, -96, 96);
	v4l2_control control{};
	control.id = V4L2_CID_FOCUS_ABSOLUTE;
	control.value = next;
	if (ioctl(lens_.get(), VIDIOC_S_CTRL, &control) || control.value != next) {
		LOG(Rubens, Error) << "Lens rejected DAC " << next;
		state_ = controls::AfStateFailed;
		plan_.clear();
		lens_.reset();
		return;
	}
	dac_ = next;
	stable_ = defocus_ = 0;
	hold_ = 2;
}

void RubensControls::phase(std::optional<double> lag)
{
	phaseFresh_ = true;
	if (!lens_.isValid() || hold_ || dac_ != target_) {
		stable_ = 0;
		return;
	}
	if (!lag) {
		if (stable_ > 0)
			--stable_;
		return;
	}
	if (!stable_ || std::abs(*lag - lag_) > 0.10) {
		lag_ = *lag;
		stable_ = 1;
	} else {
		lag_ = (lag_ + *lag) / 2;
		stable_ = std::min(stable_ + 1, 3u);
	}
}

double RubensControls::pdafSlopeAt(const Rectangle &window) const
{
	double fallback = (near_ - far_) / 2.0;
	if (!pdafGridValid_)
		return pdafSlope_ > 0 ? pdafSlope_ : fallback;
	if (!sensorSize_.width || !sensorSize_.height || !window.width || !window.height)
		return pdafSlope_;

	double nx = (window.x + window.width * 0.5) / sensorSize_.width;
	double ny = (window.y + window.height * 0.5) / sensorSize_.height;
	double gx = std::clamp(nx * 7.0, 0.0, 7.0);
	double gy = std::clamp(ny * 7.0, 0.0, 7.0);
	int x0 = int(gx), y0 = int(gy);
	int x1 = std::min(x0 + 1, 7), y1 = std::min(y0 + 1, 7);
	double fx = gx - x0, fy = gy - y0;
	double top = pdafGrid_[y0 * 8 + x0] * (1.0 - fx) + pdafGrid_[y0 * 8 + x1] * fx;
	double bot = pdafGrid_[y1 * 8 + x0] * (1.0 - fx) + pdafGrid_[y1 * 8 + x1] * fx;
	return top * (1.0 - fy) + bot * fy;
}

int RubensControls::estimate() const
{
	/* IMX582 has one pixel of structural offset in an eight-pixel
	 * pitch. Bilinearly sample the unit EEPROM PD02 8x8 DCC grid at
	 * the active AF window center when available. */
	double slope = pdafSlopeAt(window_);
	double delta = (lag_ + 1. / 8.) * slope;
	return std::clamp(dac_ - int(std::lround(delta)), far_, near_);
}

float RubensControls::dioptres() const
{
	return minD_ + (maxD_ - minD_) * (dac_ - far_) / (near_ - far_);
}

void RubensControls::setManualLens(int dac)
{
	plan_.clear();
	state_ = controls::AfStateIdle;
	move(dac);
}

void RubensControls::trigger()
{
	if (!lens_.isValid() || mode_ == controls::AfModeManual)
		return;
	parked_ = dac_;
	state_ = controls::AfStateScanning;
	selectScan_ = true;
	settling_ = controls::AfStateIdle;
	plan_.clear();
	low_ = cooldown_ = defocus_ = 0;
}

void RubensControls::beginScan(bool allowPhase)
{
	selectScan_ = false;
	guided_ = allowPhase && stable_ >= 2;
	refining_ = guided_;
	step_ = 0;
	best_ = 0;
	worst_ = 1e9;
	peak_ = dac_;
	plan_.clear();
	bool centreFirst = false;
	if (guided_) {
		const int centre = estimate();
		const int step = std::max(1, (near_ - far_) / 24);
		const int span = stable_ >= 3 ? 1 : 2;
		for (int i = -span; i <= span; ++i) {
			int pos = std::clamp(centre + i * step, far_, near_);
			if (plan_.empty() || plan_.back() != pos)
				plan_.push_back(pos);
		}
		/* When already near the predicted centre, sample it first
		 * instead of detouring to an outer endpoint. */
		if (plan_.size() >= 3 && std::abs(dac_ - centre) <= step / 2) {
			auto it = std::min_element(plan_.begin(), plan_.end(),
						   [this](int a, int b) {
							   return std::abs(a - dac_) < std::abs(b - dac_);
						   });
			std::iter_swap(plan_.begin(), it);
			centreFirst = true;
		}
		LOG(Rubens, Info) << "PDAF guide lag=" << lag_ << " from=" << dac_
				   << " target=" << centre << " pts=" << plan_.size();
	} else {
		for (int i = 0; i <= 6; ++i)
			plan_.push_back(far_ + i * (near_ - far_) / 6);
	}
	if (!centreFirst &&
	    std::abs(dac_ - plan_.back()) < std::abs(dac_ - plan_.front()))
		std::reverse(plan_.begin(), plan_.end());
	move(plan_.front());
}

void RubensFocusWindow::apply(const ControlList &ctl, const Size &sensor)
{
	if (auto mode = ctl.get(controls::AfMetering))
		metering = *mode;
	if (!ctl.contains(controls::AfWindows.id()))
		return;

	const ControlValue &value = ctl.get(controls::AfWindows.id());
	if (!value.numElements())
		requested = {};
	else if (value.isArray())
		requested = value.get<Span<const Rectangle>>()[0];
	else
		requested = value.get<Rectangle>();
	requested = requested.boundedTo(Rectangle(sensor));
}

Rectangle RubensFocusWindow::visible(const Rectangle &crop) const
{
	if (metering == controls::AfMeteringWindows) {
		const Rectangle clipped = requested.boundedTo(crop);
		if (clipped.width && clipped.height)
			return clipped;
	}

	/* Phase and contrast should meter the same part of the visible scene. */
	return Size(crop.width / 2, crop.height / 2).centeredTo(crop.center());
}

void RubensControls::apply(const ControlList &ctl, const Rectangle &window)
{
	if (auto enable = ctl.get(controls::AeEnable))
		ae_ = *enable;
	else if (ctl.get(controls::ExposureTime) || ctl.get(controls::AnalogueGain))
		ae_ = false;
	if (auto enable = ctl.get(controls::AwbEnable); enable && *enable != awb_) {
		awb_ = *enable;
		wbDirection_ = {};
	}
	if (!lens_.isValid())
		return;

	bool changed = false;
	if (auto mode = ctl.get(controls::AfMode); mode && mode_ != *mode) {
		mode_ = *mode;
		selectScan_ = false;
		settling_ = controls::AfStateIdle;
		move(dac_);
		plan_.clear();
		pause_ = controls::AfPauseStateRunning;
		state_ = controls::AfStateIdle;
		changed = true;
	}
	if (auto pause = ctl.get(controls::AfPause); pause && mode_ == controls::AfModeContinuous) {
		if (*pause == controls::AfPauseResume)
			pause_ = controls::AfPauseStateRunning;
		else if (*pause == controls::AfPauseDeferred && state_ == controls::AfStateScanning)
			pause_ = controls::AfPauseStatePausing;
		else
			pause_ = controls::AfPauseStatePaused;
	}
	if (auto metering = ctl.get(controls::AfMetering))
		metering_ = *metering;
	if (window_ != window) {
		window_ = window;
		stable_ = 0;
		changed = true;
	}
	if (mode_ == controls::AfModeManual) {
		auto d = ctl.get(controls::LensPosition);
		if (d && std::isfinite(*d)) {
			float portion = (std::clamp(*d, minD_, maxD_) - minD_) / (maxD_ - minD_);
			setManualLens(far_ + std::lround(portion * (near_ - far_)));
		}
		return;
	}
	if (mode_ == controls::AfModeAuto && ctl.get(controls::AfTrigger) == controls::AfTriggerCancel) {
		if (selectScan_ || !plan_.empty() || settling_ != controls::AfStateIdle)
			move(parked_);
		selectScan_ = false;
		settling_ = controls::AfStateIdle;
		plan_.clear();
		state_ = controls::AfStateIdle;
	} else if ((changed && mode_ == controls::AfModeContinuous) ||
		   (mode_ == controls::AfModeAuto && ctl.get(controls::AfTrigger) == controls::AfTriggerStart)) {
		trigger();
	}
}

/* Compare spatial gradients over two baselines, suppressing noise and
 * rejecting nearly black/white areas. The region is in NV12 pixels. */
double RubensControls::measure(const uint8_t *y, unsigned int stride, const Rectangle &region)
{
	const int left = region.x, top = region.y;
	const int right = left + region.width, bottom = top + region.height;
	/* Require matching gradients on adjacent scan lines. A plain gradient
	 * magnitude grows with analogue gain even on a flat target. */
	double fine = 0, coarse = 0, energy = 0;
	unsigned int count = 0;
	for (int v = top; v + 8 < bottom; v += 4) {
		for (int u = left; u + 8 < right; u += 4) {
			const uint8_t *p = y + v * stride + u;
			if (*p < 22 || *p > 235)
				continue;
			for (unsigned int axis : { 1u, stride }) {
				const unsigned int cross = axis == 1 ? stride : 1;
				auto gradient = [&](unsigned int offset, unsigned int step) {
					const uint8_t *a = p + offset * cross;
					return a[step * axis] + a[step * axis + cross] - a[0] - a[cross];
				};
				int a = gradient(0, 2), b = gradient(3, 2);
				int c = gradient(0, 8), d = gradient(3, 8);
				fine += a * b;
				coarse += c * d;
				energy += c * c + d * d;
				++count;
			}
		}
	}
	if (count < 64 || coarse < count * 80. || coarse < 0.04 * energy)
		return 0;
	return std::clamp(fine / coarse, 0., 2.);
}

void RubensControls::finish()
{
	bool good = best_ > 0 && best_ > worst_ * 1.07;
	/* A peak at the edge of the local interval may lie beyond
	 * it. Verify weak or unbracketed estimates by a full sweep. */
	auto [loIt, hiIt] = std::minmax_element(plan_.begin(), plan_.end());
	if (guided_ && (!good || (!plan_.empty() &&
				  (peak_ == *loIt || peak_ == *hiIt) &&
				  peak_ != far_ && peak_ != near_))) {
		beginScan(false);
		return;
	}
	move(good ? peak_ : parked_);
	reference_ = good ? best_ : 0;
	settling_ = good ? controls::AfStateFocused : controls::AfStateFailed;
	plan_.clear();
}

void RubensControls::focus(double value)
{
	if (!lens_.isValid() || pause_ == controls::AfPauseStatePaused)
		return;
	if (warmup_)
		--warmup_;
	if (dac_ != target_)
		return;
	if (hold_) {
		--hold_;
		return;
	}
	if (mode_ == controls::AfModeManual || warmup_)
		return;
	/* A deferred pause takes effect only after the last move and its
	 * settle interval. Do not report the last probe as the final peak. */
	if (settling_ != controls::AfStateIdle) {
		state_ = settling_;
		settling_ = controls::AfStateIdle;
		if (pause_ == controls::AfPauseStatePausing)
			pause_ = controls::AfPauseStatePaused;
		cooldown_ = 25;
		low_ = 0;
		LOG(Rubens, Info) << "AF " << (state_ == controls::AfStateFocused
						       ? "peak " : "no contrast ")
				   << dac_ << " score " << best_;
		return;
	}
	if (selectScan_) {
		beginScan(true);
		return;
	}
	if (plan_.empty()) {
		if (mode_ != controls::AfModeContinuous)
			return;
		if (cooldown_) {
			--cooldown_;
			return;
		}
		if (stable_ >= 2 && std::abs(estimate() - dac_) > (near_ - far_) / 8) {
			if (++defocus_ >= 5) {
				trigger();
				return;
			}
		} else {
			defocus_ = 0;
		}
		if ((!reference_ && value > 0) || value < reference_ * 0.72) {
			if (++low_ >= 8)
				trigger();
		} else {
			low_ = 0;
			if (value > 0)
				reference_ = 0.95 * reference_ + 0.05 * value;
		}
		return;
	}

	/* Let two settled frames vote at each position. */
	if (first_ < 0) {
		first_ = value;
		return;
	}
	value = (value + first_) / 2;
	LOG(Rubens, Debug) << "AF probe " << dac_ << " score " << value;
	worst_ = std::min(worst_, value);
	if (value > best_) {
		best_ = value;
		peak_ = dac_;
	}
	if (++step_ >= plan_.size()) {
		if (refining_ || !best_) {
			finish();
			return;
		}
		refining_ = true;
		step_ = 0;
		plan_.clear();
		const int spacing = std::max(1, (near_ - far_) / 24);
		for (int pos : { peak_ - 2 * spacing, peak_ - spacing,
				 peak_ + spacing, peak_ + 2 * spacing })
			if (pos >= far_ && pos <= near_)
				plan_.push_back(pos);
		if (dac_ > peak_)
			std::reverse(plan_.begin(), plan_.end());
	}
	move(plan_[step_]);
}

/* Adapt the exposure product to each module. Allow two frames for
 * register writes to reach the output. Choose 10/20/30 ms shutters under
 * 50 Hz lighting before increasing gain further. */
bool RubensControls::meter(const uint8_t *y, unsigned int stride, const Size &size,
			    double lineNs, int &lines, int &gain, const RubensStats &stats)
{
	if (!ae_ || lineNs <= 0 || stride < size.width)
		return false;
	if (settle_) {
		--settle_;
		return false;
	}
	double error;
	if (stats.exposureError) {
		error = *stats.exposureError;
	} else {
		uint64_t sum = 0;
		unsigned int count = 0;
		for (unsigned int v = 0; v < size.height; v += 8)
			for (unsigned int u = 0; u < size.width; u += 8) {
				unsigned int weight = (u >= size.width / 4 && u < size.width * 3 / 4 &&
						       v >= size.height / 4 && v < size.height * 3 / 4) ? 2 : 1;
				sum += weight * y[v * stride + u];
				count += weight;
			}
		if (!count)
			return false;
		const double mean = double(sum) / count;
		error = std::log2(92. / std::max(1., mean - 21.));
	}
	if (std::abs(error) < 0.10)
		return false;
	const double period = 1e7 / lineNs;
	const double total = lines * double(gain) * std::exp2(std::clamp(error * 0.75, -1., 1.));
	double shutter = total / minGain_;
	if (shutter >= period)
		shutter = std::min(3., std::floor(shutter / period)) * period;
	/* All four Rubens sensors round odd exposure requests up to the
	 * next even line. Use the accepted shutter for gain and AE settling. */
	int nextLines = (std::max(6, int(std::lround(shutter))) + 1) & ~1;
	int nextGain = std::clamp(int(std::lround(total / nextLines)), minGain_, maxGain_);
	if (lines == nextLines && gain == nextGain)
		return false;
	/* A large exposure step changes which patches are usable for AWB.
	 * Don't carry evidence from the old exposure across that transition. */
	const double before = lines * double(gain);
	const double after = nextLines * double(nextGain);
	if (std::max(before, after) > 1.25 * std::min(before, after))
		wbDirection_ = {};
	lines = nextLines;
	gain = nextGain;
	settle_ = 2;
	LOG(Rubens, Debug) << "AE error (EV) " << error << " lines " << lines << " gain " << gain;
	return true;
}

/* Estimate the residual cast after the colour matrix. Meter small
 * neighbourhoods, favouring low saturation relative to luma. Deep
 * shadows, clipped highlights and saturated objects are poor references.
 * Only the RAW gains change, so black stays black and the ISP sees the
 * correction before its tone curve. */
std::optional<std::array<double, 2>>
RubensControls::imageCast(const uint8_t *nv12, unsigned int stride, const Size &size) const
{
	const uint8_t *uv = nv12 + stride * size.height;
	double total = 0, sumU = 0, sumV = 0;
	unsigned int samples = 0;

	for (unsigned int y = 0; y + 3 < size.height; y += 12) {
		const uint8_t *row = uv + y / 2 * stride;
		const uint8_t *luma = nv12 + y * stride;
		for (unsigned int x = 0; x + 3 < size.width; x += 12) {
			++samples;
			const uint8_t *p = row + x;
			double level = (luma[x] + luma[x + 2] + luma[x + 2 * stride] +
					luma[x + 2 * stride + 2]) / 4.;
			if (level < 44 || level > 226)
				continue;
			double u = (p[0] + p[2] + p[stride] + p[stride + 2]) / 4. - 128.;
			double v = (p[1] + p[3] + p[stride + 1] + p[stride + 3]) / 4. - 128.;
			double scale = std::max(level - 16., 64.);
			u /= scale;
			v /= scale;
			/* Taper to zero so a large coloured surface cannot outweigh
			 * a small set of neutral patches through sheer area. */
			double sat = (u * u + v * v) / (4 * neutralRadius_ * neutralRadius_);
			if (sat >= 1.)
				continue;
			double weight = (1. - sat) * (1. - sat);
			weight *= std::min(1., (level - 44.) / 36.);
			sumU += weight * u;
			sumV += weight * v;
			total += weight;
		}
	}
	/* A few bright pixels in an otherwise dark frame are unreliable. */
	if (total < std::max(48., samples * 0.03))
		return std::nullopt;
	return std::array<double, 2>{ sumV / total, sumU / total };
}

void RubensControls::balance(const uint8_t *nv12, unsigned int stride, const Size &size,
			     std::array<unsigned int, 2> applied, const RubensStats &stats)
{
	if (!awb_) {
		/* The lock may have been queued before the last auto frames returned. */
		gains_ = { double(applied[0]), double(applied[1]) };
		return;
	}
	/* Don't mix evidence from different colour spaces. With valid AAO
	 * but too few neutral patches, hold WB until the scene changes. */
	bool raw = stats.exposureError.has_value();
	if (raw != aao_) {
		wbDirection_ = {};
		aao_ = raw;
	}
	auto cast = raw ? stats.cast : imageCast(nv12, stride, size);
	if (!cast) {
		wbDirection_ = {};
		return;
	}

	for (unsigned int i = 0; i < 2; ++i) {
		/* Up to eight requests are in flight. Estimate an absolute target
		 * from this frame's CQ gains, including the weak calibration prior.
		 * Only the distance to that target drives the next request. */
		const double error = (*cast)[i] + 0.035 * std::log(applied[i] / factory_[i]);
		const double distance = std::log(applied[i] / gains_[i]) - (raw ? 1. : 1.2) * error;

		/* Require consistent evidence for longer than the AE settling
		 * interval. A narrower stop band avoids hunting near neutral. */
		constexpr int persistence = 4;
		int &votes = wbDirection_[i];
		const int direction = distance > 0 ? 1 : -1;
		if (votes * direction < 0)
			votes = 0;
		if (std::abs(distance) < (std::abs(votes) == persistence ? 0.006 : 0.018)) {
			votes = 0;
			continue;
		}
		votes = std::clamp(votes + direction, -persistence, persistence);
		if (std::abs(votes) < persistence)
			continue;

		const double step = std::clamp(0.15 * distance, -0.01, 0.01);
		gains_[i] = std::clamp(gains_[i] * std::exp(step),
				       factory_[i] * 0.70, factory_[i] * 1.65);
	}
}

void RubensControls::update(const uint8_t *nv12, size_t length, const Size &size,
			    unsigned int stride, const Rectangle &crop,
			    std::array<unsigned int, 2> appliedGains, const RubensStats &stats)
{
	if (stride < size.width || size_t(stride) * size.height * 3 / 2 > length)
		return;
	if (lens_.isValid()) {
		if (!phaseFresh_)
			stable_ = 0;
		phaseFresh_ = false;
		/* AFO energy and image gradients use different scales. Pick one
		 * at scan start. If AFO drops out, restart once on gradients. */
		if (selectScan_)
			afo_ = stats.contrast.has_value();
		if (afo_ && !stats.contrast) {
			afo_ = false;
			reference_ = 0;
			if (!plan_.empty())
				beginScan(false);
		}
		if (afo_) {
			score_ = *stats.contrast;
		} else {
			const Rectangle output(size);
			score_ = measure(nv12, stride, window_.transformedBetween(crop, output).boundedTo(output));
		}
		focus(score_);
	}
	balance(nv12, stride, size, appliedGains, stats);
}

std::array<unsigned int, 2> RubensControls::colourGains() const
{
	return { static_cast<unsigned int>(std::lround(gains_[0])),
		 static_cast<unsigned int>(std::lround(gains_[1])) };
}

void RubensControls::metadata(ControlList &md) const
{
	md.set(controls::AeEnable, ae_);
	md.set(controls::AwbEnable, awb_);
	if (!hasFocus())
		return;
	md.set(controls::AfState, state_);
	md.set(controls::AfMode, mode_);
	md.set(controls::AfPauseState, pause_);
	md.set(controls::AfMetering, metering_);
	if (metering_ == controls::AfMeteringWindows)
		md.set(controls::AfWindows, { window_ });
	if (lens_.isValid())
		md.set(controls::LensPosition, dioptres());
	md.set(controls::FocusFoM, static_cast<int32_t>(std::min(score_ * 10000., double(INT32_MAX))));
}

} /* namespace libcamera */
