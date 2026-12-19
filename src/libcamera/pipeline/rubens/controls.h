/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <libcamera/base/unique_fd.h>
#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/geometry.h>

#include "phase.h"
#include "stats.h"

namespace libcamera {

class MediaDevice;

/* BASEGAIN is 1024. The S5K4H7 driver advertises 40x but caps writes at 16x. */
inline constexpr int rubensMinGain[] = { 1147, 1024, 1024, 1024 };
inline constexpr int rubensMaxGain[] = { 32768, 16384, 12288, 16384 };

/* Keep the requested window in sensor coordinates across changes in zoom. */
struct RubensFocusWindow {
	int metering = controls::AfMeteringAuto;
	Rectangle requested;

	void apply(const ControlList &ctl, const Size &sensor);
	Rectangle visible(const Rectangle &crop) const;
};

/* The ISP supplies NV12 and metering statistics. The optical calibration
 * belongs to the physical Rubens module, not the selected CQ geometry. */
class RubensControls
{
public:
	void describe(MediaDevice *media, unsigned int sensor, const Size &size,
		      bool motor, ControlInfoMap::Map &map);
	void start();
	void stop();
	const RubensPdafGain *pdafGain() const
	{
		return pdafGainValid_ ? &pdafGain_ : nullptr;
	}
	void apply(const ControlList &controls, const Rectangle &window);
	void update(const uint8_t *nv12, size_t length, const Size &size,
		    unsigned int stride, const Rectangle &crop,
		    std::array<unsigned int, 2> appliedGains, const RubensStats &stats = {});
	bool meter(const uint8_t *y, unsigned int stride, const Size &size,
		   double lineNs, int &lines, int &gain, const RubensStats &stats = {});
	void metadata(ControlList &md) const;

	bool hasFocus() const { return !lensDevice_.empty(); }
	void phase(std::optional<double> lag);
	std::array<unsigned int, 2> colourGains() const;
	void advanceLens();

private:
	void move(int dac);
	void trigger();
	void setManualLens(int dac);
	void beginScan(bool allowPhase);
	int estimate() const;
	void focus(double value);
	void finish();
	float dioptres() const;
	double measure(const uint8_t *y, unsigned int stride, const Rectangle &region);
	void balance(const uint8_t *nv12, unsigned int stride, const Size &size,
		     std::array<unsigned int, 2> applied, const RubensStats &stats);
	std::optional<std::array<double, 2>> imageCast(const uint8_t *nv12, unsigned int stride,
						      const Size &size) const;

	double pdafSlopeAt(const Rectangle &window) const;
	Rectangle window_;
	Size sensorSize_;
	std::string lensDevice_;
	UniqueFD lens_;
	int near_ = 0;
	int far_ = 0;
	float minD_ = 0;
	float maxD_ = 0;
	int mode_ = controls::AfModeContinuous;
	int state_ = controls::AfStateIdle;
	int dac_ = 512;
	int target_ = 512;
	double lag_ = 0;
	double pdafSlope_ = 0;
	double pdafGrid_[64]{};
	bool pdafGridValid_ = false;
	RubensPdafGain pdafGain_{};
	bool pdafGainValid_ = false;
	unsigned int stable_ = 0;
	unsigned int defocus_ = 0;
	bool guided_ = false;
	bool selectScan_ = false;
	int settling_ = controls::AfStateIdle;
	bool phaseFresh_ = false;
	int pause_ = controls::AfPauseStateRunning;
	int metering_ = controls::AfMeteringAuto;
	unsigned int warmup_ = 0;
	unsigned int hold_ = 0;
	unsigned int cooldown_ = 0;
	unsigned int low_ = 0;
	int parked_ = 0;
	int peak_ = 0;
	double best_ = 0;
	double worst_ = 0;
	double first_ = -1;
	double reference_ = 0;
	double score_ = 0;
	bool afo_ = false;
	std::vector<int> plan_;
	size_t step_ = 0;
	bool refining_ = false;
	bool ae_ = true;
	unsigned int settle_ = 0;
	int minGain_ = 1024;
	int maxGain_ = 1024;
	bool awb_ = true;
	bool aao_ = false;
	double neutralRadius_ = 0.10;
	std::array<int, 2> wbDirection_{};
	std::array<double, 2> factory_{ 832., 908. };
	std::array<double, 2> gains_{};
};

} /* namespace libcamera */
