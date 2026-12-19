/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "devices.h"
#include "phase.h"

namespace libcamera {

class MediaDevice;

/* IMX582 VC1 joins the RAW media request. Buffer ownership and
 * application stream completion stay with the pipeline handler. */
class RubensPdaf
{
public:
	static constexpr char subdevName[] = "mtk-cam camsv-0";

	struct Sample {
		std::optional<RubensPhase> phase;
		std::optional<double> lag;
	};

	int open(MediaDevice &media);
	int configure(RubensSubdevice &seninf, RubensSubdevice &raw);
	int prepare(unsigned int count);
	int start();
	void stop();
	bool streaming() const { return streaming_; }
	V4L2VideoDevice &video() { return *video_; }
	FrameBuffer *buffer(unsigned int slot) { return slots_[slot].memory.buffer.get(); }
	Sample read(FrameBuffer *buffer, const Rectangle &window, const RubensPdafGain *gain);

private:
	struct Slot {
		RubensMem memory;
		uint64_t signature = 0;
	};

	std::unique_ptr<V4L2VideoDevice> video_;
	std::unique_ptr<RubensSubdevice> subdev_;
	std::unique_ptr<V4L2VideoDevice> mainStream_;
	std::vector<Slot> slots_;
	uint64_t last_ = 0;
	unsigned int frames_ = 0, empty_ = 0, repeated_ = 0, valid_ = 0;
	unsigned int stride_ = 0;
	unsigned int size_ = 0;
	bool streaming_ = false;
};

} /* namespace libcamera */
