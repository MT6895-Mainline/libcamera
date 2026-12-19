/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "pdaf.h"

#include <algorithm>
#include <cstring>
#include <linux/media-bus-format.h>
#include <linux/v4l2-subdev.h>

#include <libcamera/base/log.h>

#include "libcamera/internal/media_device.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(Rubens)

namespace {

constexpr unsigned int kPdSeninfPad = 6;
constexpr unsigned int kPdSvPad = 17;
constexpr unsigned int kPdSvPad2 = 18;
constexpr unsigned int kPdWidth = RubensPhase::width * 2;
constexpr unsigned int kPdBusCode = MEDIA_BUS_FMT_SBGGR10_1X10;

} /* namespace */

int RubensPdaf::open(MediaDevice &media)
{
	auto *capture = media.getEntityByName("mtk-cam raw-0 sv-imgo-1");
	auto *sv = media.getEntityByName(subdevName);
	if (!capture || !sv)
		return -ENODEV;

	video_ = std::make_unique<V4L2VideoDevice>(capture);
	subdev_ = std::make_unique<RubensSubdevice>(sv);
	int ret = subdev_->open();
	if (!ret)
		ret = video_->open();
	if (ret)
		return ret;

	/* The CAMSV timing generator uses its main-stream geometry even
	 * though VC1 is captured through the RAW node. */
	if (auto *main = media.getEntityByName("mtk-cam camsv-0 main-stream")) {
		mainStream_ = std::make_unique<V4L2VideoDevice>(main);
		return mainStream_->open();
	}
	return 0;
}

/*
 * The CAMSV pipe taps the sensor's PD virtual channel through SENINF pad 6.
 * Both the SENINF pad and the two CAMSV pads have to carry the PD geometry
 * before the raw node is started: mtk_cam_ctx_stream_on() programs the CAMSV
 * from those formats while it walks the ctx's graph.
 */
int RubensPdaf::configure(RubensSubdevice &seninf, RubensSubdevice &raw)
{
	struct v4l2_subdev_format fmt = {};
	int ret;

	fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
	fmt.pad = kPdSeninfPad;
	fmt.format.width = kPdWidth;
	fmt.format.height = RubensPhase::height;
	fmt.format.code = kPdBusCode;
	fmt.format.field = V4L2_FIELD_NONE;
	fmt.format.colorspace = V4L2_COLORSPACE_SRGB;

	ret = seninf.rawIoctl(VIDIOC_SUBDEV_S_FMT, &fmt);
	if (ret) {
		LOG(Rubens, Error) << "SENINF PD S_FMT: " << strerror(errno);
		return -errno;
	}

	/*
	 * The sv pipe takes its geometry from the raw subdev's sv pads.  These
	 * are best effort: the video node's format is what the driver copies
	 * into sv_frame_params, so a rejected subdev format is not fatal.
	 */
	for (unsigned int pad = 0; pad < 2; pad++) {
		struct v4l2_subdev_format sf = fmt;

		sf.pad = pad;
		if (subdev_->rawIoctl(VIDIOC_SUBDEV_S_FMT, &sf))
			LOG(Rubens, Warning) << "camsv S_FMT pad " << pad << ": "
					   << strerror(errno);
	}

	for (unsigned int pad : { kPdSvPad, kPdSvPad2 }) {
		struct v4l2_subdev_format sf = fmt;

		sf.pad = pad;
		if (raw.rawIoctl(VIDIOC_SUBDEV_S_FMT, &sf))
			LOG(Rubens, Warning) << "raw sv S_FMT pad " << pad << ": "
					   << strerror(errno);
	}

	V4L2DeviceFormat format;
	format.fourcc = V4L2PixelFormat(V4L2_PIX_FMT_SBGGR10P);
	format.size = Size(kPdWidth, RubensPhase::height);

	ret = video_->setFormat(&format);
	if (ret) {
		LOG(Rubens, Error) << "PD capture S_FMT: " << strerror(-ret);
		return ret;
	}

	if (mainStream_) {
		V4L2DeviceFormat camFmt;

		camFmt.fourcc = V4L2PixelFormat(V4L2_PIX_FMT_SBGGR10P);
		camFmt.size = Size(kPdWidth, RubensPhase::height);
		ret = mainStream_->setFormat(&camFmt);
		if (ret || camFmt.size != format.size ||
		    camFmt.planes[0].bpl != format.planes[0].bpl) {
			LOG(Rubens, Error) << "CAMSV and sv-imgo-1 geometry mismatch";
			return ret ? ret : -EINVAL;
		}
	}

	stride_ = format.planes[0].bpl;
	/* RAW sv-imgo-1 starts at byte zero. Check the entire RAW10 payload. */
	size_ = format.planes[0].size;
	if (format.fourcc != V4L2PixelFormat(V4L2_PIX_FMT_SBGGR10P) ||
	    format.size != Size(kPdWidth, RubensPhase::height) ||
	    stride_ < RubensPhase::lineBytes ||
	    size_ < static_cast<size_t>(stride_) * RubensPhase::height)
		return -EINVAL;
	LOG(Rubens, Info) << "PDAF capture: " << format.size << " stride "
			<< stride_ << " frame " << size_;

	return 0;
}

/* The RAW context discovers VC1 at stream-on. Register one buffer per
 * media request before starting RAW, then start this node afterwards. */
int RubensPdaf::prepare(unsigned int count)
{
	const size_t bytes = (size_ + 4095 + 4096) & ~4095UL;
	slots_.clear();
	slots_.resize(count);
	for (unsigned int i = 0; i < count; ++i) {
		auto &mem = slots_[i].memory;
		int ret = rubensHeapAlloc(bytes, &mem, true);
		if (ret)
			return ret;
		mem.buffer->setCookie(i);
	}
	return video_->importBuffers(count);
}

int RubensPdaf::start()
{
	int ret = video_->streamOn();
	if (ret)
		return ret;
	frames_ = empty_ = repeated_ = valid_ = 0;
	last_ = 0;
	streaming_ = true;
	return 0;
}

void RubensPdaf::stop()
{
	if (streaming_) {
		/* streamOff() can synchronously return cancelled buffers. */
		streaming_ = false;
		video_->streamOff();
		LOG(Rubens, Info) << "Rubens PDAF frames=" << frames_ << " empty=" << empty_
				  << " repeated=" << repeated_ << " confident=" << valid_;
	}
	if (video_)
		video_->releaseBuffers();
	slots_.clear();
}

RubensPdaf::Sample RubensPdaf::read(FrameBuffer *buffer, const Rectangle &window,
				    const RubensPdafGain *gain)
{
	if (!streaming_ || buffer->cookie() >= slots_.size())
		return {};
	auto &slot = slots_[buffer->cookie()];
	const auto &mem = slot.memory;
	if (mem.buffer.get() != buffer)
		return {};

	const auto &md = buffer->metadata();
	size_t length = md.status == FrameMetadata::FrameSuccess && !md.planes().empty()
				? std::min<size_t>(md.planes()[0].bytesused, mem.len) : 0;
	RubensPhase phase(static_cast<const uint8_t *>(mem.va), stride_, length);
	const uint64_t signature = phase.fingerprint();
	++frames_;
	if (!signature) {
		++empty_;
		return {};
	}
	if (signature == last_ || signature == slot.signature) {
		++repeated_;
		return {};
	}
	last_ = slot.signature = signature;
	auto lag = phase.disparity(window, gain);
	if (lag)
		++valid_;
	return { phase, lag };
}

} /* namespace libcamera */
