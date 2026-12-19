/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Redmi K50 (Rubens) MT6895 ISP 7.1 pipeline, derived from Xaga.
 *
 * Negotiate the RAW resource plan before propagating formats a second time.
 * Try a busy S_FMT on the first media request for CAM_CMD_CONFIG.
 * Queue YUVO, the settings blob, statistics and optional VC1 together.
 * The in-process CCD worker composes one command queue per request.
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <queue>
#include <set>
#include <string>
#include <sys/mman.h>
#include <utility>
#include <vector>

#include <linux/media.h>
#include <linux/media-bus-format.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>

#include <libcamera/base/log.h>
#include <libcamera/base/span.h>
#include <libcamera/base/timer.h>
#include <libcamera/base/utils.h>

#include <libcamera/camera.h>
#include <libcamera/control_ids.h>
#include <libcamera/formats.h>
#include <libcamera/framebuffer.h>
#include <libcamera/property_ids.h>
#include <libcamera/request.h>
#include <libcamera/stream.h>

#include "libcamera/internal/camera.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/dma_buf_allocator.h"
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/v4l2_request.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

#include "controls.h"
#include "denoise_vk.h"
#include "devices.h"
#include "isp.h"
#include "pdaf.h"
#include "photo_worker.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(Rubens)

namespace {

/* --- MTK vendor controls (mtk_camera-v4l2-controls.h) ------------------- */
constexpr uint32_t kMtkSensorBase = 0x00981bd0;
constexpr uint32_t kCidSensorPower = kMtkSensorBase + 25;	/* 0x00981be9 */
constexpr uint32_t kCidRawResourceCalc = 0x00980900 + 0x10d0 + 18;
constexpr uint32_t kMtkCamResourceDefault = 0xffff;

struct MtkResourceRaw {
	int64_t feature;
	uint16_t strategy;
	uint8_t raw_max;
	uint8_t raw_min;
	uint8_t raw_used;
	uint8_t bin;
	uint8_t path_sel;
	uint8_t pixel_mode;
	uint64_t throughput;
	int64_t hw_mode;
};

struct MtkResourceSensor {
	struct v4l2_fract interval;
	uint32_t hblank;
	uint32_t vblank;
	uint64_t pixel_rate;
	uint64_t cust_pixel_rate;
	uint64_t driver_buffered_pixel_rate;
};

struct MtkResource {
	struct v4l2_mbus_framefmt *sink_fmt;
	struct MtkResourceSensor sensor_res;
	struct MtkResourceRaw raw_res;
	uint8_t status;
};

constexpr unsigned int kBufferCount = 8;
/* Keep fusion queues short, especially for a continuous photo source. */
constexpr unsigned int kStillBufferCount = 4;
/* spare media requests / internal-buffer slots, see allocateBuffers() */
constexpr unsigned int kRequestSlack = 4;
constexpr unsigned int kSlotCount = kBufferCount + kRequestSlack;
constexpr unsigned int kStatsNodes = 3;
static_assert(kSlotCount <= RUBENS_MAX_SLOTS);

constexpr Size kPdStreamSize{ RubensPhase::width, RubensPhase::height };

/* Static sensor mounting rotation (degrees clockwise), same for all modules. */
constexpr int kSensorRotation = 270;

constexpr int kDefaultGain = 4096;	/* BASEGAIN, 1024 = 1x on this sensor */
constexpr int kGainUnity = 1024;

} /* namespace */

struct RubensCameraInfo {
	const char *name;
	unsigned int sensor;
	unsigned int scenario;
	Size size;
	Size pixelArray;
	/* Number of frame starts between a sensor write and its image. */
	unsigned int sensorDelay;
	bool front;
	bool af;
	/*
	 * Stream the PDAF CAMSV pipe together with the raw pipe (vendor
	 * "camsv is part of the raw pipeline's ctx" topology) and expose the
	 * two sub-aperture images as extra streams.
	 */
	bool pd = false;
};

#include "profiles.h"

class RubensCameraData : public Camera::Private
{
public:
	RubensCameraData(PipelineHandler *pipe, const std::shared_ptr<MediaDevice> &media,
		       const RubensCameraInfo *info, bool photoSource = false)
		: Camera::Private(pipe), info_(info), photoSource_(photoSource), media_(media)
	{
		describe();
	}

	/* Static properties and controls, safe before any device is opened. */
	void describe();

	/* Open the media devices.  Called lazily from configure(). */
	int init();

	int setupLinks();
	int selectSensorMode(const Size &output);
	int sensorPowerOn();
	void sensorPowerOff();
	int propagateFormats();
	int resourceCalc();
	int allocateBuffers();
	int busySetFormat();
	int streamOn();
	void streamOff();

	/* PDAF CAMSV pipe: joins the raw ctx as a second pipe, see info_->pd */
	void stopPd();
	void handlePdBuffer(FrameBuffer *buffer);
	void completePd(unsigned int slot, const RubensPhase *phase,
			const FrameMetadata *metadata);
	void sensorSetExpGain(int exposure, int gain);

	void applySensor(const ControlList &controls);
	void frameStart(uint32_t sequence);
	uint64_t frameTimestamp(Request *request);

	void releaseSlot(unsigned int index);

	const RubensCameraInfo *info_;
	bool photoSource_ = false;
	bool opened_ = false;
	std::string sensorName_;
	std::string seninfName_;

	std::shared_ptr<MediaDevice> media_;
	std::unique_ptr<RubensSubdevice> sensor_;
	std::unique_ptr<RubensSubdevice> seninf_;
	std::unique_ptr<RubensSubdevice> raw_;
	std::unique_ptr<RubensVideoDevice> video_;
	std::unique_ptr<RubensVideoDevice> metaOut_;
	std::array<std::unique_ptr<RubensVideoDevice>, kStatsNodes> stats_;

	/* One IMX582 phase buffer per RAW media request. */
	RubensPdaf pdaf_;
	Stream pdLStream_;
	Stream pdRStream_;
	std::array<Request *, kSlotCount> pdOwners_{};
	std::array<Rectangle, kSlotCount> pdWindows_{};
	RubensFocusWindow queuedFocus_;

	Stream stream_;
	Stream stillStream_;
	RubensControls threeA_;
	RubensVulkanDenoise denoise_;

	/* Only the two-output configuration needs private ISP buffers. A
	 * photo-only stream can reuse its application buffer after metering. */
	bool dualStream_ = false;
	Size hwSize_;
	unsigned int hwStride_ = 0;
	unsigned int hwFrameSize_ = 0;
	std::vector<RubensMem> hwBufs_;
	RubensPhoto ringPhoto_;
	RubensPhotoWorker photoWorker_;

	unsigned int sensorCode_ = 0;
	Size sensorSize_;
	/*
	 * Frame length in lines (height + vblank).  V4L2_CID_EXPOSURE on this
	 * sensor is in lines: an exposure longer than the frame length makes the
	 * sensor stretch the frame time, which silently halves the frame rate.
	 */
	unsigned int frameLength_ = 0;
	unsigned int activeFrameLength_ = 0;
	unsigned int maxVblank_ = 0;
	double lineTimeNs_ = 0.0;

	std::vector<RubensMem> metaBufs_;
	std::array<std::vector<RubensMem>, kStatsNodes> statsBufs_;

	std::vector<std::unique_ptr<V4L2Request>> requests_;
	std::queue<unsigned int> availableSlots_;

	struct Frame {
		FrameBuffer *hwBuffer;
		FrameBuffer *previewBuffer;
		FrameBuffer *stillBuffer;
		Request *request;
		rubens_frame isp;
		Rectangle window;
		uint32_t sequence;
		bool awb;
		unsigned int slot;
		unsigned int missingStats;
		RubensStats stats{};
		bool sensorScheduled = false;
	};
	struct Exposure {
		int lines;
		int gain;
	};

	std::deque<Frame> pending_;
	unsigned int statsMask_ = 0;
	std::map<uint32_t, Exposure> delayed_;
	std::optional<Exposure> metered_;
	uint32_t queued_ = 0;
	uint32_t lastStart_ = 0;
	int64_t lastTimestamp_ = 0;
	bool sensorAuto_ = true;
	bool queuedAwb_ = true;
	std::array<unsigned int, 2> queuedGains_{};

	bool buffersReady_ = false;
	bool powered_ = false;
	bool streaming_ = false;
	bool signalsConnected_ = false;
	std::map<FrameBuffer *, uint64_t> lastKernelTs_;
	ControlList lastMetadata_;
	unsigned int staleFrames_ = 0;
	int exposure_ = 0;
	int gain_ = 0;
};

class RubensCameraConfiguration : public CameraConfiguration
{
public:
	explicit RubensCameraConfiguration(RubensCameraData *data)
		: data_(data)
	{
	}

	Status validate() override;

private:
	RubensCameraData *data_;
};

class PipelineHandlerRubens : public PipelineHandler
{
public:
	PipelineHandlerRubens(CameraManager *manager)
		: PipelineHandler(manager, kBufferCount)
	{
		statsTimer_.timeout.connect(this, &PipelineHandlerRubens::flushVideo);
	}

	std::unique_ptr<CameraConfiguration> generateConfiguration(Camera *camera,
								   Span<const StreamRole> roles) override;
	int configure(Camera *camera, CameraConfiguration *config) override;
	int exportFrameBuffers(Camera *camera, Stream *stream,
			       std::vector<std::unique_ptr<FrameBuffer>> *buffers) override;
	int start(Camera *camera, const ControlList *controls) override;
	void stopDevice(Camera *camera) override;
	void releaseDevice(Camera *camera) override
	{
		auto *data = cameraData(camera);
		data->sensorPowerOff();
		if (configured_ == data)
			configured_ = nullptr;
	}
	int queueRequestDevice(Camera *camera, Request *request) override;
	bool match(DeviceEnumerator *enumerator) override;

private:
	void captureBufferReady(FrameBuffer *buffer, bool wait = true);
	void statsReady(unsigned int node, FrameBuffer *buffer);
	void flushVideo();
	Timer statsTimer_;
	FrameBuffer *waiting_ = nullptr;

	void drainStillDone();

	RubensCameraData *configured_ = nullptr;
	RubensCameraData *data_ = nullptr;

	RubensCameraData *cameraData(Camera *camera)
	{
		return static_cast<RubensCameraData *>(camera->_d());
	}
};

/* ------------------------------------------------------------------------- */
/* Camera data                                                               */
/* ------------------------------------------------------------------------- */

void RubensCameraData::describe()
{
	properties_.set(properties::Model,
			photoSource_ ? "Back Photo (IMX582)" : info_->name);
	properties_.set(properties::Location,
			info_->front ? properties::CameraLocationFront
				     : properties::CameraLocationBack);
	properties_.set(properties::Rotation, info_->front ? 90 : kSensorRotation);
	properties_.set(properties::PixelArraySize, info_->pixelArray);
	properties_.set(properties::PixelArrayActiveAreas,
			{ Rectangle(info_->pixelArray) });
	properties_.set(properties::ScalerCropMaximum,
			Rectangle(info_->pixelArray));

	ControlInfoMap::Map ctrls;

	ctrls[&controls::ExposureTime] = ControlInfo(100, 100000, 8000);
	ctrls[&controls::AnalogueGain] = ControlInfo(rubensMinGain[info_->sensor] / 1024.0f,
						     rubensMaxGain[info_->sensor] / 1024.0f,
						     static_cast<float>(kDefaultGain) / kGainUnity);
	/*
	 * Digital zoom is done by the CAM_YUV scaler: the crop window is taken
	 * out of the full sensor frame and scaled to the stream size, so the
	 * output keeps the negotiated size.  The window is expressed in the
	 * pixel array, i.e. the same grid as ScalerCropMaximum.
	 */
	ctrls[&controls::ScalerCrop] = ControlInfo(Rectangle(info_->size), Rectangle(info_->pixelArray),
						   Rectangle(info_->pixelArray));

	threeA_.describe(media_.get(), info_->sensor, info_->pixelArray, info_->af, ctrls);
	controlInfo_ = ControlInfoMap(std::move(ctrls), controls::controls);
}

int RubensCameraData::init()
{
	/*
	 * sensorN -> seninf-N wiring on Rubens: 0->2, 1->0, 2->3, 3->1.  All four
	 * sensors reach the same raw-0 video nodes.
	 */
	static const unsigned int seninfPort[] = { 2, 0, 3, 1 };

	sensorName_ = "sensor" + std::to_string(info_->sensor);
	seninfName_ = "seninf-" + std::to_string(seninfPort[info_->sensor & 3]);

	/*
	 * RUBENS_MEDIA_DUMP=1: the media graph as libcamera sees it.  Needed to
	 * tell which subdev and pads an sv-imgo pipe of the raw ctx hangs off,
	 * since the vendor video node for PDAF is not the standalone camsv one.
	 */
	if (getenv("RUBENS_MEDIA_DUMP")) {
		for (MediaEntity *e : media_->entities()) {
			LOG(Rubens, Info) << "MEDIA " << e->name();
			for (MediaPad *pad : e->pads()) {
				for (MediaLink *l : pad->links())
					LOG(Rubens, Info) << "MEDIA   "
						<< l->source()->entity()->name()
						<< ":" << l->source()->index()
						<< " -> "
						<< l->sink()->entity()->name()
						<< ":" << l->sink()->index()
						<< (l->flags() & MEDIA_LNK_FL_ENABLED ?
						    " [enabled]" : "");
			}
		}
	}

	MediaEntity *sensorEntity = media_->getEntityByName(sensorName_);
	MediaEntity *seninfEntity = media_->getEntityByName(seninfName_);
	MediaEntity *rawEntity = media_->getEntityByName("mtk-cam raw-0");
	MediaEntity *videoEntity = media_->getEntityByName("mtk-cam raw-0 yuvo-1");
	MediaEntity *metaEntity = media_->getEntityByName("mtk-cam raw-0 meta-input");

	if (!sensorEntity || !seninfEntity || !rawEntity || !videoEntity || !metaEntity) {
		LOG(Rubens, Error) << "Media graph is missing a required entity";
		return -ENODEV;
	}

	sensor_ = std::make_unique<RubensSubdevice>(sensorEntity);
	seninf_ = std::make_unique<RubensSubdevice>(seninfEntity);
	raw_ = std::make_unique<RubensSubdevice>(rawEntity);
	video_ = std::make_unique<RubensVideoDevice>(videoEntity);
	metaOut_ = std::make_unique<RubensVideoDevice>(metaEntity);

	for (unsigned int i = 0; i < kStatsNodes; i++) {
		std::string name = "mtk-cam raw-0 partial-meta-" + std::to_string(i);
		MediaEntity *entity = media_->getEntityByName(name);

		if (!entity) {
			LOG(Rubens, Error) << "No " << name << " entity";
			return -ENODEV;
		}
		stats_[i] = std::make_unique<RubensVideoDevice>(entity);
	}

	for (auto *subdev : { sensor_.get(), seninf_.get(), raw_.get() }) {
		int ret = subdev->open();

		if (ret) {
			LOG(Rubens, Error) << "Failed to open " << subdev->deviceNode();
			return ret;
		}
	}

	std::vector<V4L2VideoDevice *> devices{ video_.get(), metaOut_.get() };
	for (std::unique_ptr<RubensVideoDevice> &dev : stats_)
		devices.push_back(dev.get());

	for (V4L2VideoDevice *dev : devices) {
		int ret = dev->open();

		if (ret) {
			LOG(Rubens, Error) << "Failed to open " << dev->deviceNode();
			return ret;
		}
	}

	if (info_->pd) {
		int ret = pdaf_.open(*media_);
		if (ret)
			return ret;
	}

	LOG(Rubens, Info) << "Camera '" << info_->name << "' opened: '"
			<< video_->deviceNode() << "' meta '"
			<< metaOut_->deviceNode() << "'";
	opened_ = true;

	return 0;
}

/* The extended MTK bus code selects the module's preview scenario. */
int RubensCameraData::selectSensorMode(const Size &output)
{
	struct v4l2_subdev_format sf = {};
	unsigned int code;

	/*
	 * Always select a mode explicitly, including the default one: the sensor
	 * keeps the last mode across processes (the subdev is only powered down
	 * when it is closed, and the next process inherits whatever it was left
	 * in), so "no code" would mean "whatever the last run selected".
	 */
	code = 0x10000000 | (info_->scenario << 16) |
	       rubensBayer[info_->sensor];

	sf.which = V4L2_SUBDEV_FORMAT_ACTIVE;
	sf.pad = 0;
	sf.format.width = output.width;
	sf.format.height = output.height;
	sf.format.code = code;
	sf.format.field = V4L2_FIELD_NONE;

	if (sensor_->rawIoctl(VIDIOC_SUBDEV_S_FMT, &sf)) {
		LOG(Rubens, Error) << "Failed to select sensor mode 0x" << std::hex
				 << code << std::dec << ": " << strerror(errno);
		return -errno;
	}

	LOG(Rubens, Info) << "Sensor mode requested by code 0x" << std::hex << code
			<< std::dec << " for " << output;

	return 0;
}

int RubensCameraData::setupLinks()
{
	MediaLink *link;

	/*
	 * Only one ISP path may be enabled at a time.  The server did the same
	 * cleanup before streaming: disable every other producer into raw-0:0
	 * (a stale link from the sensor used by the previous session makes
	 * media_pipeline_start fail), the CAMSV/MRAW consumers of our seninf
	 * (they hold the seninf pad busy), and the other sensors' links.
	 */
	for (MediaEntity *entity : media_->entities()) {
		for (MediaPad *pad : entity->pads()) {
			for (MediaLink *l : pad->links()) {
				const std::string &src =
					l->source()->entity()->name();
				const std::string &sink =
					l->sink()->entity()->name();
				bool disable = false;

				/* Other CCD clients can change the kernel graph after
				 * enumeration. Apply each mutable route once, even
				 * when libcamera's cached flags say it is disabled. */
				if (l->source() != pad || (l->flags() & MEDIA_LNK_FL_IMMUTABLE))
					continue;

				if (sink == "mtk-cam raw-0" &&
				    l->sink()->index() == 0 &&
				    !(src == seninfName_ &&
				      l->source()->index() == 1))
					disable = true;
				/*
				 * The PD pad's link to the block that backs the
				 * raw ctx's sv pipe stays enabled: the SENINF
				 * configures that VC together with the raw one at
				 * stream start, and mtk_cam_ctx_stream_on() only
				 * registers the sv pipe from the links that are
				 * enabled at that moment.
				 */
				bool keep_pd = info_->pd && src == seninfName_ &&
					l->source()->index() >= 6 &&
					l->source()->index() <= 12 &&
					sink == RubensPdaf::subdevName;

				if (src == seninfName_ && !keep_pd &&
				    (sink.rfind("mtk-cam camsv-", 0) == 0 ||
				     sink.rfind("mtk-cam mraw-", 0) == 0))
					disable = true;
				if (src.rfind("sensor", 0) == 0 &&
				    sink.rfind("seninf-", 0) == 0)
					disable = true;

				if (disable) {
					LOG(Rubens, Debug)
						<< "Disabling link " << src << ":"
						<< l->source()->index() << " -> "
						<< sink << ":" << l->sink()->index();
					int ret = l->setEnabled(false);
					if (ret)
						return ret;
				}
			}
		}
	}

	link = media_->link(sensorName_, 0, seninfName_, 0);
	if (!link)
		return -ENODEV;
	int ret = link->setEnabled(true);
	if (ret) {
		LOG(Rubens, Error) << "Failed to enable " << sensorName_
				 << ":0 -> " << seninfName_ << ":0";
		return ret;
	}

	/* This link carries MEDIA_LNK_FL_DYNAMIC; setEnabled() preserves it. */
	link = media_->link(seninfName_, 1, "mtk-cam raw-0", 0);
	if (!link)
		return -ENODEV;
	ret = link->setEnabled(true);
	if (ret) {
		LOG(Rubens, Error) << "Failed to enable " << seninfName_
				 << ":1 -> raw-0:0";
		return ret;
	}

	/*
	 * PDAF: route the sensor's PD virtual channel into the CAMSV pipe.
	 *
	 * This link must be enabled *before* the raw node starts streaming:
	 * mtk_cam_ctx_stream_on() walks the graph of the ctx it is starting and
	 * registers every CAMSV subdev it finds there (used_sv_num), which is
	 * what makes the SV pipe part of the raw pipeline's ctx.  Enabling it
	 * later is refused by the driver.
	 */
	if (info_->pd) {
		link = media_->link(seninfName_, 6, RubensPdaf::subdevName, 0);
		if (!link) {
			LOG(Rubens, Error) << "No PDAF link from " << seninfName_
					 << ":6 to " << RubensPdaf::subdevName;
			return -ENODEV;
		}

		ret = link->setEnabled(true);
		if (ret) {
			LOG(Rubens, Error) << "Failed to enable the PDAF link";
			return ret;
		}
	}

	return 0;
}

int RubensCameraData::sensorPowerOn()
{
	if (powered_)
		return 0;

	struct v4l2_control ctrl = {};

	ctrl.id = kCidSensorPower;
	ctrl.value = 1;

	if (sensor_->rawIoctl(VIDIOC_S_CTRL, &ctrl)) {
		LOG(Rubens, Error) << "Failed to power on the sensor: "
				 << strerror(errno);
		return -errno;
	}

	powered_ = true;
	LOG(Rubens, Info) << "Sensor powered on";
	return 0;
}

void RubensCameraData::sensorPowerOff()
{
	if (!powered_)
		return;
	powered_ = false;

	struct v4l2_control ctrl = {};

	ctrl.id = kCidSensorPower;
	ctrl.value = 0;

	if (sensor_->rawIoctl(VIDIOC_S_CTRL, &ctrl))
		LOG(Rubens, Warning) << "Failed to power off the sensor: "
				   << strerror(errno);
}

int RubensCameraData::propagateFormats()
{
	struct v4l2_subdev_format fmt = {};
	unsigned int code, width, height;

	/* Read-only: the sensor picks its own mode; do not fight it. */
	fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
	fmt.pad = 0;
	if (sensor_->rawIoctl(VIDIOC_SUBDEV_G_FMT, &fmt)) {
		LOG(Rubens, Error) << "sensor G_FMT: " << strerror(errno);
		return -errno;
	}

	code = fmt.format.code;
	width = fmt.format.width;
	height = fmt.format.height;
	sensorCode_ = code;
	sensorSize_ = Size(width, height);
	if (sensorSize_ != info_->pixelArray ||
	    (code & 0xffff) != rubensBayer[info_->sensor]) {
		LOG(Rubens, Error) << "No Rubens CQ for " << sensorName_ << " at " << sensorSize_;
		return -EINVAL;
	}

	LOG(Rubens, Info) << "Sensor mode: " << width << "x" << height
			<< " code 0x" << std::hex << code << std::dec;

	for (auto *dev : { seninf_.get(), raw_.get() }) {
		unsigned int pads = dev == seninf_.get() ? 2 : 1;

		for (unsigned int pad = 0; pad < pads; pad++) {
			struct v4l2_subdev_format sf = {};

			sf.which = V4L2_SUBDEV_FORMAT_ACTIVE;
			sf.pad = pad;
			sf.format.width = width;
			sf.format.height = height;
			sf.format.code = code;
			sf.format.field = V4L2_FIELD_NONE;
			sf.format.colorspace = V4L2_COLORSPACE_SRGB;
			if (dev->rawIoctl(VIDIOC_SUBDEV_S_FMT, &sf)) {
				LOG(Rubens, Error) << "S_FMT " << dev->deviceNode()
						 << " pad " << pad << ": "
						 << strerror(errno);
				return -errno;
			}
		}
	}

	return 0;
}

int RubensCameraData::resourceCalc()
{
	struct v4l2_subdev_frame_interval fi = {};
	struct v4l2_mbus_framefmt sink = {};
	struct v4l2_ext_control ec = {};
	struct v4l2_ext_controls ecs = {};
	struct v4l2_query_ext_ctrl q = {};
	struct MtkResource res = {};
	long long pixelRate = 0;
	int hblank = 0, vblank = 0;
	unsigned int payload;
	unsigned char *buf;
	int ret;

	/*
	 * mtk_cam_raw_try_res_ctrl() does do_div(fps, interval.numerator): a
	 * zero numerator panics the device, so never call the control without
	 * complete sensor resources.
	 */
	struct v4l2_control ctrl = {};

	ctrl.id = V4L2_CID_HBLANK;
	if (sensor_->rawIoctl(VIDIOC_G_CTRL, &ctrl))
		goto skip;
	hblank = ctrl.value;

	ctrl.id = V4L2_CID_VBLANK;
	if (sensor_->rawIoctl(VIDIOC_G_CTRL, &ctrl))
		goto skip;
	vblank = ctrl.value;

	{
		struct v4l2_ext_control prec = {};
		struct v4l2_ext_controls precs = {};

		prec.id = V4L2_CID_PIXEL_RATE;
		precs.which = V4L2_CTRL_WHICH_CUR_VAL;
		precs.count = 1;
		precs.controls = &prec;
		if (sensor_->rawIoctl(VIDIOC_G_EXT_CTRLS, &precs))
			goto skip;
		pixelRate = prec.value64;
	}

	fi.pad = 0;
	fi.reserved[0] = V4L2_SUBDEV_FORMAT_ACTIVE;
	if (sensor_->rawIoctl(VIDIOC_SUBDEV_G_FRAME_INTERVAL, &fi))
		goto skip;

	if (!fi.interval.numerator || !fi.interval.denominator || vblank < 0)
		goto skip;
	frameLength_ = sensorSize_.height + (unsigned int)vblank;
	activeFrameLength_ = frameLength_;
	maxVblank_ = 0;
	{
		struct v4l2_queryctrl qc = {};
		qc.id = V4L2_CID_VBLANK;
		if (!sensor_->rawIoctl(VIDIOC_QUERYCTRL, &qc) && qc.maximum > 0)
			maxVblank_ = static_cast<unsigned int>(qc.maximum);
	}

	/* The shutter control counts lines in the selected sensor mode. */
	lineTimeNs_ = (1e9 * static_cast<double>(fi.interval.numerator) /
		       static_cast<double>(fi.interval.denominator)) /
		      static_cast<double>(frameLength_);

	LOG(Rubens, Info) << "Sensor resources: hblank=" << hblank
			<< " vblank=" << vblank << " pixel_rate=" << pixelRate
			<< " interval=" << fi.interval.numerator << "/"
			<< fi.interval.denominator << ", frame length "
			<< frameLength_ << " lines, line time "
			<< lineTimeNs_ << " ns";

	if (!hblank || !vblank || !pixelRate ||
	    !fi.interval.numerator || !fi.interval.denominator) {
		LOG(Rubens, Info) << "Sensor resources incomplete, skipping resource calc";
		return -1;
	}

	sink.width = sensorSize_.width;
	sink.height = sensorSize_.height;
	sink.code = sensorCode_;
	sink.field = V4L2_FIELD_NONE;
	sink.colorspace = V4L2_COLORSPACE_SRGB;

	res.sink_fmt = &sink;
	res.sensor_res.interval = fi.interval;
	res.sensor_res.hblank = hblank;
	res.sensor_res.vblank = vblank;
	res.sensor_res.pixel_rate = pixelRate;
	res.raw_res.feature = 0;
	res.raw_res.strategy = kMtkCamResourceDefault;
	res.raw_res.raw_max = 0xff;
	res.raw_res.raw_min = 0xff;
	res.raw_res.bin = 0xff;
	res.raw_res.path_sel = 0xff;
	res.raw_res.hw_mode = 0;

	q.id = kCidRawResourceCalc;
	if (raw_->rawIoctl(VIDIOC_QUERY_EXT_CTRL, &q))
		payload = sizeof(res);
	else
		payload = q.elems * q.elem_size;
	if (payload < sizeof(res))
		payload = sizeof(res);

	buf = static_cast<unsigned char *>(calloc(1, payload));
	if (!buf)
		return -ENOMEM;
	memcpy(buf, &res, sizeof(res));

	ec.id = kCidRawResourceCalc;
	ec.size = payload;
	ec.ptr = buf;
	ecs.which = V4L2_CTRL_WHICH_CUR_VAL;
	ecs.count = 1;
	ecs.controls = &ec;

	ret = raw_->rawIoctl(VIDIOC_S_EXT_CTRLS, &ecs);
	if (ret) {
		LOG(Rubens, Error) << "RAW_RESOURCE_CALC: " << strerror(errno);
		free(buf);
		return -errno;
	}

	memset(buf, 0, payload);
	memcpy(buf, &res, sizeof(res));
	ec.size = payload;
	ec.ptr = buf;
	if (raw_->rawIoctl(VIDIOC_G_EXT_CTRLS, &ecs)) {
		ret = -errno;
		free(buf);
		return ret;
	} else {
		MtkResource *out = reinterpret_cast<MtkResource *>(buf);

		/* Sony preview needs two pixels per tick. */
		const unsigned int pixelMode = info_->sensor < 2 ? 1 : 0;
		if (out->raw_res.raw_used != 1 || out->raw_res.pixel_mode != pixelMode ||
		    out->raw_res.bin != 0) {
			LOG(Rubens, Error) << "No Rubens CQ for this ISP resource plan";
			free(buf);
			return -EINVAL;
		}
		LOG(Rubens, Info) << "Resource calc -> raw_used="
				<< static_cast<unsigned int>(out->raw_res.raw_used)
				<< " bin=" << static_cast<unsigned int>(out->raw_res.bin)
				<< " pixel_mode=" << static_cast<unsigned int>(out->raw_res.pixel_mode)
				<< " strategy=" << out->raw_res.strategy;
	}

	free(buf);
	return 0;

skip:
	LOG(Rubens, Info) << "Sensor resources unavailable, skipping resource calc";
	return -1;
}

/*
 * Allocate the pipeline's own buffers and the media request pool.  REQBUFS is
 * deliberately left to start(), so that a stop()/start() cycle re-imports the
 * buffers and re-issues the busy-path S_FMT (which is bound to a request fd).
 */
int RubensCameraData::allocateBuffers()
{
	V4L2DeviceFormat format;
	int ret;

	/* meta-input */
	ret = metaOut_->getFormat(&format);
	if (ret)
		return ret;

	metaBufs_.clear();
	for (unsigned int i = 0; i < kSlotCount; i++) {
		RubensMem &mem = metaBufs_.emplace_back();
		ret = rubensHeapAlloc(format.planes[0].size, &mem, true);
		if (ret)
			return ret;
		ret = rubens_init_meta(mem.va, mem.len);
		if (ret)
			return ret;
		mem.buffer->_d()->metadata().planes()[0].bytesused = mem.len;
	}

	/* Map statistics for CPU metering only when enabled. */
	for (unsigned int i = 0; i < kStatsNodes; i++) {
		ret = stats_[i]->getFormat(&format);
		if (ret)
			return ret;

		statsBufs_[i].clear();
		for (unsigned int j = 0; j < kSlotCount; j++) {
			statsBufs_[i].emplace_back();
			ret = rubensHeapAlloc(format.planes[0].size,
					    &statsBufs_[i].back(), false);
			if (ret)
				return ret;
			statsBufs_[i].back().buffer->setCookie(j);
		}

		LOG(Rubens, Info) << "partial-meta-" << i << ": "
				<< format.planes[0].size << " bytes x " << kSlotCount;
	}

	/* Each media request permanently owns one slot. Statistics can trail
	 * capture, so only requestDone may recycle a queued slot. The extra
	 * slots let clients requeue video buffers while statistics finish. */
	if (requests_.empty()) {
		ret = media_->allocateRequests(kSlotCount, &requests_);
		if (ret) {
			LOG(Rubens, Error) << "Failed to allocate media requests: " << strerror(-ret);
			return ret;
		}
		for (unsigned int i = 0; i < requests_.size(); ++i) {
			requests_[i]->requestDone.connect(pipe(), [this, i](V4L2Request *) {
				releaseSlot(i);
			});
			availableSlots_.push(i);
		}
	}

	return 0;
}

/*
 * The busy-path S_FMT.  mtk_cam_vidioc_s_fmt() picks up the request fd packed
 * into v4l2_pix_format_mplane.reserved[0..3] and marks the request's s_data;
 * mtk_cam.c then raises SINK_FMT_UPDATE, which is what makes the ISP tx worker
 * send CAM_CMD_CONFIG to the CCD.  Without it the CCD gets CREATE_SESSION and
 * FRAME events but never CONFIG, and no frame completes.
 */
int RubensCameraData::busySetFormat()
{
	if (availableSlots_.empty())
		return -EBUSY;
	struct v4l2_format fmt = {};
	int fd = requests_[availableSlots_.front()]->fd();

	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	fmt.fmt.pix_mp.width = hwSize_.width;
	fmt.fmt.pix_mp.height = hwSize_.height;
	fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
	fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
	fmt.fmt.pix_mp.num_planes = 1;
	fmt.fmt.pix_mp.plane_fmt[0].bytesperline = hwStride_;
	fmt.fmt.pix_mp.plane_fmt[0].sizeimage = hwFrameSize_;
	fmt.fmt.pix_mp.reserved[0] = fd & 0xff;
	fmt.fmt.pix_mp.reserved[1] = (fd >> 8) & 0xff;
	fmt.fmt.pix_mp.reserved[2] = (fd >> 16) & 0xff;
	fmt.fmt.pix_mp.reserved[3] = (fd >> 24) & 0xff;

	if (video_->rawIoctl(VIDIOC_S_FMT, &fmt)) {
		LOG(Rubens, Error) << "busy S_FMT (request " << fd << "): "
				 << strerror(errno);
		return -errno;
	}

	LOG(Rubens, Info) << "busy S_FMT with request " << fd << " ("
			<< hwSize_ << ")";
	return 0;
}

int RubensCameraData::streamOn()
{
	/*
	 * The output (meta-input) and capture queues have to be streaming before
	 * the request framework can validate their buffers, and the capture
	 * queue first: mtk_cam_ctx_stream_on() early-returns once the context is
	 * streaming, so the capture node is the one that actually starts it.
	 */
	int ret = video_->streamOn();

	if (ret)
		return ret;

	ret = metaOut_->streamOn();
	if (ret) {
		video_->streamOff();
		return ret;
	}

	for (unsigned int i = 0; i < kStatsNodes; i++) {
		ret = stats_[i]->streamOn();
		if (ret) {
			while (i)
				stats_[--i]->streamOff();
			metaOut_->streamOff();
			video_->streamOff();
			return ret;
		}
	}

	streaming_ = true;
	return 0;
}

void RubensCameraData::streamOff()
{
	if (!streaming_)
		return;

	/* streamOff() emits cancelled buffers synchronously. */
	streaming_ = false;
	for (unsigned int i = 0; i < kStatsNodes; i++)
		stats_[i]->streamOff();
	metaOut_->streamOff();
	video_->streamOff();
}

void RubensCameraData::sensorSetExpGain(int exposure, int gain)
{
	struct v4l2_control ctrl = {};

	const int maxGain = rubensMaxGain[info_->sensor];
	gain = std::clamp(gain, rubensMinGain[info_->sensor], maxGain);

	/* Keep default 30 fps frame length for AE/short exposures; stretch
	 * VBLANK only when a manual shutter exceeds the base frame length. */
	if (frameLength_ > 0 && sensorSize_.height > 0) {
		unsigned int minFL = frameLength_;
		unsigned int wantFL = std::max(minFL, static_cast<unsigned int>(std::max(exposure, 6) + 48));
		unsigned int wantVblank = wantFL - sensorSize_.height;
		if (maxVblank_ > 0 && wantVblank > maxVblank_)
			wantVblank = maxVblank_;
		unsigned int targetFL = sensorSize_.height + wantVblank;
		if (targetFL != activeFrameLength_) {
			ctrl.id = V4L2_CID_VBLANK;
			ctrl.value = static_cast<int>(wantVblank);
			if (!sensor_->rawIoctl(VIDIOC_S_CTRL, &ctrl))
				activeFrameLength_ = sensorSize_.height + static_cast<unsigned int>(std::max(ctrl.value, 0));
			else
				LOG(Rubens, Warning) << "Failed to set vblank: " << strerror(errno);
		}
	}

	unsigned int fl = activeFrameLength_ ? activeFrameLength_ : frameLength_;
	exposure = std::clamp(exposure, 6, std::max(6, int(fl) - 48));
	/* The vendor sync control can return success without changing
	 * the image. Use standard controls and track each accepted write. */
	ctrl.id = V4L2_CID_EXPOSURE;
	ctrl.value = exposure;
	if (!sensor_->rawIoctl(VIDIOC_S_CTRL, &ctrl))
		exposure_ = ctrl.value;
	else
		LOG(Rubens, Warning) << "Failed to set exposure: " << strerror(errno);

	ctrl.id = V4L2_CID_ANALOGUE_GAIN;
	ctrl.value = gain;
	if (!sensor_->rawIoctl(VIDIOC_S_CTRL, &ctrl))
		gain_ = ctrl.value;
	else
		LOG(Rubens, Warning) << "Failed to set gain: " << strerror(errno);
}

void RubensCameraData::applySensor(const ControlList &ctl)
{
	auto exposure = ctl.get(controls::ExposureTime);
	auto gain = ctl.get(controls::AnalogueGain);
	if (auto ae = ctl.get(controls::AeEnable))
		sensorAuto_ = *ae;
	else if (exposure || gain)
		sensorAuto_ = false;

	if (!exposure && !gain)
		return;
	metered_.reset();
	int lines = exposure_ ? exposure_ : std::lround(8e6 / lineTimeNs_);
	int value = gain_ ? gain_ : kDefaultGain;
	if (exposure && lineTimeNs_ > 0)
		lines = std::lround(std::clamp(*exposure, 100, 100000) * 1000.0 / lineTimeNs_);
	if (gain && std::isfinite(*gain))
		value = std::lround(std::clamp(*gain, 1.f, 32.f) * kGainUnity);
	sensorSetExpGain(lines, value);
}

uint64_t RubensCameraData::frameTimestamp(Request *request)
{
	auto &md = request->_d()->metadata();
	if (auto stamp = md.get(controls::SensorTimestamp))
		return *stamp;

	/* A slow capture callback can lose SOF events. Timestamp earlier
	 * pending frames before publishing a newer SOF, otherwise a late
	 * completion would place them after it. PD and video share the stamp. */
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	const int64_t now = static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
	auto first = pending_.begin();
	while (first != pending_.end() &&
	       first->request->metadata().contains(controls::SensorTimestamp.id()))
		++first;
	auto current = std::find_if(first, pending_.end(),
				    [request](const Frame &f) { return f.request == request; });
	if (current != pending_.end() && current != first) {
		const int64_t period = std::llround((activeFrameLength_ ? activeFrameLength_ : frameLength_) *
						    lineTimeNs_);
		const int64_t spacing = std::min(period, (now - lastTimestamp_) / (current - first + 1));
		for (auto it = first; it != current; ++it)
			it->request->_d()->metadata().set(controls::SensorTimestamp,
							  now - (current - it) * spacing);
	}
	md.set(controls::SensorTimestamp, now);
	lastTimestamp_ = now;
	return now;
}

/* RAW frame-sync and media requests are both one-based. The immediate
 * sensor ioctls have a fixed delay from SOF, whereas the time left between
 * YUVO completion and the next sensor latch depends on the module and load.
 * Queue depth must never select either the write time or the metadata. */
void RubensCameraData::frameStart(uint32_t sequence)
{
	if (!streaming_ || sequence <= lastStart_ || sequence > queued_)
		return;
	lastStart_ = sequence;
	const uint32_t target = sequence + info_->sensorDelay;
	for (Frame &frame : pending_) {
		if (frame.sequence > target)
			break;
		if (frame.sequence == sequence)
			frameTimestamp(frame.request);
		if (frame.sensorScheduled)
			continue;
		applySensor(frame.request->controls());
		frame.sensorScheduled = true;
	}
	if (sensorAuto_ && metered_)
		sensorSetExpGain(metered_->lines, metered_->gain);
	metered_.reset();
	/* Retain the accepted pair even for a short queue: a request may
	 * arrive after its ideal programming deadline has passed. */
	delayed_[target] = { exposure_, gain_ };
}

void RubensCameraData::releaseSlot(unsigned int index)
{
	requests_[index]->reinit();
	availableSlots_.push(index);
}

void RubensCameraData::stopPd()
{
	pdaf_.stop();
	for (unsigned int i = 0; i < pdOwners_.size(); ++i)
		completePd(i, nullptr, nullptr);
}

void RubensCameraData::handlePdBuffer(FrameBuffer *buffer)
{
	const unsigned int slot = buffer->cookie();
	if (!pdaf_.streaming() || slot >= kSlotCount)
		return;

	auto sample = pdaf_.read(buffer, pdWindows_[slot], threeA_.pdafGain());
	threeA_.phase(sample.lag);
	completePd(slot, sample.phase ? &*sample.phase : nullptr, &buffer->metadata());
}

/* Complete only the sub-aperture buffers belonging to this DMA slot.
 * Never substitute an old pair when the measurement is missing. */
void RubensCameraData::completePd(unsigned int slot, const RubensPhase *phase,
				const FrameMetadata *metadata)
{
	Request *request = pdOwners_[slot];
	if (!request)
		return;
	pdOwners_[slot] = nullptr;

	for (unsigned int i = 0; i < 2; ++i) {
		FrameBuffer *out = request->findBuffer(i ? &pdRStream_ : &pdLStream_);
		if (!out)
			continue;

		auto &md = out->_d()->metadata();
		md.status = metadata ? FrameMetadata::FrameError : FrameMetadata::FrameCancelled;
		md.sequence = metadata ? metadata->sequence : 0;
		md.timestamp = phase ? frameTimestamp(request) : 0;
		md.planes()[0].bytesused = 0;
		const auto &plane = out->planes()[0];
		if (phase && plane.length >= RubensPhase::planeBytes) {
			void *dst = mmap(nullptr, plane.length, PROT_WRITE, MAP_SHARED,
					 plane.fd.get(), plane.offset);
			if (dst != MAP_FAILED) {
				phase->unpack(static_cast<uint16_t *>(dst), i);
				munmap(dst, plane.length);
				md.status = FrameMetadata::FrameSuccess;
				md.planes()[0].bytesused = RubensPhase::planeBytes;
			}
		}
		if (pipe()->completeBuffer(request, out)) {
			pipe()->completeRequest(request);
			return;
		}
	}
}

/* ------------------------------------------------------------------------- */
/* Configuration                                                             */
/* ------------------------------------------------------------------------- */

/* Two NV12 outputs may be requested in either order. If preview and
 * still sizes coincide (macro), use the second stream for photos. */
static std::optional<unsigned int> stillIndex(const CameraConfiguration &config,
					      const RubensCameraInfo &info)
{
	if (config.size() < 2 || config[1].pixelFormat != formats::NV12)
		return std::nullopt;
	return info.pixelArray != info.size && config[0].size == info.pixelArray &&
	       config[1].size != info.pixelArray ? 0 : 1;
}

CameraConfiguration::Status RubensCameraConfiguration::validate()
{
	Status status = Valid;

	if (config_.empty())
		return Invalid;

	/* NV12 leaves YUVO in sensor coordinates. PipeWire reads this field,
	 * not just properties::Rotation, to emit the orientation tag. */
	Orientation mounted = data_->info_->front ? Orientation::Rotate90
						  : Orientation::Rotate270;
	if (orientation != mounted) {
		orientation = mounted;
		status = Adjusted;
	}

	const auto &info = *data_->info_;
	const auto still = data_->photoSource_ ? std::nullopt : stillIndex(*this, info);
	const unsigned int pdBase = still ? 2 : 1;
	const size_t maxStreams = pdBase + (info.pd && !data_->photoSource_ ? 2 : 0);
	if (config_.size() > maxStreams) {
		config_.resize(maxStreams);
		status = Adjusted;
	}

	for (unsigned int i = 0; i < config_.size(); ++i) {
		StreamConfiguration &cfg = config_[i];
		const bool pd = i >= pdBase;
		const bool photo = data_->photoSource_ || still == i;
		const PixelFormat format = pd ? formats::R16 : formats::NV12;
		const bool full = photo || (!still && cfg.size == info.pixelArray);
		const Size size = pd ? kPdStreamSize : full ? info.pixelArray : info.size;
		if (cfg.pixelFormat != format || cfg.size != size) {
			cfg.pixelFormat = format;
			cfg.size = size;
			status = Adjusted;
		}
		cfg.bufferCount = photo ? kStillBufferCount : kBufferCount;
		cfg.stride = size.width * (pd ? 2 : 1);
		cfg.frameSize = pd ? cfg.stride * size.height : cfg.stride * size.height * 3 / 2;
	}

	/* In single-stream mode the client receives the driver's stride. */
	if (!still && !data_->photoSource_ && data_->video_) {
		auto &cfg = config_[0];
		V4L2DeviceFormat format;
		format.fourcc = V4L2PixelFormat(V4L2_PIX_FMT_NV12);
		format.size = cfg.size;
		if (data_->video_->tryFormat(&format))
			return Invalid;
		if (format.size != cfg.size) {
			cfg.size = format.size;
			status = Adjusted;
		}
		cfg.stride = format.planes[0].bpl;
		cfg.frameSize = format.planes[0].size;
	}

	return status;
}

std::unique_ptr<CameraConfiguration>
PipelineHandlerRubens::generateConfiguration(Camera *camera, Span<const StreamRole> roles)
{
	RubensCameraData *data = cameraData(camera);
	std::unique_ptr<RubensCameraConfiguration> config =
		std::make_unique<RubensCameraConfiguration>(data);

	if (roles.empty())
		return config;

	const auto &info = *data->info_;
	const bool stillFirst = roles.size() >= 2 && roles[0] == StreamRole::StillCapture &&
				(roles[1] == StreamRole::Viewfinder || roles[1] == StreamRole::VideoRecording);
	const bool dual = !data->photoSource_ && roles.size() >= 2 &&
			  (stillFirst || roles[1] == StreamRole::StillCapture ||
			   (roles[0] == StreamRole::Viewfinder && roles[1] == StreamRole::VideoRecording));

	/* Only the primary stream advertises both preview and full readout.
	 * validate() supplies the layout and buffer count for each role. */
	auto addStream = [&](PixelFormat format, const Size &size, bool primary) {
		std::vector<SizeRange> sizes;
		if (primary && info.size != info.pixelArray)
			sizes.emplace_back(info.size, info.size, 2, 2);
		const Size &last = primary ? info.pixelArray : size;
		sizes.emplace_back(last, last, 2, 2);
		StreamConfiguration cfg{ StreamFormats({ { format, sizes } }) };
		cfg.pixelFormat = format;
		cfg.size = size;
		config->addConfiguration(cfg);
	};

	if (data->photoSource_ || stillFirst)
		addStream(formats::NV12, info.pixelArray, false);
	if (!data->photoSource_) {
		const bool full = !dual && roles[0] == StreamRole::StillCapture;
		addStream(formats::NV12, full ? info.pixelArray : info.size, true);
		if (dual && !stillFirst)
			addStream(formats::NV12, info.pixelArray, false);
		if (info.pd) {
			const size_t base = config->size();
			for (size_t i = base; i < roles.size() && i < base + 2; ++i)
				addStream(formats::R16, kPdStreamSize, false);
		}
	}

	config->validate();

	return config;
}

int PipelineHandlerRubens::configure(Camera *camera, CameraConfiguration *config)
{
	RubensCameraData *data = cameraData(camera);
	V4L2DeviceFormat format;
	int ret;

	if (data_)
		return -EBUSY;
	if (configured_ && configured_ != data)
		configured_->sensorPowerOff();
	configured_ = nullptr;

	/* Devices are opened on first use so enumeration never powers a sensor. */
	if (!data->opened_) {
		ret = data->init();
		if (ret)
			return ret;
	}

	if (!data->signalsConnected_) {
		data->signalsConnected_ = true;
		data->raw_->frameStart.connect(this, [data](uint32_t sequence) {
			data->frameStart(sequence);
		});
		data->video_->bufferReady.connect(this, [this](FrameBuffer *buffer) {
			captureBufferReady(buffer);
		});
		for (unsigned int node : { 0u, 1u })
			data->stats_[node]->bufferReady.connect(this, [this, node](FrameBuffer *buffer) {
				statsReady(node, buffer);
			});
		if (data->info_->pd)
			data->pdaf_.video().bufferReady.connect(this, [this](FrameBuffer *buffer) {
				RubensCameraData *d = data_;
				if (d)
					d->handlePdBuffer(buffer);
			});
	}

	ret = data->setupLinks();
	if (ret)
		return ret;

	ret = data->sensorPowerOn();
	if (ret)
		return ret;

	const auto still = stillIndex(*config, *data->info_);
	data->dualStream_ = still.has_value();
	StreamConfiguration &primary = config->at(still == 0 ? 1 : 0);
	StreamConfiguration &capture = still ? config->at(*still) : primary;
	const Size hwTarget = capture.size;

	ret = data->selectSensorMode(hwTarget);
	if (!ret)
		ret = data->propagateFormats();
	if (!ret)
		ret = data->resourceCalc();
	if (!ret)
		ret = data->propagateFormats();
	if (ret) {
		data->sensorPowerOff();
		return ret;
	}

	format.fourcc = V4L2PixelFormat(V4L2_PIX_FMT_NV12);
	format.size = hwTarget;

	ret = data->video_->setFormat(&format);
	if (ret)
		goto failed;

	if (format.size != hwTarget) {
		LOG(Rubens, Error) << "Capture format " << format.size
				 << " does not match " << hwTarget;
		ret = -EINVAL;
		goto failed;
	}

	data->hwSize_ = format.size;
	data->hwStride_ = format.planes[0].bpl;
	data->hwFrameSize_ = format.planes[0].size;

	capture.stride = data->hwStride_;
	capture.frameSize = data->hwFrameSize_;
	LOG(Rubens, Info) << "Capture: NV12 " << hwTarget << " stride " << capture.stride
			  << " frame " << capture.frameSize;

	ret = data->allocateBuffers();
	if (ret)
		goto failed;

	primary.setStream(&data->stream_);
	if (still)
		capture.setStream(&data->stillStream_);

	if (data->info_->pd) {
		ret = data->pdaf_.configure(*data->seninf_, *data->raw_);
		if (ret)
			goto failed;

		const unsigned int pdBase = still ? 2 : 1;
		for (unsigned int i = pdBase; i < config->size(); ++i)
			config->at(i).setStream(i == pdBase ? &data->pdLStream_ : &data->pdRStream_);
	}

	configured_ = data;
	return 0;

failed:
	data->sensorPowerOff();
	return ret;
}

int PipelineHandlerRubens::exportFrameBuffers(Camera *camera, Stream *stream,
					    std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	(void)camera;

	unsigned int count = stream->configuration().bufferCount;
	size_t size = stream->configuration().frameSize;

	const unsigned int height = stream->configuration().size.height;
	const unsigned int stride = stream->configuration().stride;
	const unsigned int lumaSize = stride * height;
	const bool split = lumaSize && lumaSize < size;

	for (unsigned int i = 0; i < count; i++) {
		RubensMem mem;
		int ret = rubensHeapAlloc(size, &mem, false);

		if (ret)
			return ret;

		/*
		 * NV12 is a two-plane format in libcamera (luma, then
		 * interleaved chroma, both on the same dma-buf), exactly as
		 * V4L2VideoDevice::createBuffer() builds it.  Applications index
		 * planes()[1] for NV12, so hand out the split layout rather than
		 * one whole-frame plane.
		 */
		if (split) {
			std::vector<FrameBuffer::Plane> planes(2);

			planes[0].fd = mem.fd;
			planes[0].offset = 0;
			planes[0].length = lumaSize;
			planes[1].fd = mem.fd;
			planes[1].offset = lumaSize;
			planes[1].length = size - lumaSize;

			mem.buffer = std::make_unique<FrameBuffer>(planes);
		}

		buffers->push_back(std::move(mem.buffer));
	}

	return 0;
}

int PipelineHandlerRubens::start(Camera *camera, const ControlList *controls)
{
	RubensCameraData *data = cameraData(camera);
	int ret;

	/* One ISP session at a time (kernel and Android limitation). */
	if (data_ || configured_ != data)
		return -EBUSY;
	if (!data->powered_) {
		ret = data->sensorPowerOn();
		if (ret)
			return ret;
	}

	/*
	 * Bring up the in-process CCD composer once per process.  It opens
	 * /dev/mtk_ccd and answers the CREATE / CONFIG / FRAME / DESTROY events
	 * itself, so there is no server and no dlopen.
	 */
	ret = rubens_ccd_init();
	if (ret) {
		LOG(Rubens, Error) << "CCD init failed: " << strerror(-ret);
		data->sensorPowerOff();
		return ret;
	}

	const char *stats = utils::secure_getenv("RUBENS_3A_STATS");
	data->statsMask_ = stats && !std::strcmp(stats, "isp") ? (data->info_->pd ? 3 : 1) : 0;
	if (data->statsMask_)
		LOG(Rubens, Info) << "ISP metering enabled with NV12 fallback";
	data_ = data;
	if (!data->photoSource_)
		data->denoise_.start();
	if (data->dualStream_) {
		data->hwBufs_.reserve(kSlotCount);
		for (unsigned int i = 0; i < kSlotCount; i++) {
			data->hwBufs_.emplace_back();
			ret = rubensHeapAlloc(data->hwFrameSize_, &data->hwBufs_.back(), false);
			if (ret)
				goto err;
		}
	}
	if (data->dualStream_ || data->photoSource_) {
		data->ringPhoto_.start();
		const auto &stream = data->photoSource_ ? data->stream_ : data->stillStream_;
		data->photoWorker_.start(data->hwSize_, data->hwStride_, stream.configuration().stride,
					 [this]() {
						 invokeMethod(&PipelineHandlerRubens::drainStillDone, ConnectionTypeQueued);
					 });
	}
	ret = data->video_->importBuffers(data->dualStream_ ? kSlotCount : kBufferCount);
	if (ret)
		goto err;

	for (unsigned int i = 0; i < kStatsNodes; i++) {
		ret = data->stats_[i]->importBuffers(kSlotCount);
		if (ret)
			goto err_release;
	}

	ret = data->metaOut_->importBuffers(kSlotCount);
	if (ret)
		goto err_release;

	data->buffersReady_ = true;

	/* Some V4L2 cores strip the request fd from the reserved format
	 * bytes. Those drivers also support stream-on without busy S_FMT. */
	ret = data->busySetFormat();
	if (ret)
		LOG(Rubens, Info) << "busy-path S_FMT rejected (" << ret
				<< "), continuing (non-fatal)";

	/*
	 * The PD pool (dma-bufs + REQBUFS on the sv node) has to exist before
	 * the ctx's stream-on, which the raw node triggers.
	 */
	if (data->info_->pd) {
		ret = data->pdaf_.prepare(kSlotCount);
		if (ret)
			goto err_release;
	}

	ret = data->streamOn();
	if (ret)
		goto err_release;

	/*
	 * The sv pipe is armed by the ctx's stream-on above; its own stream-on
	 * only has to bring the vb2 queue up.
	 */
	if (data->info_->pd) {
		ret = data->pdaf_.start();
		if (ret)
			goto err_release;
	}

	/* The sensor's stream-on init wipes an earlier exposure set. */
	data->staleFrames_ = 0;
	data->lastMetadata_.clear();
	data->lastKernelTs_.clear();
	data->pending_.clear();
	rubens_reset_frames();
	data->exposure_ = data->gain_ = 0;
	data->activeFrameLength_ = data->frameLength_;
	data->queued_ = data->lastStart_ = 0;
	data->lastTimestamp_ = 0;
	data->sensorAuto_ = true;
	data->metered_.reset();
	data->delayed_.clear();
	ret = data->raw_->setFrameStartEnabled(true);
	if (ret)
		goto err_release;
	data->queuedFocus_ = {};
	data->threeA_.start();
	data->sensorSetExpGain(std::lround(8e6 / data->lineTimeNs_), kDefaultGain);
	if (controls) {
		data->queuedFocus_.apply(*controls, data->sensorSize_);
		data->threeA_.apply(*controls, data->queuedFocus_.visible(Rectangle(data->sensorSize_)));
		data->applySensor(*controls);
	}
	data->queuedAwb_ = !controls || controls->get(controls::AwbEnable).value_or(true);
	data->queuedGains_ = data->threeA_.colourGains();

	LOG(Rubens, Info) << "Streaming with the in-process CCD composer";
	return 0;

err_release:
	if (data->info_->pd)
		data->stopPd();
	data->streamOff();
	for (unsigned int i = 0; i < kStatsNodes; i++)
		data->stats_[i]->releaseBuffers();
	data->metaOut_->releaseBuffers();
	data->video_->releaseBuffers();
	data->buffersReady_ = false;
err:
	data->photoWorker_.stop();
	data->ringPhoto_.reset();
	data->hwBufs_.clear();
	data->denoise_.reset();
	data->sensorPowerOff();
	data_ = nullptr;
	return ret;
}

void PipelineHandlerRubens::drainStillDone()
{
	RubensCameraData *data = data_;
	if (!data)
		return;
	auto completed = data->photoWorker_.takeResults();
	while (!completed.empty()) {
		auto done = completed.front();
		completed.pop();
		auto &md = done.buffer->_d()->metadata();
		md.status = !data->streaming_ ? FrameMetadata::FrameCancelled
			  : done.bytesY ? FrameMetadata::FrameSuccess : FrameMetadata::FrameError;
		if (md.status == FrameMetadata::FrameSuccess) {
			md.planes()[0].bytesused = done.bytesY;
			md.planes()[1].bytesused = done.bytesY / 2;
		}
		if (completeBuffer(done.request, done.buffer))
			completeRequest(done.request);
	}
}

void PipelineHandlerRubens::stopDevice(Camera *camera)
{
	RubensCameraData *data = cameraData(camera);

	statsTimer_.stop();
	waiting_ = nullptr;
	/* Leave the shared ctx before the raw pipe tears it down. */
	if (data->info_->pd)
		data->stopPd();
	data->raw_->setFrameStartEnabled(false);
	data->streamOff();
	data->photoWorker_.stop();
	/* stop() expects every request to be returned before leaving this thread. */
	drainStillDone();
	data_ = nullptr;
	while (!data->pending_.empty()) {
		Request *request = data->pending_.front().request;
		data->pending_.pop_front();
		cancelRequest(request);
	}
	data->ringPhoto_.reset();
	data->threeA_.stop();
	data->denoise_.reset();
	data->sensorPowerOff();

	data->metaOut_->releaseBuffers();
	for (unsigned int i = 0; i < kStatsNodes; i++)
		data->stats_[i]->releaseBuffers();
	data->video_->releaseBuffers();
	data->hwBufs_.clear();

	data->buffersReady_ = false;
	data->delayed_.clear();
}

int PipelineHandlerRubens::queueRequestDevice(Camera *camera, Request *request)
{
	RubensCameraData *data = cameraData(camera);
	FrameBuffer *primary = request->findBuffer(&data->stream_);
	FrameBuffer *previewBuf = data->photoSource_ ? nullptr : primary;
	FrameBuffer *stillBuf = data->photoSource_ ? primary : request->findBuffer(&data->stillStream_);

	if (!previewBuf && !stillBuf) {
		LOG(Rubens, Error) << "Request has no buffer for the capture stream";
		return -EINVAL;
	}

	if (!data->buffersReady_) {
		LOG(Rubens, Error) << "Request queued while the camera is not streaming";
		return -EINVAL;
	}

	if (data->availableSlots_.empty()) {
		LOG(Rubens, Error) << "No free media request";
		return -EBUSY;
	}

	const unsigned int index = data->availableSlots_.front();
	data->availableSlots_.pop();
	V4L2Request *v4l2Request = data->requests_[index].get();
	FrameBuffer *hwBuf = data->dualStream_ ? data->hwBufs_[index].buffer.get() : primary;

	/* The YUV scaler can decimate but cannot enlarge an undersized crop. */
	const auto &ctl = request->controls();
	const Size &array = data->info_->pixelArray;
	Rectangle crop(array);
	const Size &output = data->hwSize_;
	if (auto requested = ctl.get(controls::ScalerCrop)) {
		Size size = requested->size().expandedTo(output).boundedTo(array);
		crop = size.centeredTo(requested->center()).enclosedIn(Rectangle(array));
	}
	bool awb = ctl.get(controls::AwbEnable).value_or(data->queuedAwb_);
	/* A lock can be shorter than the request queue. Keep the held gains
	 * until the last locked frame has re-anchored the feedback loop. */
	bool locked = !awb || std::any_of(data->pending_.begin(), data->pending_.end(),
					  [](const auto &frame) { return !frame.awb; });
	auto gains = locked ? data->queuedGains_ : data->threeA_.colourGains();
	rubens_frame isp{ static_cast<uint32_t>(crop.x), static_cast<uint32_t>(crop.y),
			  crop.width, crop.height, output.width, output.height,
			  gains[0], gains[1],
			  data->gain_ > 0 ? static_cast<unsigned int>(data->gain_) : 0u,
			  static_cast<unsigned int>(data->info_->sensor) };

	/* Queue in hardware order. On failure, reinitialise the unsubmitted
	 * request and return its slot exactly once. */
	auto enqueue = [v4l2Request](V4L2VideoDevice *device, FrameBuffer *buffer) {
		int ret = device->queueBuffer(buffer, v4l2Request);
		if (ret)
			LOG(Rubens, Error) << "Failed to queue " << device->deviceNode() << ": " << ret;
		return ret;
	};
	int ret = enqueue(data->video_.get(), hwBuf);
	if (!ret)
		ret = enqueue(data->metaOut_.get(), data->metaBufs_[index].buffer.get());
	for (unsigned int i = 0; !ret && i < kStatsNodes; ++i)
		ret = enqueue(data->stats_[i].get(), data->statsBufs_[i][index].buffer.get());
	if (!ret && data->pdaf_.streaming())
		ret = enqueue(&data->pdaf_.video(), data->pdaf_.buffer(index));
	if (!ret) {
		rubens_prepare_frame(index, data->metaBufs_[index].fd.get(), &isp);
		ret = v4l2Request->queue();
		if (ret)
			LOG(Rubens, Error) << "Failed to queue media request: " << ret;
	}
	if (ret) {
		data->releaseSlot(index);
		return ret;
	}

	/* Single-stream requests can finish before the VC1 callback. Never
	 * retain such a request. With R16 outputs it stays alive until they
	 * have completed, independently of the NV12 callback order. */
	if (data->pdaf_.streaming() && (request->findBuffer(&data->pdLStream_) ||
				   request->findBuffer(&data->pdRStream_)))
		data->pdOwners_[index] = request;
	data->queuedAwb_ = awb;
	data->queuedGains_ = gains;
	/* The VC1 callback may arrive on either side of the video callback. */
	data->queuedFocus_.apply(ctl, array);
	const Rectangle window = data->queuedFocus_.visible(crop);
	data->pdWindows_[index] = window;
	data->pending_.push_back({ hwBuf, previewBuf, stillBuf, request, isp, window,
				   ++data->queued_, awb, index, data->statsMask_ });

	return 0;
}

/* The history belongs to the crop and gains actually applied by the ISP,
 * which can differ from the controls queued for the next frame. */
static bool denoiseSceneChanged(const ControlList &previous, const Rectangle &crop,
				const rubens_frame &isp)
{
	auto lastCrop = previous.get(controls::ScalerCrop);
	auto gains = previous.get(controls::ColourGains);
	if (!lastCrop || *lastCrop != crop || !gains)
		return true;

	/* Ignore normal AWB corrections, but discard colour history on a large step. */
	auto changed = [](float before, unsigned int after) {
		float current = after / 512.f;
		return std::max(before, current) > 1.12f * std::min(before, current);
	};
	return changed((*gains)[0], isp.red) || changed((*gains)[1], isp.blue);
}

/* Meter each fresh frame once. Unfiltered preview or full-resolution
 * pixels supply any measurements missing from this request's ISP data. */
static bool processFrame(RubensCameraData *data, const RubensCameraData::Frame &frame,
			 RubensCameraData::Exposure exposure, uint64_t timestamp,
			 bool repeated, ControlList &md)
{
	using MapFlag = MappedFrameBuffer::MapFlag;
	const auto &isp = frame.isp;
	const Rectangle crop(isp.x, isp.y, isp.width, isp.height);
	FrameBuffer *hw = frame.hwBuffer;
	FrameBuffer *preview = frame.previewBuffer;
	const auto &cfg = data->stream_.configuration();
	const bool scale = data->dualStream_ && preview;

	const size_t hwBytes = rubensNv12Length(hw, data->hwStride_, data->hwSize_);
	if (!hwBytes)
		return false;
	MappedFrameBuffer input(hw, MapFlag::Read);
	if (!input.isValid())
		return false;

	unsigned int stride = data->hwStride_;
	Size size = data->hwSize_;
	size_t bytes = hwBytes;
	const uint8_t *pixels = input.planes()[0].data();
	std::optional<MappedFrameBuffer> output;
	const bool reset = denoiseSceneChanged(data->lastMetadata_, crop, isp);
	{
		DmaSyncer read(hw->planes()[0].fd, DmaSyncer::SyncType::Read);
		std::optional<DmaSyncer> writePreview;
		if (!repeated && (data->dualStream_ || data->photoSource_) &&
		    !data->ringPhoto_.pushFrame(pixels, hwBytes, size, stride,
					       exposure.lines, exposure.gain, reset))
			return false;

		if (scale) {
			bytes = rubensNv12Length(preview, cfg.stride, cfg.size);
			if (!bytes || preview->planes().size() != 2)
				return false;
			output.emplace(preview, MapFlag::ReadWrite);
			if (!output->isValid())
				return false;
			writePreview.emplace(preview->planes()[0].fd);
			uint8_t *dst = output->planes()[0].data();
			rubensDownsampleNV12(pixels, size, stride, dst, cfg.size, cfg.stride);
			pixels = dst;
			size = cfg.size;
			stride = cfg.stride;
		}

		if (!repeated) {
			int lines = exposure.lines, gain = exposure.gain;
			if (data->sensorAuto_ && lines && gain &&
			    data->threeA_.meter(pixels, stride, size, data->lineTimeNs_, lines, gain, frame.stats))
				data->metered_ = RubensCameraData::Exposure{ lines, gain };
			data->threeA_.update(pixels, bytes, size, stride, crop, { isp.red, isp.blue }, frame.stats);
		}
	}

	if (scale) {
		auto &m = preview->_d()->metadata();
		m.status = FrameMetadata::FrameSuccess;
		m.sequence = frame.sequence;
		m.planes()[0].bytesused = stride * size.height;
		m.planes()[1].bytesused = stride * (size.height / 2);
	}
	if (repeated) {
		md = data->lastMetadata_;
		md.set(controls::SensorTimestamp, timestamp);
		return true;
	}

	/* Report the lens before stepping it, and the CQ gains before AWB's
	 * new estimate is applied to a future request. */
	data->threeA_.metadata(md);
	md.set(controls::ColourGains, { isp.red / 512.f, isp.blue / 512.f });
	md.set(controls::ScalerCrop, crop);
	if (exposure.lines)
		md.set(controls::ExposureTime, static_cast<int32_t>(
			std::lround(exposure.lines * data->lineTimeNs_ / 1000.)));
	if (exposure.gain)
		md.set(controls::AnalogueGain, static_cast<float>(exposure.gain) / kGainUnity);
	data->lastMetadata_ = md;
	data->threeA_.advanceLens();

	if (preview)
		data->denoise_.process(preview->planes()[0].fd.get(), bytes, size, stride,
				       timestamp, exposure.lines, exposure.gain, kGainUnity,
				       reset, pixels);
	return true;
}

/* AAO and AFO can dequeue on either side of YUVO. Keep only the
 * measurements in the request, never a pointer into a recycled slot. */
void PipelineHandlerRubens::statsReady(unsigned int node, FrameBuffer *buffer)
{
	auto *data = data_;
	const unsigned int bit = 1u << node;
	if (!data || !data->streaming_ || !(data->statsMask_ & bit))
		return;

	auto &pending = data->pending_;
	auto it = std::find_if(pending.begin(), pending.end(), [buffer, bit](const auto &f) {
		return f.slot == buffer->cookie() && (f.missingStats & bit);
	});
	if (it == pending.end())
		return;

	it->missingStats &= ~bit;
	const auto &md = buffer->metadata();
	if (RubensStats::matches(md, it->sequence)) {
		auto &mem = data->statsBufs_[node][it->slot];
		size_t length = md.planes()[0].bytesused;
		if (length && length <= mem.len && !mem.map(PROT_READ)) {
			DmaSyncer read(mem.fd, DmaSyncer::SyncType::Read);
			const auto *p = static_cast<const uint8_t *>(mem.va);
			const Size &sensor = data->info_->pixelArray;
			if (node == 0)
				it->stats.readAao(p, length, sensor, it->isp);
			else
				it->stats.readAfo(p, length, sensor, it->window);
		}
	}
	if (waiting_ == it->hwBuffer && !it->missingStats)
		flushVideo();
}

void PipelineHandlerRubens::flushVideo()
{
	statsTimer_.stop();
	if (auto *buffer = std::exchange(waiting_, nullptr))
		captureBufferReady(buffer, false);
}

void PipelineHandlerRubens::captureBufferReady(FrameBuffer *buffer, bool wait)
{
	if (waiting_)
		flushVideo();
	RubensCameraData *data = data_;
	if (!data)
		return;

	/* requestDone can release its media slot before the video callback.
	 * Match the hardware buffer even during streamOff, when a private
	 * dual-stream buffer has no application request of its own. */
	auto &pending = data->pending_;
	auto iter = std::find_if(pending.begin(), pending.end(),
				 [buffer](const auto &f) { return f.hwBuffer == buffer; });
	if (iter == pending.end()) {
		LOG(Rubens, Error) << "Unknown capture buffer";
		if (Request *req = buffer->request()) {
			buffer->_d()->metadata().status = FrameMetadata::FrameError;
			if (completeBuffer(req, buffer))
				completeRequest(req);
		}
		return;
	}
	const auto frame = *iter;
	Request *request = frame.request;
	auto status = data->streaming_ ? buffer->metadata().status : FrameMetadata::FrameCancelled;
	const uint64_t ts = status == FrameMetadata::FrameSuccess ? data->frameTimestamp(request) : 0;
	/* Bound the extra latency even if an entire stats node stalls. */
	if (wait && status == FrameMetadata::FrameSuccess && frame.missingStats) {
		waiting_ = buffer;
		statsTimer_.start(std::chrono::milliseconds(5));
		return;
	}
	if (data->statsMask_)
		LOG(Rubens, Debug) << "3A #" << frame.sequence << " pending=" << frame.missingStats
				   << " AAO=" << bool(frame.stats.exposureError)
				   << " neutral=" << bool(frame.stats.cast)
				   << " AFO=" << bool(frame.stats.contrast);
	pending.erase(iter);
	if (status != FrameMetadata::FrameCancelled)
		data->threeA_.apply(request->controls(), frame.window);

	if (status == FrameMetadata::FrameSuccess) {
		RubensCameraData::Exposure exposure{};
		auto &history = data->delayed_;
		auto next = history.upper_bound(frame.sequence);
		if (next != history.begin()) {
			auto current = std::prev(next);
			exposure = current->second;
			history.erase(history.begin(), current);
		}

		const uint64_t kernelTs = buffer->metadata().timestamp;
		auto &previous = data->lastKernelTs_[buffer];
		const bool repeated = kernelTs && previous == kernelTs;
		previous = kernelTs;
		if (repeated && !data->staleFrames_++)
			LOG(Rubens, Warning) << "stale frame detected (skipped metering)";

		auto &md = request->_d()->metadata();
		if (!processFrame(data, frame, exposure, ts, repeated, md))
			status = FrameMetadata::FrameError;
		md.set(controls::FrameDuration, static_cast<int64_t>(
			std::llround((data->activeFrameLength_ ? data->activeFrameLength_ : data->frameLength_) *
				     data->lineTimeNs_ / 1000.)));
		if (frame.previewBuffer)
			frame.previewBuffer->_d()->metadata().timestamp = ts;

		FrameBuffer *photo = frame.stillBuffer;
		if (photo && status == FrameMetadata::FrameSuccess) {
			/* Pin this request's burst now, never when the worker becomes
			 * idle. The pipeline limits outstanding requests to kBufferCount. */
			if (repeated) {
				status = FrameMetadata::FrameError;
			} else {
				photo->_d()->metadata().sequence = frame.sequence;
				photo->_d()->metadata().timestamp = ts;
				data->photoWorker_.enqueue(request, photo, data->ringPhoto_.snapshot());
			}
		}
	}

	/* PD buffers may complete on either side of this callback. */
	if (status != FrameMetadata::FrameSuccess) {
		for (FrameBuffer *out : { frame.previewBuffer, frame.stillBuffer }) {
			if (!out)
				continue;
			out->_d()->metadata().status = status;
			if (completeBuffer(request, out)) {
				completeRequest(request);
				return;
			}
		}
	} else if (frame.previewBuffer && completeBuffer(request, frame.previewBuffer)) {
		completeRequest(request);
	}
}

bool PipelineHandlerRubens::match(DeviceEnumerator *enumerator)
{
	std::ifstream compatibles("/proc/device-tree/compatible", std::ios::binary);
	std::string board;
	if (!std::getline(compatibles, board, '\0') || board != "xiaomi,rubens")
		return false;

	DeviceMatch dm("mtk-cam");

	dm.add("mtk-cam raw-0");
	dm.add("mtk-cam raw-0 yuvo-1");
	dm.add("mtk-cam raw-0 meta-input");
	dm.add("mtk-cam raw-0 partial-meta-0");
	dm.add("mtk-cam raw-0 partial-meta-1");

	std::shared_ptr<MediaDevice> media = acquireMediaDevice(enumerator, dm);
	if (!media)
		return false;

	/*
	 * All cameras share one media graph and one ISP.  Their devices are
	 * opened lazily in configure(), so enumeration never touches hardware.
	 * Only one camera can stream at a time (start() enforces it), which is
	 * the kernel's and Android's behaviour anyway.
	 */
	const RubensCameraInfo *mainSensor = nullptr;
	unsigned int count = 0;
	for (const RubensCameraInfo &info : rubensCameras) {
		std::string sensor = "sensor" + std::to_string(info.sensor);
		if (!media->getEntityByName(sensor))
			continue;

		std::unique_ptr<RubensCameraData> data =
			std::make_unique<RubensCameraData>(this, media, &info, false);

		std::set<Stream *> streams{ &data->stream_, &data->stillStream_ };

		if (info.pd) {
			streams.insert(&data->pdLStream_);
			streams.insert(&data->pdRStream_);
		}

		std::shared_ptr<Camera> camera =
			Camera::create(std::move(data), "rubens:" + std::to_string(info.sensor),
				       streams);
		registerCamera(std::move(camera));
		++count;

		if (info.sensor == RUBENS_SENSOR_IMX582)
			mainSensor = &info;
	}

	/* Keep the physical camera indices stable when the photo source is hidden. */
	const char *photoEnv = utils::secure_getenv("LIBCAMERA_RUBENS_PHOTO_SOURCES");
	if (mainSensor && (!photoEnv || std::strcmp(photoEnv, "0") != 0)) {
		auto data = std::make_unique<RubensCameraData>(this, media, mainSensor, true);
		std::set<Stream *> streams{ &data->stream_ };
		registerCamera(Camera::create(std::move(data), "rubens:0/photo", streams));
	}

	return count != 0;
}

REGISTER_PIPELINE_HANDLER(PipelineHandlerRubens, "rubens")

} /* namespace libcamera */
