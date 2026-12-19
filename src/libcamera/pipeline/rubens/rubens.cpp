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
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <queue>
#include <set>
#include <string>
#include <ctime>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <vector>

#include <linux/dma-buf.h>
#include <linux/media.h>
#include <linux/media-bus-format.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>

#include <libcamera/base/log.h>
#include <libcamera/base/shared_fd.h>
#include <libcamera/base/span.h>
#include <libcamera/base/unique_fd.h>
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
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/v4l2_request.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

#include "controls.h"
#include "denoise.h"
#include "isp.h"
#include "phase.h"
#include "xaga_meta_blob.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(Rubens)

/*
 * The kernel's dma-heap UAPI header is not necessarily present in the NDK
 * sysroot; the ioctl is stable, so define what is needed here.
 */
#ifndef DMA_HEAP_IOCTL_ALLOC
struct dma_heap_allocation_data {
	uint64_t len;
	uint32_t fd;
	uint32_t fd_flags;
	uint64_t heap_flags;
};

#define DMA_HEAP_IOC_MAGIC 'H'
#define DMA_HEAP_IOCTL_ALLOC _IOWR(DMA_HEAP_IOC_MAGIC, 0x0, \
				   struct dma_heap_allocation_data)
#endif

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
/* spare media requests / internal-buffer slots, see allocateBuffers() */
constexpr unsigned int kRequestSlack = 4;
constexpr unsigned int kSlotCount = kBufferCount + kRequestSlack;
constexpr unsigned int kStatsNodes = 3;
static_assert(kSlotCount <= RUBENS_MAX_SLOTS);

/* PDAF: 992 samples per line, packed RAW10 on SENINF pad 6. */
constexpr unsigned int kPdSeninfPad = 6;
/*
 * The PD pipe is not a standalone CAMSV ctx: it is an output pad pair of the
 * raw subdev (media pads raw-0:17/18, "sv-imgo-1/2"), i.e. a pipe of the raw
 * ctx itself.  That is what the vendor HAL streams, and it is why the vendor
 * gets PDAF for free: the pipe completes inside the same media request as the
 * raw frame (pipes 0x80001 = raw pipe 0 + sv pipe 19) instead of competing
 * with it as a second ctx.
 */
constexpr unsigned int kPdSvPad = 17;
constexpr unsigned int kPdSvPad2 = 18;
constexpr unsigned int kPdWidth = RubensPhase::width * 2;
constexpr unsigned int kPdBusCode = 0x3007;	/* MEDIA_BUS_FMT_SBGGR10_1X10 */
/*
 * One CAMSV buffer per in-flight capture request: the PD pipe is drained in
 * lock-step with the raw requests, so its ring must be at least as deep or it
 * runs dry and the session deadlocks (the driver allows up to 16).
 */
/* One PD buffer per media-request slot: each request carries its own, exactly
 * like the meta/stats internal buffers. */
constexpr unsigned int kPdBuffers = kSlotCount;

/* Static sensor mounting rotation (degrees clockwise), same for all modules. */
constexpr int kSensorRotation = 270;

/* Main sensor's active pixel array: the coordinate space of AfWindows. */

constexpr char kDmaHeap[] = "/dev/dma_heap/mtk_mm";

/*
 * The MTK video nodes set need_cache_sync_on_finish, so vb2 cache-syncs the
 * whole plane on every frame.  For a cached heap that is real work proportional
 * to the buffer size. RUBENS_HEAP can select an uncached heap.
 */
std::string dmaHeapPath()
{
	const char *env = getenv("RUBENS_HEAP");

	return env && *env ? env : kDmaHeap;
}

constexpr int kDefaultGain = 4096;	/* BASEGAIN, 1024 = 1x on this sensor */
constexpr int kGainUnity = 1024;

/*
 * Access to the raw ioctls the MTK driver needs.  Everything that libcamera's
 * V4L2 classes cannot express (vendor controls, subdevice formats with an
 * unknown mbus code, the busy-path S_FMT) goes through these.
 */
class RubensSubdevice : public V4L2Subdevice
{
public:
	using V4L2Subdevice::V4L2Subdevice;

	int rawIoctl(unsigned long request, void *argp)
	{
		return ioctl(request, argp);
	}
};

class RubensVideoDevice : public V4L2VideoDevice
{
public:
	using V4L2VideoDevice::V4L2VideoDevice;

	int rawIoctl(unsigned long request, void *argp)
	{
		return ioctl(request, argp);
	}
};

/* A dma-buf allocation, its CPU mapping and the libcamera FrameBuffer. */
struct RubensMem {
	RubensMem() = default;
	RubensMem(RubensMem &&other) noexcept
		: fd(std::move(other.fd)), va(other.va), len(other.len),
		  buffer(std::move(other.buffer))
	{
		other.va = nullptr;
	}
	~RubensMem()
	{
		if (va)
			munmap(va, len);
	}

	SharedFD fd;
	void *va = nullptr;
	size_t len = 0;
	std::unique_ptr<FrameBuffer> buffer;
};

int rubensHeapAlloc(size_t len, RubensMem *mem, bool map)
{
	struct dma_heap_allocation_data data = {};
	FrameBuffer::Plane plane;
	int heapFd;
	int ret;

	std::string heap = dmaHeapPath();

	heapFd = open(heap.c_str(), O_RDWR | O_CLOEXEC);
	if (heapFd < 0) {
		ret = -errno;
		LOG(Rubens, Error) << "Failed to open " << heap << ": "
				 << strerror(-ret);
		return ret;
	}

	data.len = len;
	data.fd_flags = O_RDWR | O_CLOEXEC;

	if (ioctl(heapFd, DMA_HEAP_IOCTL_ALLOC, &data) < 0) {
		ret = -errno;
		LOG(Rubens, Error) << "DMA_HEAP_IOCTL_ALLOC(" << len << "): "
				 << strerror(-ret);
		close(heapFd);
		return ret;
	}
	close(heapFd);

	mem->fd = SharedFD(UniqueFD(data.fd));
	mem->len = len;

	if (map) {
		mem->va = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED,
			       mem->fd.get(), 0);
		if (mem->va == MAP_FAILED) {
			ret = -errno;
			LOG(Rubens, Error) << "Failed to map dma-buf: "
					 << strerror(-ret);
			mem->va = nullptr;
			return ret;
		}
	}

	plane.fd = mem->fd;
	plane.offset = 0;
	plane.length = len;
	mem->buffer = std::make_unique<FrameBuffer>(Span<const FrameBuffer::Plane>(&plane, 1));

	LOG(Rubens, Debug) << "dma-buf: " << len << " bytes fd " << mem->fd.get()
			 << (map ? " (mapped)" : "");

	return 0;
}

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
	/* IMX582 VC1 carries eight rows per 16 sensor lines. */
	unsigned int pdHeight = 0;
};

#include "profiles.h"

class RubensCameraData : public Camera::Private
{
public:
	RubensCameraData(PipelineHandler *pipe, const std::shared_ptr<MediaDevice> &media,
		       const RubensCameraInfo *info)
		: Camera::Private(pipe), info_(info), media_(media)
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
	int loadMetaBlob();

	/* PDAF CAMSV pipe: joins the raw ctx as a second pipe, see info_->pd */
	int setupPd();
	int configurePd(StreamConfiguration &main);
	int preparePd();
	int startPd();
	void stopPd();
	void handlePdBuffer(FrameBuffer *buffer);
	void completePd(unsigned int slot, const RubensPhase *phase,
			const FrameMetadata *metadata);
	Size pdStreamSize() const;
	void sensorSetExpGain(int exposure, int gain);

	void applySensor(const ControlList &controls);
	void frameStart(uint32_t sequence);

	V4L2Request *acquireRequest();
	void releaseRequest(V4L2Request *request);
	unsigned int slotOf(V4L2Request *request) const;

	const RubensCameraInfo *info_;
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
	std::unique_ptr<RubensVideoDevice> pdVideo_;
	std::unique_ptr<RubensSubdevice> pdSubdev_;
	std::string pdSubdevName_;	/* CAMSV or MRAW block behind the sv pipe */
	std::unique_ptr<RubensVideoDevice> pdCamVideo_;	/* its main-stream node */
	Stream pdLStream_;
	Stream pdRStream_;
	std::vector<RubensMem> pdBufs_;
	std::array<Request *, kPdBuffers> pdOwners_{};
	std::array<Rectangle, kPdBuffers> pdWindows_{};
	RubensFocusWindow queuedFocus_;
	std::array<uint64_t, kPdBuffers> pdSignatures_{};
	uint64_t pdLast_ = 0;
	unsigned int pdFrames_ = 0, pdEmpty_ = 0, pdRepeated_ = 0, pdValid_ = 0;
	unsigned int pdHeight_ = 0;
	unsigned int pdStride_ = 0;
	unsigned int pdSize_ = 0;
	bool pdActive_ = false;
	bool pdStreaming_ = false;

	Stream stream_;
	RubensControls af_;
	RubensDenoise denoise_;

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
	std::queue<V4L2Request *> availableRequests_;
	struct Frame {
		FrameBuffer *buffer;
		rubens_frame isp;
		Rectangle window;
		uint32_t sequence;
		bool sensorScheduled = false;
	};
	struct Exposure {
		int lines;
		int gain;
	};

	std::deque<Frame> pending_;
	std::map<uint32_t, Exposure> delayed_;
	std::optional<Exposure> metered_;
	uint32_t queued_ = 0;
	uint32_t lastStart_ = 0;
	bool sensorAuto_ = true;
	bool queuedAwb_ = true;
	std::array<unsigned int, 2> queuedGains_{};

	/*
	 * Per-frame internal buffers (meta input + statistics) are picked by
	 * slot index.  A slot must stay bound to one media request for the
	 * whole time that request is in flight: if two in-flight requests
	 * shared a slot, the still-queued statistics buffer of the first would
	 * be re-queued for the second (queueBuffer fails with -ENOENT, then its
	 * late completion lands on the wrong request and trips libcamera's
	 * completeBuffer() assertion).  Slots are therefore handed out and
	 * returned together with the media request, and there are fewer slots
	 * than requests (see kRequestSlack).
	 */
	std::queue<unsigned int> availableSlots_;
	std::map<V4L2Request *, unsigned int> slotOf_;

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
		: PipelineHandler(manager)
	{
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
	void captureBufferReady(FrameBuffer *buffer);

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
	properties_.set(properties::Model, info_->name);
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

	af_.describe(media_.get(), info_->sensor, info_->pixelArray, info_->af, ctrls);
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

	if (info_->pd) {
		MediaEntity *pdVideoEntity =
			media_->getEntityByName("mtk-cam raw-0 sv-imgo-1");
		/*
		 * The raw ctx's sv pipe is backed by a CAMSV block, and that
		 * block's own sink/source pads carry the geometry the TG is
		 * programmed from.
		 */
		pdSubdevName_ = "mtk-cam camsv-0";
		MediaEntity *pdSubdevEntity =
			media_->getEntityByName(pdSubdevName_);

		if (!pdVideoEntity || !pdSubdevEntity) {
			LOG(Rubens, Error) << "Media graph has no PD pipe entities";
			return -ENODEV;
		}

		pdVideo_ = std::make_unique<RubensVideoDevice>(pdVideoEntity);
		pdSubdev_ = std::make_unique<RubensSubdevice>(pdSubdevEntity);

		/*
		 * The CAMSV block behind the sv pipe takes its TG geometry from
		 * its own main-stream node's format (mtk_cam_sv_dev_config()
		 * reads vdev_nodes[MAIN_STREAM_OUT].active_fmt), not from the
		 * node we capture on.  Left unset it defaults to 8192x6144 and
		 * the pipe captures nothing useful.
		 */
		if (MediaEntity *e = media_->getEntityByName("mtk-cam camsv-0 main-stream"))
			pdCamVideo_ = std::make_unique<RubensVideoDevice>(e);
	}

	std::vector<V4L2Subdevice *> subdevs{ sensor_.get(), seninf_.get(),
					     raw_.get() };

	/* The PD sv pipe is backed by this CAMSV block: keep its link enabled. */
	if (pdSubdev_)
		subdevs.push_back(pdSubdev_.get());

	for (V4L2Subdevice *subdev : subdevs) {
		int ret = subdev->open();

		if (ret) {
			LOG(Rubens, Error) << "Failed to open " << subdev->deviceNode();
			return ret;
		}
	}

	std::vector<V4L2VideoDevice *> devices;

	devices.push_back(video_.get());
	devices.push_back(metaOut_.get());
	if (pdVideo_)
		devices.push_back(pdVideo_.get());
	if (pdCamVideo_)
		devices.push_back(pdCamVideo_.get());
	for (std::unique_ptr<RubensVideoDevice> &dev : stats_)
		devices.push_back(dev.get());

	for (V4L2VideoDevice *dev : devices) {
		int ret = dev->open();

		if (ret) {
			LOG(Rubens, Error) << "Failed to open " << dev->deviceNode();
			return ret;
		}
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
					sink == pdSubdevName_;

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
		link = media_->link(seninfName_, 6, pdSubdevName_.c_str(), 0);
		if (!link) {
			LOG(Rubens, Error) << "No PDAF link from " << seninfName_
					 << ":6 to " << pdSubdevName_;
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

int RubensCameraData::loadMetaBlob()
{
	if (metaBufs_.empty())
		return -EINVAL;

	for (RubensMem &mem : metaBufs_) {
		unsigned int n = std::min<unsigned int>(mem.len, kXagaMetaBlobSize);

		memset(static_cast<unsigned char *>(mem.va), 0, mem.len);
		memcpy(static_cast<unsigned char *>(mem.va), kXagaMetaBlob, n);

		if (&mem == &metaBufs_.front())
			LOG(Rubens, Info) << "Settings blob embedded: " << n
					<< " bytes";
	}

	return 0;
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

	/* capture is imported DMABUF: nothing to allocate here, just size */
	ret = video_->getFormat(&format);
	if (ret)
		return ret;

	/* meta-input */
	ret = metaOut_->getFormat(&format);
	if (ret)
		return ret;

	/*
	 * The internal buffers are one-per-media-request, not one-per-capture
	 * buffer: a frame's media request stays in flight (its statistics
	 * buffers are still running) while the application has already
	 * re-queued that buffer, so kRequestSlack more frames than the capture
	 * stream has buffers must be serviceable at once.  Every slot owns a
	 * distinct meta-input and statistics buffer, so no slot is ever
	 * re-queued while one of its buffers is still in flight.
	 */
	metaBufs_.clear();
	for (unsigned int i = 0; i < kSlotCount; i++) {
		metaBufs_.emplace_back();
		ret = rubensHeapAlloc(format.planes[0].size, &metaBufs_.back(), true);
		if (ret)
			return ret;
	}

	/*
	 * The meta-input node is an output: tell the driver how many bytes the
	 * settings blob actually occupies, or it warns about bytesused == 0 on
	 * every queue.
	 */
	for (RubensMem &mem : metaBufs_)
		mem.buffer->_d()->metadata().planes()[0].bytesused = mem.len;

	LOG(Rubens, Info) << "meta-input: " << format.planes[0].size << " bytes x "
			<< kSlotCount;

	/* statistics */
	for (unsigned int i = 0; i < kStatsNodes; i++) {
		ret = stats_[i]->getFormat(&format);
		if (ret)
			return ret;

		statsBufs_[i].clear();
		for (unsigned int j = 0; j < kSlotCount; j++) {
			statsBufs_[i].emplace_back();
			ret = rubensHeapAlloc(format.planes[0].size,
					    &statsBufs_[i].back(), true);
			if (ret)
				return ret;
		}

		LOG(Rubens, Info) << "partial-meta-" << i << ": "
				<< format.planes[0].size << " bytes x " << kSlotCount;
	}

	ret = loadMetaBlob();
	if (ret)
		return ret;

	/*
	 * Media requests: one per in-flight frame, plus slack.
	 *
	 * The application holds one request per allocated buffer, so exactly
	 * kBufferCount requests can be in flight.  A media request only
	 * becomes reusable when the kernel signals that *every* buffer of the
	 * request is done (see the requestDone connection below) - and the
	 * statistics buffers trail the capture buffer, so the release lags the
	 * capture completion that makes the application re-queue the frame.  A
	 * pool of exactly kBufferCount therefore runs dry on the first
	 * re-queue, queueRequestDevice() returns -EBUSY, and libcamera cancels
	 * that request (PipelineHandler::doQueueRequest -> cancelRequest),
	 * which ends the stream.  Keep a few spare entries so a release that
	 * is one or two frames late can never starve the pool.
	 */
	if (requests_.empty()) {
		ret = media_->allocateRequests(kBufferCount + kRequestSlack, &requests_);
		if (ret) {
			LOG(Rubens, Error) << "Failed to allocate media requests: "
					 << strerror(-ret);
			return ret;
		}
		/*
		 * A media request is only free once *all* of its buffers are
		 * done - the capture buffer completes before the statistics
		 * buffers, and re-initialising and reusing the request at that
		 * point makes the kernel complete stale buffers against the new
		 * frame (out-of-order timestamps, then a libcamera assertion).
		 * V4L2Request::requestDone is exactly that notification.
		 */
		PipelineHandler *pipe = Camera::Private::pipe();

		for (std::unique_ptr<V4L2Request> &request : requests_) {
			request->requestDone.connect(pipe, [this](V4L2Request *req) {
				releaseRequest(req);
			});
			availableRequests_.push(request.get());
		}

		/* one internal-buffer slot per concurrent media request */
		for (unsigned int i = 0; i < kSlotCount; i++)
			availableSlots_.push(i);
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
	const StreamConfiguration &cfg = stream_.configuration();
	V4L2Request *request = availableRequests_.front();
	struct v4l2_format fmt = {};
	int fd = request->fd();

	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	fmt.fmt.pix_mp.width = cfg.size.width;
	fmt.fmt.pix_mp.height = cfg.size.height;
	fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
	fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
	fmt.fmt.pix_mp.num_planes = 1;
	fmt.fmt.pix_mp.plane_fmt[0].bytesperline = cfg.stride;
	fmt.fmt.pix_mp.plane_fmt[0].sizeimage = cfg.frameSize;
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
			<< cfg.size.width << "x" << cfg.size.height << ")";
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

static uint64_t frameTimestamp(Request *request)
{
	auto &md = request->_d()->metadata();
	if (auto stamp = md.get(controls::SensorTimestamp))
		return *stamp;
	/* Initial vb2 slots can retain old timestamps. Share one SOF
	 * timestamp across the three streams. Fall back to completion time
	 * if the frame-sync event was lost. */
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	int64_t stamp = static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
	md.set(controls::SensorTimestamp, stamp);
	return stamp;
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
			frameTimestamp(frame.buffer->request());
		if (frame.sensorScheduled)
			continue;
		applySensor(frame.buffer->request()->controls());
		frame.sensorScheduled = true;
	}
	if (sensorAuto_ && metered_)
		sensorSetExpGain(metered_->lines, metered_->gain);
	metered_.reset();
	/* Retain the accepted pair even for a short queue: a request may
	 * arrive after its ideal programming deadline has passed. */
	delayed_[target] = { exposure_, gain_ };
}

V4L2Request *RubensCameraData::acquireRequest()
{
	if (availableRequests_.empty() || availableSlots_.empty())
		return nullptr;

	V4L2Request *request = availableRequests_.front();

	availableRequests_.pop();

	slotOf_[request] = availableSlots_.front();
	availableSlots_.pop();

	return request;
}

void RubensCameraData::releaseRequest(V4L2Request *request)
{
	auto it = slotOf_.find(request);

	if (it != slotOf_.end()) {
		availableSlots_.push(it->second);
		slotOf_.erase(it);
	}

	request->reinit();
	availableRequests_.push(request);
}

unsigned int RubensCameraData::slotOf(V4L2Request *request) const
{
	auto it = slotOf_.find(request);

	return it == slotOf_.end() ? 0 : it->second;
}

/* ------------------------------------------------------------------------- */
/* PDAF (CAMSV) pipe                                                         */
/* ------------------------------------------------------------------------- */

Size RubensCameraData::pdStreamSize() const
{
	return Size(RubensPhase::width, RubensPhase::height);
}

/*
 * The CAMSV pipe taps the sensor's PD virtual channel through SENINF pad 6.
 * Both the SENINF pad and the two CAMSV pads have to carry the PD geometry
 * before the raw node is started: mtk_cam_ctx_stream_on() programs the CAMSV
 * from those formats while it walks the ctx's graph.
 */
int RubensCameraData::setupPd()
{
	struct v4l2_subdev_format fmt = {};
	int ret;

	pdHeight_ = info_->pdHeight ? info_->pdHeight : sensorSize_.height;

	fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
	fmt.pad = kPdSeninfPad;
	fmt.format.width = kPdWidth;
	fmt.format.height = pdHeight_;
	fmt.format.code = kPdBusCode;
	fmt.format.field = V4L2_FIELD_NONE;
	fmt.format.colorspace = V4L2_COLORSPACE_SRGB;

	ret = seninf_->rawIoctl(VIDIOC_SUBDEV_S_FMT, &fmt);
	if (ret) {
		LOG(Rubens, Error) << "SENINF PD S_FMT: " << strerror(errno);
		return -errno;
	}

	/*
	 * The sv pipe takes its geometry from the raw subdev's sv pads.  These
	 * are best effort: the video node's format is what the driver copies
	 * into sv_frame_params, so a rejected subdev format is not fatal.
	 */
	for (unsigned int pad = 0; pad < 2 && pdSubdev_; pad++) {
		struct v4l2_subdev_format sf = fmt;

		sf.pad = pad;
		if (pdSubdev_->rawIoctl(VIDIOC_SUBDEV_S_FMT, &sf))
			LOG(Rubens, Warning) << "camsv S_FMT pad " << pad << ": "
					   << strerror(errno);
	}

	for (unsigned int pad : { kPdSvPad, kPdSvPad2 }) {
		struct v4l2_subdev_format sf = fmt;

		sf.pad = pad;
		if (raw_->rawIoctl(VIDIOC_SUBDEV_S_FMT, &sf))
			LOG(Rubens, Warning) << "raw sv S_FMT pad " << pad << ": "
					   << strerror(errno);
	}

	LOG(Rubens, Info) << "PDAF: " << kPdWidth << "x" << pdHeight_
			<< " on seninf pad " << kPdSeninfPad
			<< " and the raw ctx's sv pipe (sv-imgo-1)";
	return 0;
}

int RubensCameraData::configurePd(StreamConfiguration &main)
{
	V4L2DeviceFormat format;
	int ret;

	(void)main;

	format.fourcc = V4L2PixelFormat(V4L2_PIX_FMT_SBGGR10P);
	format.size = Size(kPdWidth, pdHeight_);

	ret = pdVideo_->setFormat(&format);
	if (ret) {
		LOG(Rubens, Error) << "PD capture S_FMT: " << strerror(-ret);
		return ret;
	}

	if (pdCamVideo_) {
		V4L2DeviceFormat camFmt;

		camFmt.fourcc = V4L2PixelFormat(V4L2_PIX_FMT_SBGGR10P);
		camFmt.size = Size(kPdWidth, pdHeight_);
		ret = pdCamVideo_->setFormat(&camFmt);
		if (ret || camFmt.size != format.size ||
		    camFmt.planes[0].bpl != format.planes[0].bpl) {
			LOG(Rubens, Error) << "CAMSV and sv-imgo-1 geometry mismatch";
			return ret ? ret : -EINVAL;
		}
	}

	pdStride_ = format.planes[0].bpl;
	/* RAW sv-imgo-1 starts at byte zero. Check the entire RAW10 payload. */
	pdSize_ = format.planes[0].size;
	if (format.fourcc != V4L2PixelFormat(V4L2_PIX_FMT_SBGGR10P) ||
	    pdHeight_ != RubensPhase::height || format.size != Size(kPdWidth, pdHeight_) ||
	    pdStride_ < RubensPhase::lineBytes ||
	    pdSize_ < static_cast<size_t>(pdStride_) * pdHeight_)
		return -EINVAL;
	LOG(Rubens, Info) << "PDAF capture: " << format.size << " stride "
			<< pdStride_ << " frame " << pdSize_;

	return 0;
}

/*
 * The PD buffers belong to the media requests, not to a private queue: the
 * driver arms the sv pipe from the request's buffers (mtk_cam_req_update ->
 * mtk_cam_camsv_update_fparam) and finishes it inside the same pipe group as
 * the raw frame.  Allocating and REQBUFS'ing them has to happen before the
 * ctx's stream-on, which is triggered by the raw node.
 */
int RubensCameraData::preparePd()
{

	/* Leave one extra page for DMA burst alignment. */
	size_t size = (pdSize_ + 4095 + 4096) & ~4095UL;
	int ret;

	pdBufs_.clear();
	for (unsigned int i = 0; i < kPdBuffers; i++) {
		RubensMem mem;

		ret = rubensHeapAlloc(size, &mem, true);
		if (ret)
			return ret;
		pdBufs_.push_back(std::move(mem));
	}

	ret = pdVideo_->importBuffers(kPdBuffers);
	if (ret) {
		LOG(Rubens, Error) << "PD importBuffers: " << strerror(-ret);
		return ret;
	}

	LOG(Rubens, Info) << "PDAF pool: " << kPdBuffers << " x " << size
			<< " bytes, one per request";
	return 0;
}

int RubensCameraData::startPd()
{
	int ret = pdVideo_->streamOn();

	if (ret) {
		LOG(Rubens, Error) << "PD streamOn: " << strerror(-ret);
		return ret;
	}

	pdSignatures_.fill(0);
	pdOwners_.fill(nullptr);
	pdFrames_ = pdEmpty_ = pdRepeated_ = pdValid_ = 0;
	pdLast_ = 0;
	pdStreaming_ = true;
	LOG(Rubens, Info) << "PDAF pipe streaming (raw ctx sv pipe, per request)";
	return 0;
}

/*
 * Callbacks of this pipe run on the same thread as the stop (libcamera
 * dispatches stream stop through the camera's thread), and streamOff() hands
 * any buffer that is still queued to the buffer-ready handler synchronously.
 * So the streaming flag has to be cleared first - the handler must not run the
 * AF tick against a pipe that is being torn down - and nothing here may hold a
 * lock the handler takes: doing that deadlocked stopDevice() on pdMutex_ and
 * left the application hung in Camera::stop().
 */
void RubensCameraData::stopPd()
{
	if (!pdVideo_)
		return;

	if (pdStreaming_) {
		pdStreaming_ = false;
		pdVideo_->streamOff();
		LOG(Rubens, Info) << "Rubens PDAF frames=" << pdFrames_
				<< " empty=" << pdEmpty_ << " repeated=" << pdRepeated_
				<< " confident=" << pdValid_;
	}
	for (unsigned int i = 0; i < pdOwners_.size(); ++i)
		completePd(i, nullptr, nullptr);
	pdVideo_->releaseBuffers();
	pdBufs_.clear();
}

void RubensCameraData::handlePdBuffer(FrameBuffer *buffer)
{
	if (!pdStreaming_)
		return;

	unsigned int slot = 0;
	for (; slot < pdBufs_.size(); ++slot)
		if (pdBufs_[slot].buffer.get() == buffer)
			break;
	if (slot == pdBufs_.size()) {
		LOG(Rubens, Error) << "Unrecognised PDAF buffer";
		return;
	}

	const auto &md = buffer->metadata();
	const auto &mem = pdBufs_[slot];
	size_t length = md.status == FrameMetadata::FrameSuccess && !md.planes().empty()
				? std::min<size_t>(md.planes()[0].bytesused, mem.len) : 0;
	RubensPhase phase(static_cast<const uint8_t *>(mem.va), pdStride_, length);
	uint64_t signature = phase.fingerprint();
	bool repeated = signature && (signature == pdLast_ || signature == pdSignatures_[slot]);
	std::optional<double> lag;

	++pdFrames_;
	if (!signature) {
		++pdEmpty_;
	} else if (repeated) {
		++pdRepeated_;
	} else {
		pdLast_ = pdSignatures_[slot] = signature;
		lag = phase.disparity(pdWindows_[slot], af_.pdafGain());
		if (lag)
			++pdValid_;
	}
	af_.phase(lag);
	completePd(slot, signature && !repeated ? &phase : nullptr, &md);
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

	const size_t maxStreams = data_->info_->pd ? 3 : 1;
	if (config_.size() > maxStreams) {
		config_.resize(maxStreams);
		status = Adjusted;
	}

	StreamConfiguration &cfg = config_[0];

	if (cfg.pixelFormat != formats::NV12) {
		LOG(Rubens, Debug) << "Adjusting pixel format " << cfg.pixelFormat
				 << " to NV12";
		cfg.pixelFormat = formats::NV12;
		status = Adjusted;
	}

	/* Only advertise sizes with a matching ISP command queue. */
	Size size = data_->info_->size;
	if (cfg.size != size) {
		LOG(Rubens, Debug) << "Adjusting size " << cfg.size << " to " << size;
		cfg.size = size;
		status = Adjusted;
	}
	size.width &= ~1U;
	size.height &= ~1U;
	if (size != cfg.size) {
		LOG(Rubens, Debug) << "Adjusting size " << cfg.size << " to " << size;
		cfg.size = size;
		status = Adjusted;
	}

	cfg.bufferCount = kBufferCount;

	/*
	 * Enumeration runs before any device is opened (configure() opens them),
	 * so only ask the driver once it exists; configure() sets the real stride
	 * and frame size.
	 */
	if (data_->video_) {
		V4L2DeviceFormat format;
		format.fourcc = V4L2PixelFormat(V4L2_PIX_FMT_NV12);
		format.size = cfg.size;

		int ret = data_->video_->tryFormat(&format);
		if (ret)
			return Invalid;

		if (format.size != cfg.size) {
			LOG(Rubens, Debug) << "Driver adjusted size to " << format.size;
			cfg.size = format.size;
			status = Adjusted;
		}

		cfg.stride = format.planes[0].bpl;
		cfg.frameSize = format.planes[0].size;
	}

	/*
	 * PDAF sub-aperture streams: always the second and third configuration
	 * of a PD camera, R16 at half the PD width (value0/value1 of every PD
	 * pair, i.e. the left and right sub-apertures).
	 */
	if (data_->info_->pd) {
		for (unsigned int i = 1; i < config_.size() && i < 3; i++) {
			StreamConfiguration &pd = config_[i];

			if (pd.pixelFormat != formats::R16) {
				pd.pixelFormat = formats::R16;
				status = Adjusted;
			}

			Size pdSize = data_->pdStreamSize();
			if (pd.size != pdSize) {
				pd.size = pdSize;
				status = Adjusted;
			}

			pd.bufferCount = kBufferCount;
			pd.stride = pd.size.width * 2;
			pd.frameSize = pd.stride * pd.size.height;
		}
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

	/*
	 * Only one stream is exposed (raw-0 yuvo-1, NV12).  Every role maps to
	 * it, and it advertises exactly the camera's fixed configuration so the
	 * application sees the real capability instead of a range the ISP would
	 * then have to refuse.
	 */
	std::map<PixelFormat, std::vector<SizeRange>> formatsMap{
		{ formats::NV12,
		  { SizeRange(data->info_->size, data->info_->size, 2, 2) } },
	};

	StreamFormats formats(formatsMap);
	StreamConfiguration cfg(formats);

	cfg.pixelFormat = formats::NV12;
	cfg.size = data->info_->size;
	cfg.bufferCount = kBufferCount;

	config->addConfiguration(cfg);

	/* Optional R16 outputs carry the even and odd IMX582 samples. */
	if (data->info_->pd && roles.size() > 1) {
		Size pdSize = data->pdStreamSize();
		std::map<PixelFormat, std::vector<SizeRange>> pdFormats{
			{ formats::R16, { SizeRange(pdSize, pdSize, 2, 2) } },
		};
		unsigned int extra = std::min<unsigned int>(roles.size() - 1, 2);

		for (unsigned int i = 0; i < extra; i++) {
			StreamConfiguration pdConfig((StreamFormats(pdFormats)));

			pdConfig.pixelFormat = formats::R16;
			pdConfig.size = pdSize;
			pdConfig.bufferCount = kBufferCount;
			config->addConfiguration(pdConfig);
		}
	}

	config->validate();

	return config;
}

int PipelineHandlerRubens::configure(Camera *camera, CameraConfiguration *config)
{
	RubensCameraData *data = cameraData(camera);
	StreamConfiguration &cfg = config->at(0);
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
		if (data->pdVideo_)
			data->pdVideo_->bufferReady.connect(this, [this](FrameBuffer *buffer) {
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

	ret = data->selectSensorMode(cfg.size);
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
	format.size = cfg.size;

	ret = data->video_->setFormat(&format);
	if (ret)
		goto failed;

	if (format.size != cfg.size) {
		LOG(Rubens, Error) << "Capture format " << format.size
				 << " does not match " << cfg.size;
		ret = -EINVAL;
		goto failed;
	}

	cfg.stride = format.planes[0].bpl;
	cfg.frameSize = format.planes[0].size;

	LOG(Rubens, Info) << "Capture: NV12 " << cfg.size << " stride " << cfg.stride
			<< " frame " << cfg.frameSize;

	ret = data->allocateBuffers();
	if (ret)
		goto failed;

	cfg.setStream(&data->stream_);

	data->pdActive_ = false;
	if (data->info_->pd) {
		ret = data->setupPd();
		if (ret)
			goto failed;

		ret = data->configurePd(cfg);
		if (ret)
			goto failed;

		for (unsigned int i = 1; i < config->size() && i < 3; i++) {
			StreamConfiguration &pd = config->at(i);

			pd.size = data->pdStreamSize();
			pd.stride = pd.size.width * 2;
			pd.frameSize = pd.stride * pd.size.height;
			pd.setStream(i == 1 ? &data->pdLStream_ : &data->pdRStream_);
		}

		/* The autofocus loop also consumes VC1 in NV12-only sessions. */
		data->pdActive_ = true;
		LOG(Rubens, Info) << "PDAF: " << kPdWidth << "x" << data->pdHeight_
				<< " stride " << data->pdStride_
				<< ", L/R " << data->pdStreamSize();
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

	data_ = data;
	data->denoise_.start();
	/* Import capture buffers before statistics and metadata. */
	ret = data->video_->importBuffers(kBufferCount);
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
	if (data->info_->pd && data->pdActive_) {
		ret = data->preparePd();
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
	if (data->info_->pd && data->pdActive_) {
		ret = data->startPd();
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
	data->sensorAuto_ = true;
	data->metered_.reset();
	data->delayed_.clear();
	ret = data->raw_->setFrameStartEnabled(true);
	if (ret)
		goto err_release;
	data->queuedFocus_ = {};
	data->af_.start();
	data->sensorSetExpGain(std::lround(8e6 / data->lineTimeNs_), kDefaultGain);
	if (controls) {
		data->queuedFocus_.apply(*controls, data->sensorSize_);
		data->af_.apply(*controls, data->queuedFocus_.visible(Rectangle(data->sensorSize_)));
		data->applySensor(*controls);
	}
	data->queuedAwb_ = !controls || controls->get(controls::AwbEnable).value_or(true);
	data->queuedGains_ = data->af_.colourGains();

	LOG(Rubens, Info) << "Streaming with the in-process CCD composer";
	return 0;

err_release:
	if (data->pdActive_)
		data->stopPd();
	data->streamOff();
	for (unsigned int i = 0; i < kStatsNodes; i++)
		data->stats_[i]->releaseBuffers();
	data->metaOut_->releaseBuffers();
	data->video_->releaseBuffers();
	data->buffersReady_ = false;
err:
	data->denoise_.reset();
	data->sensorPowerOff();
	data_ = nullptr;
	return ret;
}

void PipelineHandlerRubens::stopDevice(Camera *camera)
{
	RubensCameraData *data = cameraData(camera);

	/* Leave the shared ctx before the raw pipe tears it down. */
	if (data->info_->pd)
		data->stopPd();
	data->raw_->setFrameStartEnabled(false);
	data->streamOff();
	data->af_.stop();
	data->denoise_.reset();
	data->sensorPowerOff();

	data->metaOut_->releaseBuffers();
	for (unsigned int i = 0; i < kStatsNodes; i++)
		data->stats_[i]->releaseBuffers();
	data->video_->releaseBuffers();

	data->buffersReady_ = false;
	data->pending_.clear();
	data->delayed_.clear();
	data_ = nullptr;
}

int PipelineHandlerRubens::queueRequestDevice(Camera *camera, Request *request)
{
	RubensCameraData *data = cameraData(camera);
	FrameBuffer *buffer = request->findBuffer(&data->stream_);
	V4L2Request *v4l2Request;
	unsigned int index;
	int ret;

	if (!buffer) {
		LOG(Rubens, Error) << "Request has no buffer for the capture stream";
		return -EINVAL;
	}

	if (!data->buffersReady_) {
		LOG(Rubens, Error) << "Request queued while the camera is not streaming";
		return -EINVAL;
	}

	v4l2Request = data->acquireRequest();
	if (!v4l2Request) {
		LOG(Rubens, Error) << "No free media request";
		return -EBUSY;
	}

	/* The YUV scaler can decimate but cannot enlarge an undersized crop. */
	const auto &ctl = request->controls();
	const Size &array = data->info_->pixelArray;
	Rectangle crop(array);
	if (auto requested = ctl.get(controls::ScalerCrop)) {
		const Size &output = data->stream_.configuration().size;
		Size size = requested->size().expandedTo(output).boundedTo(array);
		crop = size.centeredTo(requested->center()).enclosedIn(Rectangle(array));
	}
	bool awb = ctl.get(controls::AwbEnable).value_or(data->queuedAwb_);
	auto gains = awb ? data->af_.colourGains() : data->queuedGains_;
	rubens_frame isp{ static_cast<uint32_t>(crop.x), static_cast<uint32_t>(crop.y),
			  crop.width, crop.height, gains[0], gains[1],
			  data->gain_ > 0 ? static_cast<unsigned int>(data->gain_) : 0u,
			  static_cast<unsigned int>(data->info_->sensor) };

	/* The internal buffers of this frame follow the media request lease. */
	index = data->slotOf(v4l2Request);

	ret = data->video_->queueBuffer(buffer, v4l2Request);
	if (ret) {
		LOG(Rubens, Error) << "Failed to queue capture buffer: " << ret;
		data->releaseRequest(v4l2Request);
		return ret;
	}

	ret = data->metaOut_->queueBuffer(data->metaBufs_[index].buffer.get(),
					  v4l2Request);
	if (ret) {
		LOG(Rubens, Error) << "Failed to queue meta-input buffer: " << ret;
		data->releaseRequest(v4l2Request);
		return ret;
	}

	for (unsigned int i = 0; i < kStatsNodes; i++) {
		ret = data->stats_[i]->queueBuffer(data->statsBufs_[i][index].buffer.get(),
						   v4l2Request);
		if (ret) {
			LOG(Rubens, Error) << "Failed to queue statistics buffer "
					 << i << ": " << ret;
			data->releaseRequest(v4l2Request);
			return ret;
		}
	}

	if (data->info_->pd && data->pdActive_ && data->pdStreaming_) {
		ret = data->pdVideo_->queueBuffer(data->pdBufs_[index].buffer.get(),
						  v4l2Request);
		if (ret) {
			LOG(Rubens, Error) << "Failed to queue PD buffer: " << ret;
			data->releaseRequest(v4l2Request);
			return ret;
		}
	}

	rubens_prepare_frame(index, data->metaBufs_[index].fd.get(), &isp);
	ret = v4l2Request->queue();
	if (ret) {
		LOG(Rubens, Error) << "Failed to queue media request: " << ret;
		data->releaseRequest(v4l2Request);
		return ret;
	}

	/* Single-stream requests can finish before the VC1 callback. Never
	 * retain such a request. With R16 outputs it stays alive until they
	 * have completed, independently of the NV12 callback order. */
	if (data->pdStreaming_ && (request->findBuffer(&data->pdLStream_) ||
				   request->findBuffer(&data->pdRStream_)))
		data->pdOwners_[index] = request;
	data->queuedAwb_ = awb;
	data->queuedGains_ = gains;
	/* The VC1 callback may arrive on either side of the video callback. */
	data->queuedFocus_.apply(ctl, array);
	const Rectangle window = data->queuedFocus_.visible(crop);
	data->pdWindows_[index] = window;
	data->pending_.push_back({ buffer, isp, window, ++data->queued_ });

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

void PipelineHandlerRubens::captureBufferReady(FrameBuffer *buffer)
{
	Request *request = buffer->request();
	RubensCameraData *data = data_;

	if (!request)
		return;
	if (!data || !data->streaming_) {
		if (completeBuffer(request, buffer))
			completeRequest(request);
		return;
	}

	/* Match the actual buffer. requestDone can release its media slot
	 * before the video callback, so the slot must not index metadata. */
	auto &pending = data->pending_;
	auto iter = std::find_if(pending.begin(), pending.end(),
				 [buffer](const auto &f) { return f.buffer == buffer; });
	if (iter == pending.end()) {
		LOG(Rubens, Error) << "Unknown capture buffer";
		buffer->_d()->metadata().status = FrameMetadata::FrameError;
		if (completeBuffer(request, buffer))
			completeRequest(request);
		return;
	}
	const auto isp = iter->isp;
	/* Initial register values are unknown until the first programmed
	 * pair reaches the sensor. Leave those metadata fields unset. */
	RubensCameraData::Exposure exposure{};
	auto &history = data->delayed_;
	auto next = history.upper_bound(iter->sequence);
	if (next != history.begin()) {
		auto current = std::prev(next);
		exposure = current->second;
		history.erase(history.begin(), current);
	}
	/* A failed capture still consumes its request. Carry its mode changes
	 * forward without using invalid pixels for metering or motor movement. */
	if (buffer->metadata().status != FrameMetadata::FrameCancelled)
		data->af_.apply(request->controls(), iter->window);
	pending.erase(iter);
	if (buffer->metadata().status != FrameMetadata::FrameSuccess) {
		if (completeBuffer(request, buffer))
			completeRequest(request);
		return;
	}

	const Rectangle crop(isp.x, isp.y, isp.width, isp.height);
	auto &md = request->_d()->metadata();
	void *mapped = MAP_FAILED;
	bool repeated = false;
	/* Use only fresh frames for the sensor and ISP control loops. */
	size_t frameTotal = 0;
	if (buffer->planes().size() >= 2 &&
	    buffer->planes()[0].fd == buffer->planes()[1].fd) {
		size_t total = 0;

		for (const FrameBuffer::Plane &plane : buffer->planes())
			total += plane.length;
		frameTotal = total;

		/* Track repeated kernel buffer timestamps so a stale buffer never
		 * drives AE/AWB/AF metering. Avoid copying every NV12 frame into a
		 * shadow buffer (~87 MB/s at 30 fps). */
		const uint64_t kernelTs = buffer->metadata().timestamp;
		auto tsIt = data->lastKernelTs_.find(buffer);
		bool stale = kernelTs && tsIt != data->lastKernelTs_.end() &&
			     tsIt->second == kernelTs;

		data->lastKernelTs_[buffer] = kernelTs;

		if (stale) {
			repeated = true;
			if (!data->staleFrames_++)
				LOG(Rubens, Warning) << "stale frame detected (skipped metering)";
		} else {
			const int fd = buffer->planes()[0].fd.get();
			bool write = data->denoise_.backend() == RubensDenoise::Backend::Npu;
			mapped = mmap(nullptr, total, PROT_READ | (write ? PROT_WRITE : 0),
				      MAP_SHARED, fd, 0);
			if (mapped == MAP_FAILED && write) {
				data->denoise_.fallback();
				mapped = mmap(nullptr, total, PROT_READ, MAP_SHARED, fd, 0);
			}
			if (mapped != MAP_FAILED) {
				struct dma_buf_sync sync = {};
				sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
				if (::ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync) < 0)
					LOG(Rubens, Debug) << "DMA_BUF_IOCTL_SYNC start failed: " << strerror(errno);

				const auto *nv12 = static_cast<const uint8_t *>(mapped);
				const auto &cfg = data->stream_.configuration();
				int exp = exposure.lines, gain = exposure.gain;
				if (data->sensorAuto_ && exp && gain &&
				    total >= size_t(cfg.stride) * cfg.size.height &&
				    data->af_.meter(nv12, cfg.stride, cfg.size, data->lineTimeNs_, exp, gain))
					data->metered_ = RubensCameraData::Exposure{ exp, gain };
				data->af_.update(nv12, total, cfg.size, cfg.stride, crop);

				sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
				if (::ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync) < 0)
					LOG(Rubens, Debug) << "DMA_BUF_IOCTL_SYNC end failed: " << strerror(errno);
			}
		}
	}

	buffer->_d()->metadata().timestamp = frameTimestamp(request);
	if (repeated) {
		md = data->lastMetadata_;
		md.set(controls::SensorTimestamp, buffer->metadata().timestamp);
	} else {
		/* Report lens DAC before stepping the motor for the next capture.
		 * White balance and crop are the values in this request's CQ. */
		data->af_.metadata(md);
		md.set(controls::ColourGains, { isp.red / 512.f, isp.blue / 512.f });
		md.set(controls::ScalerCrop, crop);
		if (exposure.lines)
			md.set(controls::ExposureTime, static_cast<int32_t>(
				std::lround(exposure.lines * data->lineTimeNs_ / 1000.)));
		if (exposure.gain)
			md.set(controls::AnalogueGain, static_cast<float>(exposure.gain) / kGainUnity);
		if (mapped != MAP_FAILED) {
			bool resetNR = denoiseSceneChanged(data->lastMetadata_, crop, isp);
			data->lastMetadata_ = md;
			data->af_.advanceLens();
			const auto &cfg = data->stream_.configuration();
			data->denoise_.process(buffer->planes()[0].fd.get(),
					       static_cast<uint8_t *>(mapped), frameTotal,
					       cfg.size, cfg.stride, buffer->metadata().timestamp,
					       exposure.lines, exposure.gain, kGainUnity, resetNR);
			munmap(mapped, frameTotal);
		}
	}
	md.set(controls::FrameDuration, static_cast<int64_t>(
		std::llround((data->activeFrameLength_ ? data->activeFrameLength_ : data->frameLength_) *
			     data->lineTimeNs_ / 1000.)));

	/*
	 * The request may also carry the two PDAF sub-aperture buffers, which
	 * complete later (from the CAMSV frame).  Only finish the request once
	 * every buffer it holds is done.
	 */
	if (completeBuffer(request, buffer))
		completeRequest(request);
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
	unsigned int count = 0;
	for (const RubensCameraInfo &info : rubensCameras) {
		std::string sensor = "sensor" + std::to_string(info.sensor);
		if (!media->getEntityByName(sensor))
			continue;

		std::unique_ptr<RubensCameraData> data =
			std::make_unique<RubensCameraData>(this, media, &info);

		std::set<Stream *> streams{ &data->stream_ };

		if (info.pd) {
			streams.insert(&data->pdLStream_);
			streams.insert(&data->pdRStream_);
		}

		std::shared_ptr<Camera> camera =
			Camera::create(std::move(data), "rubens:" + std::to_string(info.sensor),
				       streams);
		registerCamera(std::move(camera));
		++count;
	}

	return count != 0;
}

REGISTER_PIPELINE_HANDLER(PipelineHandlerRubens, "rubens")

} /* namespace libcamera */
