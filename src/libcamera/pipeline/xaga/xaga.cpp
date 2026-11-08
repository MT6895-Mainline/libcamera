/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Pipeline handler for the MediaTek MT6895 (Redmi Note 11T Pro, "xaga")
 * ISP 7.1 raw capture path.
 *
 * This is the libcamera port of the working userspace harness in
 * isp/no-hal-loader/ (see isp/RUNBOOK-stream-modes.md, "mode 3"): the
 * kernel-side camsys driver is never asked to compose the ISP command queue,
 * the vendor CCD composer (libccd.so) is loaded into this process and answers
 * the per-frame CCD events, and the image is taken from the raw-0 YUV output
 * (yuvo-1) with the statistics nodes queued on the same requests.
 *
 * The pipeline is intentionally close to the harness, because every step below
 * is required for frames to complete at all:
 *
 *  1. media links: sensor0 -> seninf-2 (enabled) and seninf-2:1 -> raw-0:0
 *     (enabled|dynamic; the driver creates that link with MEDIA_LNK_FL_DYNAMIC
 *     and setup_link() rejects a flags change that drops it).
 *  2. sensor power: the adaptor sensor only runs its power sequence when
 *     V4L2_CID_MTK_SENSOR_POWER is set; nothing else powers it.  The sensor
 *     subdevice stays open for the lifetime of the camera so its open_refcount
 *     never drops to zero (imgsensor_close() powers the sensor off).
 *  3. the sensor chooses its own mode (4640x3472, mbus code 0 - it does not
 *     report a valid one), and that code/size has to be pushed down to seninf
 *     and raw or link_validate fails.
 *  4. raw resource negotiation (V4L2_CID_MTK_CAM_RAW_RESOURCE_CALC with a
 *     struct mtk_cam_resource): without it tgo_pxl_mode stays 0, seninf
 *     computes a mux overrun and no frame ever completes.  It renegotiates the
 *     raw pad formats, so the formats are propagated again afterwards.
 *  5. capture format on yuvo-1 (NV12), then REQBUFS with DMABUF memory on
 *     capture, meta-input and both partial-meta nodes.
 *  6. a "busy" S_FMT carrying a media request fd in
 *     v4l2_pix_format_mplane.reserved[0..3]: only that path marks
 *     vdev_fmt_update on the request and makes the kernel send CAM_CMD_CONFIG
 *     to the CCD.  The same request fd is used for the first queued frame.
 *  7. STREAMON order: capture, meta-input, partial-meta-0, partial-meta-1.
 *  8. per frame: QBUF capture + meta-input + both statistics buffers under one
 *     media request, then MEDIA_REQUEST_IOC_QUEUE.  The meta-input buffer
 *     carries the vendor settings blob, which is what makes libccd compose the
 *     AA/LTM group (and hence white balance); the kernel applies the
 *     CAM_YUV colour-stage enable bit itself (xaga_yuv_fix).
 *
 * 3A is not implemented: the exposure time and analogue gain controls are
 * applied directly to the sensor, and the AA/AFO statistics are collected but
 * only reported in the request metadata.
 */

#include <algorithm>
#include <array>
#include <fcntl.h>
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

#include <linux/media.h>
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

#include "composer/xaga_composer.h"
#include "composer/xaga_meta_blob.h"
#include "xaga_3a.h"
#include "xaga_af.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(Xaga)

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
constexpr uint32_t kCidShutterGainSync = kMtkSensorBase + 20;	/* 0x00981be4 */
constexpr uint32_t kCidRawResourceCalc = 0x00980900 + 0x10d0 + 18;
constexpr uint32_t kMtkCamResourceDefault = 0xffff;

struct MtkShutterGainSync {
	uint32_t shutter;
	uint32_t gain;
};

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

constexpr Size kDefaultSize{ 1604, 1200 };
constexpr unsigned int kBufferCount = 8;
/* spare media requests / internal-buffer slots, see allocateBuffers() */
constexpr unsigned int kRequestSlack = 4;
constexpr unsigned int kSlotCount = kBufferCount + kRequestSlack;
constexpr unsigned int kStatsNodes = 3;
constexpr unsigned int kSensorModeWidth = 4640;
constexpr unsigned int kSensorModeHeight = 3472;

/* Static sensor mounting rotation (degrees clockwise), same for all modules. */
constexpr int kSensorRotation = 270;

/* Main sensor's active pixel array: the coordinate space of AfWindows. */
constexpr Rectangle kSensorCrop{ 0, 0, 4640, 3472 };

constexpr char kDmaHeap[] = "/dev/dma_heap/mtk_mm";

/*
 * The MTK video nodes set need_cache_sync_on_finish, so vb2 cache-syncs the
 * whole plane on every frame.  For a cached heap that is real work proportional
 * to the buffer size (24 MB/frame at 4640x3472); the uncached heap makes it a
 * no-op.  XAGA_HEAP selects the heap.
 */
std::string dmaHeapPath()
{
	const char *env = getenv("XAGA_HEAP");

	return env && *env ? env : kDmaHeap;
}

constexpr int kDefaultExposure = 8000;
constexpr int kDefaultGain = 1024;	/* BASEGAIN, 1024 = 1x on this sensor */
constexpr int kGainUnity = 1024;

/*
 * Access to the raw ioctls the MTK driver needs.  Everything that libcamera's
 * V4L2 classes cannot express (vendor controls, subdevice formats with an
 * unknown mbus code, the busy-path S_FMT) goes through these.
 */
class XagaSubdevice : public V4L2Subdevice
{
public:
	using V4L2Subdevice::V4L2Subdevice;

	int rawIoctl(unsigned long request, void *argp)
	{
		return ioctl(request, argp);
	}
};

class XagaVideoDevice : public V4L2VideoDevice
{
public:
	using V4L2VideoDevice::V4L2VideoDevice;

	int rawIoctl(unsigned long request, void *argp)
	{
		return ioctl(request, argp);
	}
};

/* A dma-buf allocation, its CPU mapping and the libcamera FrameBuffer. */
struct XagaMem {
	SharedFD fd;
	void *va = nullptr;
	size_t len = 0;
	std::unique_ptr<FrameBuffer> buffer;
};

int xagaHeapAlloc(size_t len, XagaMem *mem, bool map)
{
	struct dma_heap_allocation_data data = {};
	FrameBuffer::Plane plane;
	int heapFd;
	int ret;

	std::string heap = dmaHeapPath();

	heapFd = open(heap.c_str(), O_RDWR | O_CLOEXEC);
	if (heapFd < 0) {
		ret = -errno;
		LOG(Xaga, Error) << "Failed to open " << heap << ": "
				 << strerror(-ret);
		return ret;
	}

	data.len = len;
	data.fd_flags = O_RDWR | O_CLOEXEC;

	if (ioctl(heapFd, DMA_HEAP_IOCTL_ALLOC, &data) < 0) {
		ret = -errno;
		LOG(Xaga, Error) << "DMA_HEAP_IOCTL_ALLOC(" << len << "): "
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
			LOG(Xaga, Error) << "Failed to map dma-buf: "
					 << strerror(-ret);
			mem->va = nullptr;
			return ret;
		}
	}

	plane.fd = mem->fd;
	plane.offset = 0;
	plane.length = len;
	mem->buffer = std::make_unique<FrameBuffer>(Span<const FrameBuffer::Plane>(&plane, 1));

	LOG(Xaga, Debug) << "dma-buf: " << len << " bytes fd " << mem->fd.get()
			 << (map ? " (mapped)" : "");

	return 0;
}

int envInt(const char *name, int fallback)
{
	const char *value = getenv(name);

	return value && *value ? atoi(value) : fallback;
}

} /* namespace */

/*
 * The fixed camera list.  One libcamera Camera per entry; the server had the
 * same list (one socket each).  `scenario` is the imgsensor scenario selected
 * through the extended mbus code: 0 = preview 4:3 30 fps, 2 = video 16:9
 * 30 fps, 7 = 16:9 60 fps.
 */
struct XagaCameraInfo {
	const char *name;
	unsigned int sensor;
	unsigned int scenario;
	Size size;
	Size pixelArray;
	bool front;
	bool af;
};

static const XagaCameraInfo xagaCameras[] = {
	{ "Main 480p 4:3 30",   0, 0, { 640, 480 },    { 4640, 3472 }, false, true },
	{ "Main 960p 4:3 30",   0, 0, { 1280, 960 },   { 4640, 3472 }, false, true },
	{ "Main 1200p 4:3 30",  0, 0, { 1604, 1200 },  { 4640, 3472 }, false, true },
	{ "Main 1736p 4:3 30",  0, 0, { 2320, 1736 },  { 4640, 3472 }, false, true },
	{ "Main 3472p 4:3 30",  0, 0, { 4640, 3472 },  { 4640, 3472 }, false, true },
	{ "Main 720p 16:9 60",  0, 7, { 1280, 720 },   { 4640, 3472 }, false, true },
	{ "Main 720p 16:9 30",  0, 2, { 1280, 720 },   { 4640, 3472 }, false, true },
	{ "Main 1080p 16:9 60", 0, 7, { 1920, 1080 },  { 4640, 3472 }, false, true },
	{ "Main 1440p 16:9 60", 0, 7, { 2560, 1440 },  { 4640, 3472 }, false, true },
	{ "Main 1440p 16:9 30", 0, 2, { 2560, 1440 },  { 4640, 3472 }, false, true },
	{ "Main 2160p 16:9 60", 0, 7, { 3840, 2160 },  { 4640, 3472 }, false, true },
	{ "Main 2160p 16:9 30", 0, 2, { 3840, 2160 },  { 4640, 3472 }, false, true },
	{ "Ultra Wide",         3, 0, { 1604, 1200 },  { 3264, 2448 }, false, false },
	{ "Macro",              2, 0, { 1600, 1200 },  { 1600, 1200 }, false, false },
	{ "Front",              1, 0, { 1604, 1200 },  { 2304, 1728 }, true, false },
};

class XagaCameraData : public Camera::Private
{
public:
	XagaCameraData(PipelineHandler *pipe, const std::shared_ptr<MediaDevice> &media,
		       const XagaCameraInfo *info)
		: Camera::Private(pipe), media_(media), info_(info)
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

	void sensorSetExpGain(int exposure, int gain);

	unsigned int frameLength() const { return frameLength_; }
	double lineTimeNs() const { return lineTimeNs_; }
	void applyAfControls(const ControlList &controls);
	void sensorApplyDefault();
	void applyControls(const ControlList &controls);

	V4L2Request *acquireRequest();
	void releaseRequest(V4L2Request *request);
	unsigned int slotOf(V4L2Request *request) const;

	const XagaCameraInfo *info_;
	bool opened_ = false;
	std::string sensorName_;
	std::string seninfName_;

	std::shared_ptr<MediaDevice> media_;
	std::unique_ptr<XagaSubdevice> sensor_;
	std::unique_ptr<XagaSubdevice> seninf_;
	std::unique_ptr<XagaSubdevice> raw_;
	std::unique_ptr<XagaVideoDevice> video_;
	std::unique_ptr<XagaVideoDevice> metaOut_;
	std::array<std::unique_ptr<XagaVideoDevice>, kStatsNodes> stats_;

	Stream stream_;
	Xaga3A a3a_;
	XagaAf af_;
	bool afTriggerValid_ = false;
	int32_t afTrigger_ = 0;

	unsigned int sensorCode_ = 0;
	Size sensorSize_{ kSensorModeWidth, kSensorModeHeight };
	/*
	 * Frame length in lines (height + vblank).  V4L2_CID_EXPOSURE on this
	 * sensor is in lines: an exposure longer than the frame length makes the
	 * sensor stretch the frame time, which silently halves the frame rate.
	 */
	unsigned int frameLength_ = 0;
	double lineTimeNs_ = 0.0;

	std::vector<XagaMem> metaBufs_;
	std::array<std::vector<XagaMem>, kStatsNodes> statsBufs_;
	unsigned int statsCount_ = 0;

	std::vector<std::unique_ptr<V4L2Request>> requests_;
	std::queue<V4L2Request *> availableRequests_;
	std::map<FrameBuffer *, V4L2Request *> inFlight_;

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
	bool streaming_ = false;
	bool signalsConnected_ = false;
	std::map<FrameBuffer *, uint64_t> lastKernelTs_;
	std::vector<uint8_t> lastFrame_;
	unsigned int staleFrames_ = 0;
	int exposure_ = kDefaultExposure;
	int gain_ = kDefaultGain;
};

class XagaCameraConfiguration : public CameraConfiguration
{
public:
	explicit XagaCameraConfiguration(XagaCameraData *data)
		: data_(data)
	{
	}

	Status validate() override;

private:
	XagaCameraData *data_;
};

class PipelineHandlerXaga : public PipelineHandler
{
public:
	PipelineHandlerXaga(CameraManager *manager)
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
	int queueRequestDevice(Camera *camera, Request *request) override;
	bool match(DeviceEnumerator *enumerator) override;

private:
	void captureBufferReady(FrameBuffer *buffer);
	void statsBufferReady(unsigned int index, FrameBuffer *buffer);

	XagaCameraData *data_ = nullptr;

	XagaCameraData *cameraData(Camera *camera)
	{
		return static_cast<XagaCameraData *>(camera->_d());
	}
};

/* ------------------------------------------------------------------------- */
/* Camera data                                                               */
/* ------------------------------------------------------------------------- */

void XagaCameraData::describe()
{
	properties_.set(properties::Model, info_->name);
	properties_.set(properties::Location,
			info_->front ? properties::CameraLocationFront
				     : properties::CameraLocationBack);
	properties_.set(properties::Rotation, kSensorRotation);
	properties_.set(properties::PixelArraySize, info_->pixelArray);
	properties_.set(properties::PixelArrayActiveAreas,
			{ Rectangle(info_->pixelArray) });
	properties_.set(properties::ScalerCropMaximum,
			Rectangle(info_->pixelArray));

	/*
	 * The pipeline has no 3A yet: exposure time and analogue gain are applied
	 * straight to the sensor.
	 */
	ControlInfoMap::Map ctrls;

	exposure_ = envInt("XAGA_EXPOSURE", kDefaultExposure);
	gain_ = envInt("XAGA_GAIN", kDefaultGain);
	ctrls[&controls::ExposureTime] = ControlInfo(1, 1000000, exposure_);
	ctrls[&controls::AnalogueGain] = ControlInfo(1.0f, 32.0f,
						     static_cast<float>(gain_) / kGainUnity);
	/*
	 * Digital zoom is done by the CAM_YUV scaler: the crop window is taken
	 * out of the full sensor frame and scaled to the stream size, so the
	 * output keeps the negotiated size.  The window is expressed in the
	 * pixel array, i.e. the same grid as ScalerCropMaximum.
	 */
	ctrls[&controls::ScalerCrop] = ControlInfo(Rectangle(1, 1, 1, 1), Rectangle(info_->pixelArray),
						   Rectangle(info_->pixelArray));

	if (info_->af) {
		ctrls[&controls::AfMode] = ControlInfo(controls::AfModeValues);
		ctrls[&controls::AfTrigger] = ControlInfo(controls::AfTriggerValues);
		ctrls[&controls::AfMetering] = ControlInfo(controls::AfMeteringValues);
		ctrls[&controls::AfWindows] =
			ControlInfo(Rectangle{}, Rectangle(65535, 65535, 65535, 65535),
				    Span<const Rectangle, 1>{ { Rectangle{} } });
		ctrls[&controls::LensPosition] = ControlInfo(0.0f, 1023.0f, 512.0f);
	}
	controlInfo_ = ControlInfoMap(std::move(ctrls), controls::controls);
}

int XagaCameraData::init()
{
	/*
	 * sensorN -> seninf-N wiring on xaga: 0->2, 1->0, 2->3, 3->1.  All four
	 * sensors reach the same raw-0 video nodes.
	 */
	static const unsigned int seninfPort[] = { 2, 0, 3, 1 };

	sensorName_ = "sensor" + std::to_string(info_->sensor);
	seninfName_ = "seninf-" + std::to_string(seninfPort[info_->sensor & 3]);

	MediaEntity *sensorEntity = media_->getEntityByName(sensorName_);
	MediaEntity *seninfEntity = media_->getEntityByName(seninfName_);
	MediaEntity *rawEntity = media_->getEntityByName("mtk-cam raw-0");
	MediaEntity *videoEntity = media_->getEntityByName("mtk-cam raw-0 yuvo-1");
	MediaEntity *metaEntity = media_->getEntityByName("mtk-cam raw-0 meta-input");

	if (!sensorEntity || !seninfEntity || !rawEntity || !videoEntity || !metaEntity) {
		LOG(Xaga, Error) << "Media graph is missing a required entity";
		return -ENODEV;
	}

	sensor_ = std::make_unique<XagaSubdevice>(sensorEntity);
	seninf_ = std::make_unique<XagaSubdevice>(seninfEntity);
	raw_ = std::make_unique<XagaSubdevice>(rawEntity);
	video_ = std::make_unique<XagaVideoDevice>(videoEntity);
	metaOut_ = std::make_unique<XagaVideoDevice>(metaEntity);

	for (unsigned int i = 0; i < kStatsNodes; i++) {
		std::string name = "mtk-cam raw-0 partial-meta-" + std::to_string(i);
		MediaEntity *entity = media_->getEntityByName(name);

		if (!entity) {
			LOG(Xaga, Error) << "No " << name << " entity";
			return -ENODEV;
		}
		stats_[i] = std::make_unique<XagaVideoDevice>(entity);
	}

	for (V4L2Subdevice *subdev : { sensor_.get(), seninf_.get(), raw_.get() }) {
		int ret = subdev->open();

		if (ret) {
			LOG(Xaga, Error) << "Failed to open " << subdev->deviceNode();
			return ret;
		}
	}

	std::vector<V4L2VideoDevice *> devices;

	devices.push_back(video_.get());
	devices.push_back(metaOut_.get());
	for (std::unique_ptr<XagaVideoDevice> &dev : stats_)
		devices.push_back(dev.get());

	for (V4L2VideoDevice *dev : devices) {
		int ret = dev->open();

		if (ret) {
			LOG(Xaga, Error) << "Failed to open " << dev->deviceNode();
			return ret;
		}
	}

	LOG(Xaga, Info) << "Camera '" << info_->name << "' opened: '"
			<< video_->deviceNode() << "' meta '"
			<< metaOut_->deviceNode() << "'";
	opened_ = true;

	return 0;
}

/*
 * Sensor mode selection.
 *
 * The adaptor picks a mode either by size or, when the mbus code is one of its
 * extended MTK codes, by the mode encoded in that code (0x100N300a = mode N).
 * Its modes are (verified on the device):
 *   0x1000300a  0x1001300a  0x1004300a   4640x3472 @ 30 fps
 *   0x1002300a                           4640x2612 @ 30 fps
 *   0x1003300a                           1920x1080 @ 240 fps (slow motion)
 *   0x1006300a                           1920x1080 @ 120 fps (custom2)
 *   0x1007300a                           4640x2612 @  60 fps (custom3)
 *   0x1008300a                           9280x6944 @  15 fps (64 MP)
 * The 240 fps mode is the vendor's high-speed (slow motion) configuration and
 * has a reduced MIPI pixel rate; custom2/custom3 are the quality high frame
 * rate modes and also shrink the ISP input, which is what the full-resolution
 * P1 path was struggling with.
 */
int XagaCameraData::selectSensorMode(const Size &output)
{
	struct v4l2_subdev_format sf = {};
	unsigned int code = 0;
	const char *env = getenv("XAGA_SENSOR_MODE");

	/*
	 * Always select a mode explicitly, including the default one: the sensor
	 * keeps the last mode across processes (the subdev is only powered down
	 * when it is closed, and the next process inherits whatever it was left
	 * in), so "no code" would mean "whatever the last run selected".
	 */
	if (env && *env)
		code = strtoul(env, nullptr, 0);
	else
		code = 0x10000000 | (info_->scenario << 16) | 0x300a;

	sf.which = V4L2_SUBDEV_FORMAT_ACTIVE;
	sf.pad = 0;
	sf.format.width = output.width;
	sf.format.height = output.height;
	sf.format.code = code;
	sf.format.field = V4L2_FIELD_NONE;

	if (sensor_->rawIoctl(VIDIOC_SUBDEV_S_FMT, &sf)) {
		LOG(Xaga, Error) << "Failed to select sensor mode 0x" << std::hex
				 << code << std::dec << ": " << strerror(errno);
		return -errno;
	}

	LOG(Xaga, Info) << "Sensor mode requested by code 0x" << std::hex << code
			<< std::dec << " for " << output;

	return 0;
}

int XagaCameraData::setupLinks()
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

				if (!(l->flags() & MEDIA_LNK_FL_ENABLED) ||
				    (l->flags() & MEDIA_LNK_FL_IMMUTABLE))
					continue;

				if (sink == "mtk-cam raw-0" &&
				    l->sink()->index() == 0 &&
				    !(src == seninfName_ &&
				      l->source()->index() == 1))
					disable = true;
				if (src == seninfName_ &&
				    (sink.rfind("mtk-cam camsv-", 0) == 0 ||
				     sink.rfind("mtk-cam mraw-", 0) == 0))
					disable = true;
				if (src.rfind("sensor", 0) == 0 &&
				    sink.rfind("seninf-", 0) == 0)
					disable = true;

				if (disable) {
					LOG(Xaga, Debug)
						<< "Disabling link " << src << ":"
						<< l->source()->index() << " -> "
						<< sink << ":" << l->sink()->index();
					l->setEnabled(false);
				}
			}
		}
	}

	link = media_->link(sensorName_, 0, seninfName_, 0);
	if (!link)
		return -ENODEV;
	int ret = link->setEnabled(true);
	if (ret) {
		LOG(Xaga, Error) << "Failed to enable " << sensorName_
				 << ":0 -> " << seninfName_ << ":0";
		return ret;
	}

	/* This link carries MEDIA_LNK_FL_DYNAMIC; setEnabled() preserves it. */
	link = media_->link(seninfName_, 1, "mtk-cam raw-0", 0);
	if (!link)
		return -ENODEV;
	ret = link->setEnabled(true);
	if (ret) {
		LOG(Xaga, Error) << "Failed to enable " << seninfName_
				 << ":1 -> raw-0:0";
		return ret;
	}

	return 0;
}

int XagaCameraData::sensorPowerOn()
{
	struct v4l2_control ctrl = {};

	ctrl.id = kCidSensorPower;
	ctrl.value = 1;

	if (sensor_->rawIoctl(VIDIOC_S_CTRL, &ctrl)) {
		LOG(Xaga, Error) << "Failed to power on the sensor: "
				 << strerror(errno);
		return -errno;
	}

	LOG(Xaga, Info) << "Sensor powered on";
	return 0;
}

void XagaCameraData::sensorPowerOff()
{
	struct v4l2_control ctrl = {};

	ctrl.id = kCidSensorPower;
	ctrl.value = 0;

	if (sensor_->rawIoctl(VIDIOC_S_CTRL, &ctrl))
		LOG(Xaga, Warning) << "Failed to power off the sensor: "
				   << strerror(errno);
}

int XagaCameraData::propagateFormats()
{
	struct v4l2_subdev_format fmt = {};
	unsigned int code, width, height;

	/* Read-only: the sensor picks its own mode; do not fight it. */
	fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
	fmt.pad = 0;
	if (sensor_->rawIoctl(VIDIOC_SUBDEV_G_FMT, &fmt)) {
		LOG(Xaga, Error) << "sensor G_FMT: " << strerror(errno);
		return -errno;
	}

	code = fmt.format.code;
	width = fmt.format.width;
	height = fmt.format.height;
	sensorCode_ = code;
	sensorSize_ = Size(width, height);

	LOG(Xaga, Info) << "Sensor mode: " << width << "x" << height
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
				LOG(Xaga, Error) << "S_FMT " << dev->deviceNode()
						 << " pad " << pad << ": "
						 << strerror(errno);
				return -errno;
			}
		}
	}

	return 0;
}

int XagaCameraData::resourceCalc()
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

	frameLength_ = sensorSize_.height + (unsigned int)vblank;

	/*
	 * Line time from the mode's own frame interval and frame length:
	 * 4:3 30 fps is 10/300 s over 4760 lines (7.0 us), the 16:9 60 fps
	 * mode is 10/600 s over 3988 lines (4.18 us).  Using this instead of
	 * fps x frameLength is what keeps the AE's 10 ms cap honest per mode.
	 */
	lineTimeNs_ = (1e9 * static_cast<double>(fi.interval.numerator) /
		       static_cast<double>(fi.interval.denominator)) /
		      static_cast<double>(frameLength_);

	LOG(Xaga, Info) << "Sensor resources: hblank=" << hblank
			<< " vblank=" << vblank << " pixel_rate=" << pixelRate
			<< " interval=" << fi.interval.numerator << "/"
			<< fi.interval.denominator << ", frame length "
			<< frameLength_ << " lines, line time "
			<< lineTimeNs_ << " ns";

	if (!hblank || !vblank || !pixelRate ||
	    !fi.interval.numerator || !fi.interval.denominator) {
		LOG(Xaga, Info) << "Sensor resources incomplete, skipping resource calc";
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
		LOG(Xaga, Error) << "RAW_RESOURCE_CALC: " << strerror(errno);
		free(buf);
		return -errno;
	}

	memset(buf, 0, payload);
	memcpy(buf, &res, sizeof(res));
	ec.size = payload;
	ec.ptr = buf;
	if (!raw_->rawIoctl(VIDIOC_G_EXT_CTRLS, &ecs)) {
		MtkResource *out = reinterpret_cast<MtkResource *>(buf);

		LOG(Xaga, Info) << "Resource calc -> raw_used="
				<< static_cast<unsigned int>(out->raw_res.raw_used)
				<< " bin=" << static_cast<unsigned int>(out->raw_res.bin)
				<< " pixel_mode=" << static_cast<unsigned int>(out->raw_res.pixel_mode)
				<< " strategy=" << out->raw_res.strategy;
	}

	free(buf);
	return 0;

skip:
	LOG(Xaga, Info) << "Sensor resources unavailable, skipping resource calc";
	return -1;
}

int XagaCameraData::loadMetaBlob()
{
	if (metaBufs_.empty())
		return -EINVAL;

	for (XagaMem &mem : metaBufs_) {
		unsigned int n = std::min<unsigned int>(mem.len, kXagaMetaBlobSize);

		memset(static_cast<unsigned char *>(mem.va), 0, mem.len);
		memcpy(static_cast<unsigned char *>(mem.va), kXagaMetaBlob, n);

		if (&mem == &metaBufs_.front())
			LOG(Xaga, Info) << "Settings blob embedded: " << n
					<< " bytes";
	}

	return 0;
}

/*
 * Allocate the pipeline's own buffers and the media request pool.  REQBUFS is
 * deliberately left to start(), so that a stop()/start() cycle re-imports the
 * buffers and re-issues the busy-path S_FMT (which is bound to a request fd).
 */
int XagaCameraData::allocateBuffers()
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
		ret = xagaHeapAlloc(format.planes[0].size, &metaBufs_.back(), true);
		if (ret)
			return ret;
	}

	/*
	 * The meta-input node is an output: tell the driver how many bytes the
	 * settings blob actually occupies, or it warns about bytesused == 0 on
	 * every queue.
	 */
	for (XagaMem &mem : metaBufs_)
		mem.buffer->_d()->metadata().planes()[0].bytesused = mem.len;

	LOG(Xaga, Info) << "meta-input: " << format.planes[0].size << " bytes x "
			<< kSlotCount;

	/* statistics */
	for (unsigned int i = 0; i < kStatsNodes; i++) {
		ret = stats_[i]->getFormat(&format);
		if (ret)
			return ret;

		statsBufs_[i].clear();
		for (unsigned int j = 0; j < kSlotCount; j++) {
			statsBufs_[i].emplace_back();
			ret = xagaHeapAlloc(format.planes[0].size,
					    &statsBufs_[i].back(), true);
			if (ret)
				return ret;
		}

		LOG(Xaga, Info) << "partial-meta-" << i << ": "
				<< format.planes[0].size << " bytes x " << kSlotCount;
	}

	/*
	 * XAGA_NO_STATS=1: queue capture + meta-input only.  The statistics
	 * nodes are what the driver may be waiting for before re-arming the next
	 * frame, so this isolates their cost.
	 */
	if (getenv("XAGA_NO_STATS"))
		statsCount_ = 0;
	else
		statsCount_ = kStatsNodes;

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
			LOG(Xaga, Error) << "Failed to allocate media requests: "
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
int XagaCameraData::busySetFormat()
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
		LOG(Xaga, Error) << "busy S_FMT (request " << fd << "): "
				 << strerror(errno);
		return -errno;
	}

	LOG(Xaga, Info) << "busy S_FMT with request " << fd << " ("
			<< cfg.size.width << "x" << cfg.size.height << ")";
	return 0;
}

int XagaCameraData::streamOn()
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
	if (ret)
		return ret;

	for (unsigned int i = 0; i < statsCount_; i++) {
		ret = stats_[i]->streamOn();
		if (ret)
			return ret;
	}

	streaming_ = true;
	return 0;
}

void XagaCameraData::streamOff()
{
	if (!streaming_)
		return;

	/* Newest first, as in the harness. */
	for (unsigned int i = 0; i < statsCount_; i++)
		stats_[i]->streamOff();
	metaOut_->streamOff();
	video_->streamOff();

	streaming_ = false;
}

void XagaCameraData::sensorSetExpGain(int exposure, int gain)
{
	struct v4l2_control ctrl = {};

	/*
	 * An exposure above the frame length extends the sensor's frame time
	 * (56 ms instead of 33 ms at 8000 lines, i.e. 17.9 fps instead of 30),
	 * so clamp it and say so once.  This is what made the harness's
	 * SENSOR_EXP=8000 halve the frame rate.
	 */
	if (exposure >= 0 && frameLength_ && (unsigned int)exposure > frameLength_) {
		static bool warned;

		if (!warned) {
			LOG(Xaga, Warning)
				<< "Exposure " << exposure << " lines exceeds the frame length ("
				<< frameLength_ << " lines): clamping to keep the sensor at its mode rate";
			warned = true;
		}
		exposure = (int)frameLength_;
		exposure_ = exposure;
	}

	ctrl.id = V4L2_CID_EXPOSURE;
	ctrl.value = exposure;
	if (sensor_->rawIoctl(VIDIOC_S_CTRL, &ctrl))
		LOG(Xaga, Warning) << "Failed to set exposure: " << strerror(errno);

	ctrl.id = V4L2_CID_ANALOGUE_GAIN;
	ctrl.value = gain;
	if (sensor_->rawIoctl(VIDIOC_S_CTRL, &ctrl))
		LOG(Xaga, Warning) << "Failed to set gain: " << strerror(errno);

	/* The vendor AE path uses this compound control as well. */
	struct MtkShutterGainSync sg = {
		static_cast<uint32_t>(exposure),
		static_cast<uint32_t>(gain),
	};
	struct v4l2_ext_control ec = {};
	struct v4l2_ext_controls ecs = {};

	ec.id = kCidShutterGainSync;
	ec.size = sizeof(sg);
	ec.ptr = &sg;
	ecs.count = 1;
	ecs.controls = &ec;
	if (sensor_->rawIoctl(VIDIOC_S_EXT_CTRLS, &ecs))
		LOG(Xaga, Debug) << "shutter_gain_sync not supported";
}

void XagaCameraData::sensorApplyDefault()
{
	sensorSetExpGain(exposure_, gain_);
}

void XagaCameraData::applyAfControls(const ControlList &controls)
{
	std::optional<int32_t> mode = controls.get(controls::AfMode);

	if (controls.size())
		LOG(Xaga, Debug) << "AF controls: " << controls.size() << " entries";

	/* Log only when the AF-relevant controls actually change. */
	static int lastMode = -999, lastTrig = -999;
	static unsigned int lastWin = 0;

	if (getenv("XAGA_AF_LOG")) {
		std::optional<int32_t> t = controls.get(controls::AfTrigger);
		int m = mode ? *mode : -1;
		int tg = t ? *t : -1;
		unsigned int sig = controls.contains(controls::AfWindows.id()) ? 1u : 0u;

		if (m != lastMode || tg != lastTrig || sig != lastWin) {
			lastMode = m;
			lastTrig = tg;
			lastWin = sig;
		} else {
			goto af_ctrl_logged;
		}

		LOG(Xaga, Info) << "af ctrl: mode "
				<< (mode ? std::to_string(*mode) : std::string("none"))
				<< " trigger "
				<< (t ? std::to_string(*t) : std::string("none"))
				<< " windows "
				<< (controls.contains(controls::AfWindows.id()) ? "yes" : "no")
				<< " metering "
				<< (controls.contains(controls::AfMetering.id()) ? "yes" : "no")
				<< " controls " << controls.size();
	}
af_ctrl_logged:

	if (mode)
		af_.setMode(*mode);

	std::optional<int32_t> metering = controls.get(controls::AfMetering);
	bool haveWindows = controls.contains(controls::AfWindows.id());
	Rectangle window;
	bool valid = false;

	if (haveWindows) {
		const ControlValue &val = controls.get(controls::AfWindows.id());

		if (val.isArray() && val.numElements() >= 1)
			window = val.get<Span<const Rectangle>>()[0];
		else if (!val.isArray() && val.type() == ControlTypeRectangle)
			window = val.get<Rectangle>();

		window = window.boundedTo(kSensorCrop);
		valid = window.width && window.height;
	}

	if (metering || haveWindows) {
		if (metering && *metering == controls::AfMeteringAuto) {
			window = kSensorCrop;
			valid = true;
		}

		af_.setWindow(valid, window.x, window.y, window.width,
			      window.height);
		/*
		 * The software sharpness meter works on the delivered frame, so
		 * it takes the window in image pixels while the AF engine (and
		 * the ISP) use sensor pixels.
		 */
		{
			double sx = static_cast<double>(a3a_.width()) /
				    kSensorCrop.width;
			double sy = static_cast<double>(a3a_.height()) /
				    kSensorCrop.height;

			a3a_.setAfWindow(valid ? static_cast<int>(window.x * sx) : 0,
					       valid ? static_cast<int>(window.y * sy) : 0,
					       valid ? static_cast<unsigned int>(window.width * sx) : 0,
					       valid ? static_cast<unsigned int>(window.height * sy) : 0);
		}
	}

	/*
	 * AfTrigger is an edge: a request without the control re-arms it, so
	 * every Start (each click) actually triggers a scan.
	 */
	std::optional<int32_t> trigger = controls.get(controls::AfTrigger);

	if (!trigger) {
		afTriggerValid_ = false;
	} else if (!afTriggerValid_ || afTrigger_ != *trigger) {
		if (*trigger == controls::AfTriggerStart)
			af_.trigger();
		else if (*trigger == controls::AfTriggerCancel)
			af_.cancel();

		afTrigger_ = *trigger;
		afTriggerValid_ = true;
	}

	std::optional<float> lens = controls.get(controls::LensPosition);

	if (lens)
		af_.setManualLens(static_cast<int>(*lens + 0.5f));
}

void XagaCameraData::applyControls(const ControlList &controls)
{
	bool changed = false;

	std::optional<int32_t> exposure = controls.get(controls::ExposureTime);
	if (exposure) {
		exposure_ = *exposure;
		changed = true;
	}

	std::optional<float> gain = controls.get(controls::AnalogueGain);
	if (gain) {
		gain_ = static_cast<int>(*gain * kGainUnity + 0.5f);
		changed = true;
	}

	if (changed)
		sensorSetExpGain(exposure_, gain_);
}

V4L2Request *XagaCameraData::acquireRequest()
{
	if (availableRequests_.empty() || availableSlots_.empty())
		return nullptr;

	V4L2Request *request = availableRequests_.front();

	availableRequests_.pop();

	slotOf_[request] = availableSlots_.front();
	availableSlots_.pop();

	LOG(Xaga, Debug) << "media request acquire " << request << " slot "
			 << slotOf_[request] << " pool " << availableRequests_.size()
			 << "/" << availableSlots_.size();

	return request;
}

void XagaCameraData::releaseRequest(V4L2Request *request)
{
	auto it = slotOf_.find(request);

	if (it != slotOf_.end()) {
		availableSlots_.push(it->second);
		slotOf_.erase(it);
	}

	request->reinit();
	availableRequests_.push(request);

	LOG(Xaga, Debug) << "media request release " << request << " pool "
			 << availableRequests_.size() << "/" << availableSlots_.size();
}

unsigned int XagaCameraData::slotOf(V4L2Request *request) const
{
	auto it = slotOf_.find(request);

	return it == slotOf_.end() ? 0 : it->second;
}

/* ------------------------------------------------------------------------- */
/* Configuration                                                             */
/* ------------------------------------------------------------------------- */

CameraConfiguration::Status XagaCameraConfiguration::validate()
{
	Status status = Valid;

	if (config_.empty())
		return Invalid;

	if (config_.size() > 1) {
		config_.resize(1);
		status = Adjusted;
	}

	StreamConfiguration &cfg = config_[0];

	if (cfg.pixelFormat != formats::NV12) {
		LOG(Xaga, Debug) << "Adjusting pixel format " << cfg.pixelFormat
				 << " to NV12";
		cfg.pixelFormat = formats::NV12;
		status = Adjusted;
	}

	/*
	 * Each camera is one fixed configuration (the server had the same
	 * contract): a request for a different size is adjusted to it instead of
	 * driving the ISP scaler into a CQ profile we do not have.
	 */
	Size size = data_->info_->size;
	if (cfg.size != size) {
		LOG(Xaga, Debug) << "Adjusting size " << cfg.size << " to " << size;
		cfg.size = size;
		status = Adjusted;
	}
	size.width &= ~1U;
	size.height &= ~1U;
	if (size != cfg.size) {
		LOG(Xaga, Debug) << "Adjusting size " << cfg.size << " to " << size;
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
			LOG(Xaga, Debug) << "Driver adjusted size to " << format.size;
			cfg.size = format.size;
			status = Adjusted;
		}

		cfg.stride = format.planes[0].bpl;
		cfg.frameSize = format.planes[0].size;
	}

	return status;
}

std::unique_ptr<CameraConfiguration>
PipelineHandlerXaga::generateConfiguration(Camera *camera, Span<const StreamRole> roles)
{
	XagaCameraData *data = cameraData(camera);
	std::unique_ptr<XagaCameraConfiguration> config =
		std::make_unique<XagaCameraConfiguration>(data);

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
	config->validate();

	return config;
}

int PipelineHandlerXaga::configure(Camera *camera, CameraConfiguration *config)
{
	XagaCameraData *data = cameraData(camera);
	StreamConfiguration &cfg = config->at(0);
	V4L2DeviceFormat format;
	int ret;

	/* Devices are opened on first use so enumeration never powers a sensor. */
	if (!data->opened_) {
		ret = data->init();
		if (ret)
			return ret;
	}

	if (!data->signalsConnected_) {
		data->signalsConnected_ = true;
		data->video_->bufferReady.connect(this, [this](FrameBuffer *buffer) {
			captureBufferReady(buffer);
		});
		for (unsigned int i = 0; i < kStatsNodes; i++) {
			data->stats_[i]->bufferReady.connect(this, [this, i](FrameBuffer *buffer) {
				statsBufferReady(i, buffer);
			});
		}
	}

	ret = data->setupLinks();
	if (ret)
		return ret;

	ret = data->sensorPowerOn();
	if (ret)
		return ret;

	ret = data->selectSensorMode(cfg.size);
	if (ret)
		return ret;

	ret = data->propagateFormats();
	if (ret)
		return ret;

	/* Failure is non-fatal but means no frame will ever complete. */
	data->resourceCalc();

	ret = data->propagateFormats();
	if (ret)
		return ret;

	format.fourcc = V4L2PixelFormat(V4L2_PIX_FMT_NV12);
	format.size = cfg.size;

	ret = data->video_->setFormat(&format);
	if (ret)
		return ret;

	if (format.size != cfg.size) {
		LOG(Xaga, Error) << "Capture format " << format.size
				 << " does not match " << cfg.size;
		return -EINVAL;
	}

	cfg.stride = format.planes[0].bpl;
	cfg.frameSize = format.planes[0].size;

	data->a3a_.configure(cfg.size.width, cfg.size.height,
			      data->info_->scenario == 7 ? 60 : 30);
	data->a3a_.setSensorTiming(data->frameLength(), data->lineTimeNs());
	data->af_.configure(cfg.size.width, cfg.size.height, data->info_->af);
	data->af_.setSwMeter(!getenv("XAGA_AF_HW"));

	LOG(Xaga, Info) << "Capture: NV12 " << cfg.size << " stride " << cfg.stride
			<< " frame " << cfg.frameSize;

	ret = data->allocateBuffers();
	if (ret)
		return ret;

	cfg.setStream(&data->stream_);

	return 0;
}

int PipelineHandlerXaga::exportFrameBuffers(Camera *camera, Stream *stream,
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
		XagaMem mem;
		int ret = xagaHeapAlloc(size, &mem, false);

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

int PipelineHandlerXaga::start(Camera *camera, const ControlList *controls)
{
	XagaCameraData *data = cameraData(camera);
	int ret;

	/* One ISP session at a time (kernel and Android limitation). */
	if (data_ && data_ != data)
		return -EBUSY;
	data_ = data;

	/*
	 * Bring up the in-process CCD composer once per process.  It opens
	 * /dev/mtk_ccd and answers the CREATE / CONFIG / FRAME / DESTROY events
	 * itself, so there is no server and no dlopen.
	 */
	static bool ccdTried = false;
	static bool ccdReady = false;

	if (!ccdTried) {
		ccdTried = true;
		ccdReady = ccd_init() == 0;
		if (!ccdReady)
			LOG(Xaga, Error) << "CCD init (/dev/mtk_ccd) failed: "
					 << strerror(errno);
	}
	if (!ccdReady)
		return -ENODEV;

	/* REQBUFS on every node, in the harness order. */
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

	/*
	 * Bound to a request fd, so it has to happen after REQBUFS.  The mainline
	 * V4L2 core zeroes v4l2_pix_format_mplane.reserved before calling the
	 * driver's s_fmt (memset_after(p, 0, fmt.pix_mp.xfer_func) in
	 * v4l2-ioctl.c), so the request fd never reaches mtk_cam_vidioc_s_fmt()
	 * and the ioctl fails with -EINVAL.  That is what the harness sees as
	 * well, and it is not fatal there, so keep going: frames complete
	 * without the CAM_CMD_CONFIG this path was supposed to trigger.
	 */
	ret = data->busySetFormat();
	if (ret)
		LOG(Xaga, Info) << "busy-path S_FMT rejected (" << ret
				<< "), continuing (non-fatal)";


	ret = data->streamOn();
	if (ret)
		goto err_release;

	/* The sensor's stream-on init wipes an earlier exposure set. */
	data->sensorApplyDefault();
	if (controls)
		data->applyControls(*controls);

	data->af_.start();


	LOG(Xaga, Info) << "Streaming with the in-process CCD composer";
	return 0;

err_release:
	for (unsigned int i = 0; i < data->statsCount_; i++)
		data->stats_[i]->releaseBuffers();
	data->metaOut_->releaseBuffers();
	data->video_->releaseBuffers();
	data->buffersReady_ = false;
	data->sensorPowerOff();
	data->streaming_ = false;
	data_ = nullptr;
err:
	return ret;
}

void PipelineHandlerXaga::stopDevice(Camera *camera)
{
	XagaCameraData *data = cameraData(camera);

	data->streamOff();
	data->sensorPowerOff();

	data->metaOut_->releaseBuffers();
	for (unsigned int i = 0; i < data->statsCount_; i++)
		data->stats_[i]->releaseBuffers();
	data->video_->releaseBuffers();

	data->af_.stop();

	data->buffersReady_ = false;
	data->inFlight_.clear();
	data_ = nullptr;
}

int PipelineHandlerXaga::queueRequestDevice(Camera *camera, Request *request)
{
	XagaCameraData *data = cameraData(camera);
	FrameBuffer *buffer = request->findBuffer(&data->stream_);
	V4L2Request *v4l2Request;
	unsigned int index;
	int ret;

	if (!buffer) {
		LOG(Xaga, Error) << "Request has no buffer for the capture stream";
		return -EINVAL;
	}

	if (!data->buffersReady_) {
		LOG(Xaga, Error) << "Request queued while the camera is not streaming";
		return -EINVAL;
	}

	v4l2Request = data->acquireRequest();
	if (!v4l2Request) {
		LOG(Xaga, Error) << "No free media request";
		return -EBUSY;
	}

	data->applyControls(request->controls());
	data->applyAfControls(request->controls());

	/*
	 * Zoom window for this frame.  An absent ScalerCrop means the full
	 * frame; the composer rewrites the scaler blocks only when the window
	 * differs from it, so an unzoomed stream stays bit-identical.
	 */
	{
		const auto &requested = request->controls().get(controls::ScalerCrop);
		const Size &size = data->stream_.configuration().size;
		const Size &array = data->info_->pixelArray;

		if (!requested) {
			xccd_set_crop(0, 0, 0, 0, array.width, array.height);
		} else {
			Rectangle crop = *requested;

			/*
			 * The scaler can only decimate: a window smaller than
			 * the stream would have to be upscaled, and that is
			 * where the CAM_YUV path breaks (the luma scaler stops
			 * following the chroma one and the picture goes
			 * green/magenta).  Clamp such a window to the stream
			 * size, keeping its centre, so the largest zoom is the
			 * point where the window reaches the output.
			 */
			if (crop.width < static_cast<int>(size.width) ||
			    crop.height < static_cast<int>(size.height)) {
				static bool warned;

				if (!warned) {
					warned = true;
					LOG(Xaga, Warning)
						<< "ScalerCrop " << crop
						<< " is below the stream size " << size
						<< ", clamping to it (maximum zoom)";
				}

				if (crop.width < static_cast<int>(size.width))
					crop.width = size.width;
				if (crop.height < static_cast<int>(size.height))
					crop.height = size.height;
				const int maxX = static_cast<int>(array.width) - static_cast<int>(crop.width);
				const int maxY = static_cast<int>(array.height) - static_cast<int>(crop.height);
				const int nx = static_cast<int>(crop.x)
					+ (static_cast<int>(requested->width) - static_cast<int>(crop.width)) / 2;
				const int ny = static_cast<int>(crop.y)
					+ (static_cast<int>(requested->height) - static_cast<int>(crop.height)) / 2;

				crop.x = static_cast<decltype(crop.x)>(std::clamp(nx, 0, maxX));
				crop.y = static_cast<decltype(crop.y)>(std::clamp(ny, 0, maxY));
			}

			xccd_set_crop(crop.x, crop.y, crop.width, crop.height,
				      array.width, array.height);
		}
	}

	/* The internal buffers of this frame follow the media request lease. */
	index = data->slotOf(v4l2Request);

	ret = data->video_->queueBuffer(buffer, v4l2Request);
	if (ret) {
		LOG(Xaga, Error) << "Failed to queue capture buffer: " << ret;
		data->releaseRequest(v4l2Request);
		return ret;
	}

	ret = data->metaOut_->queueBuffer(data->metaBufs_[index].buffer.get(),
					  v4l2Request);
	if (ret) {
		LOG(Xaga, Error) << "Failed to queue meta-input buffer: " << ret;
		data->releaseRequest(v4l2Request);
		return ret;
	}

	for (unsigned int i = 0; i < data->statsCount_; i++) {
		ret = data->stats_[i]->queueBuffer(data->statsBufs_[i][index].buffer.get(),
						   v4l2Request);
		if (ret) {
			LOG(Xaga, Error) << "Failed to queue statistics buffer "
					 << i << ": " << ret;
			data->releaseRequest(v4l2Request);
			return ret;
		}
	}

	ret = v4l2Request->queue();
	if (ret) {
		LOG(Xaga, Error) << "Failed to queue media request: " << ret;
		data->releaseRequest(v4l2Request);
		return ret;
	}

	data->inFlight_[buffer] = v4l2Request;

	return 0;
}

void PipelineHandlerXaga::captureBufferReady(FrameBuffer *buffer)
{
	Request *request = buffer->request();
	XagaCameraData *data = data_;

	if (!data) {
		/*
		 * A completion that lands after stopDevice(): there is no
		 * pipeline state left, but the application's request still has
		 * to be completed or its queue never drains.
		 */
		Request *request = buffer->request();

		if (request) {
			completeBuffer(request, buffer);
			completeRequest(request);
		}
		return;
	}

	if (getenv("XAGA_FRAME_LOG"))
		LOG(Xaga, Info) << "capture seq " << buffer->metadata().sequence
				<< " fd " << buffer->planes()[0].fd.get()
				<< " ts " << buffer->metadata().timestamp
				<< " slot " << data->slotOf(data->inFlight_[buffer])
				<< " status " << buffer->metadata().status
				<< " bytesused "
				<< buffer->metadata().planes()[0].bytesused;

	/*
	 * XAGA_STATS_LIVE=<prefix>: the CCD programs one statistics destination
	 * per node for the whole session, so the payload lands in the same
	 * statistics buffer every frame.  Find it (first 4 KB non-zero count)
	 * and dump it once per captured frame, to see whether it is refreshed
	 * per frame.
	 */
	if (const char *live = getenv("XAGA_STATS_LIVE")) {
		for (unsigned int i = 0; i < data->statsCount_; i++) {
			const XagaMem *best = nullptr;
			unsigned int bestHdr = 0;

			for (const XagaMem &cand : data->statsBufs_[i]) {
				const unsigned char *q =
					static_cast<const unsigned char *>(cand.va);
				unsigned int c = 0;

				for (unsigned int k = 0; k < 4096 && k < cand.len; k++)
					c += q[k] ? 1 : 0;

				if (c > bestHdr) {
					bestHdr = c;
					best = &cand;
				}
			}

			if (!best)
				continue;

			std::string path = std::string(live) + ".stats" +
					   std::to_string(i) + ".f" +
					   std::to_string(buffer->metadata().sequence);
			FILE *f = fopen(path.c_str(), "wb");

			if (f) {
				fwrite(best->va, 1, best->len, f);
				fclose(f);
			}
		}
	}

	/*
	 * The media request itself is released from its requestDone signal, not
	 * here: the statistics buffers of this frame may still be in flight.
	 */
	data->inFlight_.erase(buffer);

	/*
	 * Measure the delivered NV12 frame: the AE servo and the software
	 * sharpness.  The pixels are left exactly as the ISP wrote them - the
	 * tone curve and the chroma offset the port used to apply here are
	 * gone, because the ISP output is what matches the stock rendering.
	 */
	if (buffer->planes().size() >= 2 &&
	    buffer->planes()[0].fd == buffer->planes()[1].fd) {
		size_t total = 0;

		for (const FrameBuffer::Plane &plane : buffer->planes())
			total += plane.length;

		/*
		 * The kernel occasionally completes a buffer without writing a
		 * frame into it (its timestamp is left at the value of the first
		 * frame that used the buffer, and the pixels are that old frame).
		 * Hand the application the previous frame instead of the stale
		 * image: a repeated frame is invisible, a jump in brightness is
		 * exactly the flicker the user sees.
		 */
		const uint64_t kernelTs = buffer->metadata().timestamp;
		auto tsIt = data->lastKernelTs_.find(buffer);
		bool stale = kernelTs && tsIt != data->lastKernelTs_.end() &&
			     tsIt->second == kernelTs;

		data->lastKernelTs_[buffer] = kernelTs;

		void *va = mmap(nullptr, total, PROT_READ | PROT_WRITE, MAP_SHARED,
				buffer->planes()[0].fd.get(), 0);
		if (va != MAP_FAILED) {
			/*
			 * Debug aid: burn the software AF window into the luma
			 * plane, so a normal client (plasma-camera) shows exactly
			 * which pixels the sharpness meter samples.  This is the
			 * only place the pipeline writes pixels, and it is opt-in.
			 */
			if (getenv("XAGA_DRAW_AF_WINDOW")) {
				int wx, wy;
				unsigned int ww, wh, sw, sh;

				data->a3a_.afWindowRect(&wx, &wy, &ww, &wh);
				sw = data->stream_.configuration().size.width;
				sh = data->stream_.configuration().size.height;
				if (ww && wh && wx < (int)sw && wy < (int)sh) {
					uint8_t *luma = static_cast<uint8_t *>(va);
					unsigned int stride =
						data->stream_.configuration().stride;
					unsigned int x1 = std::min(wx + (int)ww, (int)sw);
					unsigned int y1 = std::min(wy + (int)wh, (int)sh);

					if ((unsigned int)wx < x1 && (unsigned int)wy < y1) {
						for (unsigned int x = wx; x < x1; x++) {
							luma[(unsigned int)wy * stride + x] = 235;
							luma[(y1 - 1) * stride + x] = 235;
						}
						for (unsigned int y = wy; y < y1; y++) {
							luma[y * stride + wx] = 235;
							luma[y * stride + x1 - 1] = 235;
						}
					}
				}
			}

			if (stale && data->lastFrame_.size() == total) {
				memcpy(va, data->lastFrame_.data(), total);
				if (!data->staleFrames_++)
					LOG(Xaga, Info) << "stale frame replaced with the previous one";
			} else if (!stale) {
				data->lastFrame_.assign(static_cast<uint8_t *>(va),
							static_cast<uint8_t *>(va) + total);
			}
			int exp, gain;

			if (getenv("XAGA_NO_POSTPROC"))
				(void)exp, (void)gain;
			else {
				if (data->a3a_.processFrame(static_cast<uint8_t *>(va),
							    total, &exp, &gain))
					data->sensorSetExpGain(exp, gain);

				/*
				 * With a metering window the AF servo follows the
				 * software sharpness: the ISP's AFO statistics
				 * only exist inside the fixed hardware ROI, so a
				 * click outside it would otherwise focus whatever
				 * the ROI happens to contain.
				 */
				if (data->af_.swMeter()) {
					double fv = data->a3a_.swSharpness();

					if (getenv("XAGA_AF_LOG")) {
						static int n;

						if (n++ < 12)
							LOG(Xaga, Info)
								<< "af sw fv " << fv
								<< " window "
								<< data->a3a_.afWindow();
					}
					data->af_.processSw(fv);
				}
			}
			munmap(va, total);
		}
	}

	/*
	 * The kernel does not report a buffer timestamp on this path; give the
	 * application a monotonic frame time instead of zero (cam's frame rate
	 * display, recorder pacing and plasma-camera's frame timing all use it).
	 */
	if (!buffer->metadata().timestamp) {
		struct timespec ts;

		clock_gettime(CLOCK_MONOTONIC, &ts);
		buffer->_d()->metadata().timestamp =
			static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + ts.tv_nsec;
	}

	request->_d()->metadata().set(controls::SensorTimestamp,
				      buffer->metadata().timestamp);
	request->_d()->metadata().set(controls::AfState,
				      static_cast<int32_t>(data->af_.state()));
	request->_d()->metadata().set(controls::LensPosition,
				      static_cast<float>(data->af_.lensPosition()));
	/*
	 * Focus figure of merit: the software sharpness the AF servo uses, so a
	 * client (the bring-up panel) can plot the focus curve directly instead
	 * of scraping debug logs.
	 */
	/*
	 * XAGA_AF_LOG_FV: one line per frame with the software sharpness and the
	 * lens position, for measuring the focus curve offline.
	 */
	if (getenv("XAGA_AF_LOG_FV"))
		LOG(Xaga, Info) << "af fv " << data->a3a_.swSharpness()
				<< " lens " << data->af_.lensPosition();

	request->_d()->metadata().set(controls::FocusFoM,
				      static_cast<int32_t>(data->a3a_.swSharpness() * 10000.0));

	completeBuffer(request, buffer);
	completeRequest(request);
}

void PipelineHandlerXaga::statsBufferReady(unsigned int index, FrameBuffer *buffer)
{
	static unsigned int logged;
	XagaCameraData *data = data_;
	const XagaMem *mem = nullptr;
	unsigned int slot = 0;
	unsigned int nonzero = 0;
	const unsigned char *p;
	size_t length;

	if (!data)
		return;

	for (unsigned int i = 0; i < data->statsBufs_[index].size(); i++) {
		if (data->statsBufs_[index][i].buffer.get() == buffer) {
			mem = &data->statsBufs_[index][i];
			slot = i;
			break;
		}
	}

	if (!mem || !mem->va)
		return;

	/*
	 * How much of the statistics buffer did the ISP actually write?  A
	 * correct run has ~428 KB of payload in partial-meta-0 (AAO/AAHO/flko/
	 * tsf) and ~78 KB in partial-meta-1 (AFO) - see the runbook.  Header
	 * only means the statistics DMAs were never armed.
	 */
	p = static_cast<const unsigned char *>(mem->va);
	length = mem->len;
	for (size_t i = 0; i < length; i++)
		nonzero += p[i] ? 1 : 0;

	if (logged < 8 * kStatsNodes) {
		LOG(Xaga, Info) << "statistics " << index << " buf " << slot
				<< ": bytesused "
				<< buffer->metadata().planes()[0].bytesused
				<< ", nonzero " << nonzero << "/" << length;
		logged++;
	}

	if (index == 1)
		data->af_.process(p, length);

	const char *dump = getenv("XAGA_STATS_DUMP");

	if (dump) {
		std::string path = std::string(dump) + ".stats" +
				   std::to_string(index) + ".f" +
				   std::to_string(buffer->metadata().sequence) +
				   ".buf" + std::to_string(slot);
		FILE *f = fopen(path.c_str(), "wb");

		if (f) {
			fwrite(p, 1, length, f);
			fclose(f);
		}
	}
}

bool PipelineHandlerXaga::match(DeviceEnumerator *enumerator)
{
	/* Rollback switch: the socket-based handler still works with its service. */
	if (getenv("LIBCAMERA_XAGA_OLD"))
		return false;

	DeviceMatch dm("mtk-cam");

	dm.add("sensor0");
	dm.add("seninf-2");
	dm.add("mtk-cam raw-0");
	dm.add("mtk-cam raw-0 yuvo-1");
	dm.add("mtk-cam raw-0 meta-input");

	std::shared_ptr<MediaDevice> media = acquireMediaDevice(enumerator, dm);
	if (!media)
		return false;

	/*
	 * All cameras share one media graph and one ISP.  Their devices are
	 * opened lazily in configure(), so enumeration never touches hardware.
	 * Only one camera can stream at a time (start() enforces it), which is
	 * the kernel's and Android's behaviour anyway.
	 */
	unsigned int index = 0;

	for (const XagaCameraInfo &info : xagaCameras) {

		std::unique_ptr<XagaCameraData> data =
			std::make_unique<XagaCameraData>(this, media, &info);

		std::set<Stream *> streams{ &data->stream_ };

		std::shared_ptr<Camera> camera =
			Camera::create(std::move(data), "xaga:" + std::to_string(index++),
				       streams);
		registerCamera(std::move(camera));
	}

	return true;
}

REGISTER_PIPELINE_HANDLER(PipelineHandlerXaga, "xaga")

} /* namespace libcamera */
