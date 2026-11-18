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
#include <atomic>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <map>
#include <memory>
#include <optional>
#include <queue>
#include <set>
#include <string>
#include <thread>
#include <ctime>
#include <sched.h>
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

/* PDAF: 580 PD pixels per line (290 pairs), packed RAW10 on SENINF pad 6. */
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
constexpr unsigned int kPdWidth = 580;
constexpr unsigned int kPdBusCode = 0x3007;	/* MEDIA_BUS_FMT_SBGGR10_1X10 */
/*
 * One CAMSV buffer per in-flight capture request: the PD pipe is drained in
 * lock-step with the raw requests, so its ring must be at least as deep or it
 * runs dry and the session deadlocks (the driver allows up to 16).
 */
/* One PD buffer per media-request slot: each request carries its own, exactly
 * like the meta/stats internal buffers. */
constexpr unsigned int kPdBuffers = kSlotCount;

/*
 * Per-ROI PD estimator (XAGA_AF_PD_REF), ported from the offline reference
 * isp/af-analysis/pd_ref.py and fitted to the vendor golden dataset: the
 * correlation peak position in 2-px slots maps to a defocus phase as
 * pd = kPdRefSlope * lag + kPdRefBias (R2 0.87, residual 0.15 px rms), with
 * its in-focus value kPdRefFocus used as the loop's reference.
 *
 * The 16 PD pair positions of a 16x16 block are not a plain image: the 8
 * aperture lines of a block row each sample two x positions 8 px apart, and
 * the x phase cycles with the line (1, 3, 7, 5, 1, 3, 7, 5), so scattering the
 * samples onto that 2-px grid and integrating vertically yields one 1-D
 * profile per sub-aperture.  Summing into the two raw plane columns instead
 * destroys the phase (measured: R2 collapses from 0.88 to 0.02-0.35).
 * The structural offset R = L + (1, 0) is 0.5 slot and must be removed from
 * the correlation, or the peak is biased and R2 drops to 0.58.
 */
constexpr double kPdRefSlope = -0.1341;
constexpr double kPdRefBias = 0.0993;
constexpr unsigned int kPdRefMaxLag = 10;	/* +-2-px slots */
constexpr unsigned int kPdRefUps = 4;		/* interpolation of the peak */
constexpr double kPdRefPairOffset = 0.5;	/* R = L + (1,0) */
constexpr unsigned int kPdRefFlatWin = 32;	/* profile samples, for r */
constexpr double kPdRefK = 300.0;		/* DAC/px, EEPROM slope 294..308 */
/*
 * The pd this module reports with the scene in focus: the estimator's own
 * zero, i.e. kPdRefBias plus kPdRefSlope * (the in-focus lag of ~0.5 slot).
 * Measured 2026-11-17 on the device: 0.036 px at rest (dry trace at lens 512,
 * r 0.93) and it reproduces the golden zero crossing (lens 488, see
 * isp/af-analysis/pd-line-grouping.md 7c/8).  In XAGA_AF_PD_REF mode this is
 * the *constant* reference the jump loop aims at: pd is absolute there, so
 * latching the live measurement is wrong (it latched -0.81 in the field while
 * the lens was still moving after a sweep, and the loop chased an unreachable
 * target).  Override with XAGA_AF_PD_REFVAL.
 */
constexpr double kPdRefFocus = 0.036;
constexpr double kPdRefMinR = 0.8;		/* gate on the normalised r */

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
	/*
	 * Stream the PDAF CAMSV pipe together with the raw pipe (vendor
	 * "camsv is part of the raw pipeline's ctx" topology) and expose the
	 * two sub-aperture images as extra streams.
	 */
	bool pd = false;
	/*
	 * Number of PD lines the sensor's PD virtual channel carries in this
	 * mode (0 = same as the sensor mode height).  It is 16 * i4BlockNumY
	 * of the imgsensor PD block map: 217 blocks = 3472 lines for the full
	 * 4:3 mode, but only 162 blocks = 2592 lines for the 16:9 video mode,
	 * whose readout is 4640x2612.  Driving the CAMSV with 2612 lines makes
	 * its TG wait 20 lines past the end of the PD frame and the DMA faults.
	 */
	unsigned int pdHeight = 0;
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
	/* 1440p60 also streams the PD VC internally: this is the mode apps pick */
	{ "Main 1440p 16:9 60", 0, 7, { 2560, 1440 },  { 4640, 3472 },
	  false, true, true, 2592 },
	{ "Main 1440p 16:9 30", 0, 2, { 2560, 1440 },  { 4640, 3472 }, false, true },
	{ "Main 2160p 16:9 60", 0, 7, { 3840, 2160 },  { 4640, 3472 }, false, true },
	{ "Main 2160p 16:9 30", 0, 2, { 3840, 2160 },  { 4640, 3472 }, false, true },
	{ "Ultra Wide",         3, 0, { 1604, 1200 },  { 3264, 2448 }, false, false },
	{ "Macro",              2, 0, { 1600, 1200 },  { 1600, 1200 }, false, false },
	{ "Front",              1, 0, { 1604, 1200 },  { 2304, 1728 }, true, false },
	/* raw 1440p60 + PDAF CAMSV in the same camsys ctx, L/R sub-apertures */
	{ "Main 1440p 16:9 60 + PD", 0, 7, { 2560, 1440 }, { 4640, 3472 },
	  false, true, true, 2592 },
};

class XagaCameraData : public Camera::Private
{
public:
	XagaCameraData(PipelineHandler *pipe, const std::shared_ptr<MediaDevice> &media,
		       const XagaCameraInfo *info)
		: Camera::Private(pipe), media_(media), info_(info)
	{
		if (const char *e = getenv("XAGA_PD_LOG"))
			pdLogEvery_ = strtoul(e, nullptr, 0);
		if (const char *e = getenv("XAGA_PD_SLOPE"))
			pdSlope_ = strtod(e, nullptr);
		if (const char *e = getenv("XAGA_PD_REF"))
			pdRef_ = strtod(e, nullptr);
		/*
		 * PDAF is the default focus loop on the cameras that stream the
		 * PD pipe (the "1440p 60 + PD" modes): the disparity is an
		 * absolute distance signal with an EEPROM slope, the loop is
		 * calibrated on the module, and the contrast engine cannot
		 * compete with it for either accuracy or rate.  The contrast
		 * engine is idled while PD runs (XagaAf::setPdRef).
		 *
		 * XAGA_AF_PD=0 / "off" opts out and gives the contrast AF back;
		 * any other value keeps the explicit forms (1 = PD scan,
		 * "jump" / 2 = jump straight to the target lens).
		 */
		if (info_->pd) {
			pdAf_ = true;
			pdJump_ = true;
			pdRefEn_ = true;
			/*
			 * Vendor-like continuous correction is the default: the
			 * jump-settle-confirm loop tops out near 2 jumps/s on a
			 * moving subject, the slew tracks at the frame rate and
			 * still holds still in focus (deadband + confidence
			 * gate).  XAGA_AF_PD_SLEW=0 brings the jump loop back,
			 * =<dac> changes the per-frame cap.
			 */
			pdSlew_ = true;
			pdSlewStep_ = 25;
			pdJumpStep_ = 25;
		}

		if (const char *e = getenv("XAGA_AF_PD")) {
			if (!strcmp(e, "0") || !strcmp(e, "off")) {
				pdAf_ = false;
				pdJump_ = false;
				pdRefEn_ = false;
			} else {
				pdAf_ = atoi(e) != 0 || !strcmp(e, "jump");
				pdJump_ = atoi(e) == 2 || !strcmp(e, "jump");
			}
		}

		if (pdAf_) {
			if (const char *v = getenv("XAGA_AF_PD_K"))
				pdJumpK_ = atof(v);
			if (const char *v = getenv("XAGA_AF_PD_MAX"))
				pdJumpMax_ = std::max(1, atoi(v));
			if (const char *v = getenv("XAGA_AF_PD_TRIG"))
				pdJumpTrig_ = atof(v);
			if (const char *v = getenv("XAGA_AF_PD_MINJ"))
				pdJumpMin_ = std::max(1, atoi(v));
			if (const char *v = getenv("XAGA_AF_PD_TEST"))
				pdJumpTest_ = atoi(v);
			if (const char *v = getenv("XAGA_AF_PD_AGGR"))
				pdJumpAggr_ = atoi(v) != 0;
			if (const char *v = getenv("XAGA_AF_PD_AGGR_AVG"))
				pdJumpAggrAvg_ = std::max(1, atoi(v));
			if (const char *v = getenv("XAGA_AF_PD_AGGR_HOLD"))
				pdJumpAggrHold_ = strtoul(v, nullptr, 0);
			if (const char *v = getenv("XAGA_AF_PD_RAW"))
				pdJumpRaw_ = atoi(v) != 0;
			if (const char *v = getenv("XAGA_AF_PD_DRY"))
				pdDry_ = atoi(v) != 0;
			/*
			 * XAGA_AF_PD_REF=1: use the per-ROI NCC estimator
			 * (pd_ref.py) instead of the global LSQ window fit, with
			 * the EEPROM slope as a fixed gain instead of the
			 * self-refining one.  Everything else in the loop, and
			 * the whole old path when this is unset, is untouched.
			 */
			if (const char *v = getenv("XAGA_AF_PD_REF"))
				pdRefEn_ = atoi(v) != 0;
			if (const char *v = getenv("XAGA_AF_PD_REF_K"))
				pdRefK_ = atof(v);
			if (const char *v = getenv("XAGA_AF_PD_REF_R"))
				pdRefMinR_ = atof(v);
			if (const char *v = getenv("XAGA_AF_PD_REF_RLOOSE"))
				pdRefLooseR_ = atof(v);
			if (const char *v = getenv("XAGA_AF_PD_REF_STUCK"))
				pdRefStuck_ = std::max(1, atoi(v));
			/*
			 * XAGA_AF_PD_REF_ALWAYS=1: jump on every frame with a
			 * measurement, ignoring the correlation gate, the 0.06 px
			 * trigger, the 12 DAC dead band, the three-frame sign
			 * confirmation, the jump limit and the post-jump settle.
			 * A bring-up tool: it makes the loop hunt at frame rate so
			 * the direction and the gain can be watched directly.
			 */
			if (const char *v = getenv("XAGA_AF_PD_REF_ALWAYS"))
				pdRefAlways_ = atoi(v) != 0;
			/*
			 * XAGA_AF_PD_REFVAL: use a fixed focus disparity instead of
			 * latching one from the contrast lock.  The disparity at
			 * focus is a module constant (structural offset + bias), so
			 * this is the "absolute" PD model: the loop moves the lens
			 * until disp == REFVAL, wherever the subject is.
			 */
			if (const char *v = getenv("XAGA_AF_PD_REFVAL")) {
				pdJumpRefVal_ = atof(v);
				pdJumpRefFixed_ = true;
			}
			if (const char *v = getenv("XAGA_AF_PD_STEP"))
				pdJumpStep_ = strtoul(v, nullptr, 0);
			if (const char *v = getenv("XAGA_AF_PD_SLEW")) {
				pdSlewStep_ = strtoul(v, nullptr, 0);
				pdSlew_ = pdSlewStep_ > 0;
				pdJumpStep_ = pdSlew_ ? pdSlewStep_ : 0;
			}
			if (const char *v = getenv("XAGA_AF_PD_SLEW_GAIN"))
				pdSlewGain_ = std::clamp(atoi(v), 5, 200);
			if (getenv("XAGA_AF_FIXED") || getenv("XAGA_AF_RAMP"))
				pdAf_ = false;
			if (const char *v = getenv("XAGA_AF_PD_LO"))
				pdAfLo_ = atoi(v);
			if (const char *v = getenv("XAGA_AF_PD_HI"))
				pdAfHi_ = atoi(v);
			if (const char *v = getenv("XAGA_AF_PD_COARSE"))
				pdAfCoarse_ = std::max(2, atoi(v));
			if (const char *v = getenv("XAGA_AF_PD_FINE"))
				pdAfFine_ = std::max(2, atoi(v));
			if (const char *v = getenv("XAGA_AF_PD_SETTLE"))
				pdAfSettle_ = std::max(1, atoi(v));
			if (const char *v = getenv("XAGA_AF_PD_TRIG"))
				pdAfTrig_ = atof(v);
			if (const char *v = getenv("XAGA_AF_PD_MINCORR"))
				pdAfMinCorr_ = atof(v);
			if (const char *v = getenv("XAGA_AF_PD_MINN"))
				pdAfMinN_ = strtoul(v, nullptr, 0);
			if (const char *v = getenv("XAGA_AF_PD_AVG"))
				pdAfAvg_ = std::max(1, atoi(v));
			if (const char *v = getenv("XAGA_AF_PD_MEAS"))
				pdMeasEvery_ = std::max(1, atoi(v));
			if (const char *v = getenv("XAGA_AF_PD_SETTLE_MS"))
				pdSettleMs_ = std::max(0.0, atof(v));
			if (const char *v = getenv("XAGA_AF_PD_AVG_MS"))
				pdAvgMs_ = std::max(0.0, atof(v));
			if (const char *v = getenv("XAGA_AF_PD_DWELL_MS"))
				pdDwellMs_ = std::max(0.0, atof(v));
			if (const char *v = getenv("XAGA_AF_PD_WIN"))
				pdAfWinPct_ = std::clamp(atoi(v), 5, 100);
		}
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
	void mainRateTick(int64_t stampNs);
	void stopPd();
	void handlePdBuffer(FrameBuffer *buffer);
	bool completePdPair(Request *request, bool useLast);
	void unpackPd(const uint8_t *src, unsigned int height, uint8_t *l,
		      uint8_t *r);
	void *mapPdStream(FrameBuffer *buffer);
	Size pdStreamSize() const;
	/* One PD disparity measurement over a sensor-coordinate rectangle. */
	struct PdEstimate {
		double disparity = 0.0;	/* sensor px, +1.0 is the structural offset */
		double corr = 0.0;
		double sharp = 0.0;
		unsigned int n = 0;
	};

	PdEstimate estimatePd(unsigned int x0, unsigned int y0, unsigned int x1,
			      unsigned int y1, unsigned int rowStep) const;
	/*
	 * Per-ROI NCC estimator (XAGA_AF_PD_REF=1).  Every sub-ROI of the AF
	 * window gets its own correlation peak; the median is the measurement
	 * and the min/max spread says whether the ROI scatter is stable.
	 */
	struct PdRef {
		double pd = 0.0;	/* defocus phase, sensor px */
		double lag = 0.0;	/* correlation peak, 2-px slots */
		double corr = 0.0;	/* contrast-normalised correlation */
		double pdMin = 0.0, pdMax = 0.0;
		unsigned int nroi = 0;
	};

	PdRef estimatePdRef() const;
	void pdRefRoi(const uint16_t *pl, const uint16_t *pr,
		      unsigned int bx0, unsigned int by0, unsigned int bw,
		      unsigned int bh, double *lag, double *corr,
		      unsigned int *samples) const;
	bool pdRefStuckTick(int clamp);
	void updatePdPhase();
	void queuePdFrame(Request *request);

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

	/*
	 * PDAF CAMSV.  The CAMSV video node is a normal V4L2 capture device
	 * whose buffers are queued *without* a media request: inside the shared
	 * raw ctx they travel through the driver's request-less CAMSV path
	 * (mtk_cam_sv_req_enqueue + apply_all_buffers), and every frame-done is
	 * completed standalone by mtk_cam_frame_done_work().
	 */
	std::unique_ptr<XagaVideoDevice> pdVideo_;
	std::unique_ptr<XagaSubdevice> pdSubdev_;
	std::string pdSubdevName_;	/* CAMSV or MRAW block behind the sv pipe */
	std::unique_ptr<XagaVideoDevice> pdCamVideo_;	/* its main-stream node */
	Stream pdLStream_;
	Stream pdRStream_;
	std::vector<XagaMem> pdBufs_;
	std::map<FrameBuffer *, void *> pdMaps_;
	std::vector<uint8_t> pdLastL_, pdLastR_;	/* last unpacked pair */
	uint32_t pdLastSeq_ = 0;
	unsigned int pdFrames_ = 0;
	unsigned int pdLogEvery_ = 15;
	/*
	 * Delivery-rate witness.  The loop can only jump once per PD frame, so
	 * "it jumps less often in some runs" is a question about this rate: the
	 * CAMSV channel's own frame period (hardware stamps, so a drop shows up
	 * as a multiple), versus the time this process spends on each frame.
	 */
	int64_t pdStampPrev_ = 0;
	int64_t pdStampSum_ = 0;
	int64_t pdStampMin_ = 0;
	int64_t pdStampMax_ = 0;
	unsigned int pdStampN_ = 0;
	uint64_t pdWorkSum_ = 0;	/* ns from entry to re-queue */
	uint64_t pdTickSum_ = 0;	/* ns inside pdAfTick() */
	unsigned int pdNoReq_ = 0;	/* frames with no request pending */
	uint64_t pdUnpackNs_ = 0;	/* cost split of the per-frame work */
	uint64_t pdPhaseNs_ = 0;
	uint64_t pdLsqSkip_ = 0;
	/*
	 * Buffers of our own pool that the driver still owns.  The CAMSV
	 * channel silently drops a frame when it has no buffer to write, so
	 * this is 8 when this process keeps up and 1 when it is the bottleneck.
	 */
	unsigned int statsFrames_ = 0;	/* main/ISP frames, for the rate line */
	unsigned int pdMainBase_ = 0;
	int64_t mainStampNs_ = 0;	/* last main frame, for the join gate */
	/* Main/ISP path rate, logged whether or not the PD node joined. */
	int64_t mainRatePrev_ = 0;
	int64_t mainDtSum_ = 0;
	int64_t mainDtMin_ = 0;
	int64_t mainDtMax_ = 0;
	unsigned int mainDtN_ = 0;
	double pdPhase_ = 0.0;
	double pdPhaseCorr_ = 0.0;
	double pdSharp_ = 0.0;
	unsigned int pdPhaseN_ = 0;
	PdEstimate pdWin_;		/* the AF window's own measurement */
	PdRef pdRoi_;			/* XAGA_AF_PD_REF measurement */
	/*
	 * XAGA_AF_PD_REF worst case in the field: parked too close the
	 * apertures decorrelate (r 0.33..0.67) exactly while pd asks for the
	 * far end, the gate rejects every frame and the lens freezes at a
	 * limit where r cannot recover.  pdRefLooseR_ accepts a large error at
	 * a low correlation and pdRefStuck_ forces a mid-range recovery.
	 */
	double pdRefLooseR_ = 0.40;
	unsigned int pdRefStuck_ = 10;
	unsigned int pdRefStuckN_ = 0;	/* consecutive unusable frames */
	unsigned int pdRefLooseN_ = 0;	/* loose-frame log divider */
	bool pdRefSwept_ = false;	/* recovery sweep already used */
	bool pdRefAlways_ = false;	/* XAGA_AF_PD_REF_ALWAYS */
	int pdRefLastClamp_ = 0;	/* last target pressed on a limit */
	mutable unsigned int pdRoiBox_[4] = { 0, 0, 0, 0 };	/* bx0,by0,bw,bh */
	bool pdRefEn_ = false;
	double pdRefK_ = kPdRefK;	/* DAC per px, fixed (not self-refining) */
	double pdRefMinR_ = kPdRefMinR;
	/*
	 * Disparity -> DAC calibration, from XAGA_PD_SLOPE (lens DAC per
	 * sensor px) and XAGA_PD_REF (disparity of this module at focus).
	 * Both are measured once per module with a contrast sweep, see
	 * pd_fit_cal.py.
	 */
	double pdSlope_ = 0.0;
	double pdRef_ = 0.0;
	/*
	 * PD-only AF (XAGA_AF_PD=1).  disp(lens) peaks at the contrast maximum
	 * on this module (af-stats-and-pdaf.md 10.4), so the scan is a hill
	 * climb on the centre window's disparity: coarse pass over the AF
	 * range, fine pass around the winner, then tracking on the same peak.
	 */
	bool pdAf_ = false;
	enum PdAfState { PdAfIdle, PdAfScan, PdAfTrack } pdAfState_ = PdAfIdle;
	std::vector<int> pdAfPlan_;
	size_t pdAfIdx_ = 0;
	unsigned int pdAfHold_ = 0;
	unsigned int pdAfPhase_ = 0;
	double pdAfBestDisp_ = 0.0;
	int pdAfBestLens_ = 512;
	unsigned int pdAfMiss_ = 0;
	int pdAfLo_ = 430, pdAfHi_ = 821;
	unsigned int pdAfCoarse_ = 9, pdAfFine_ = 5, pdAfSettle_ = 3;
	double pdAfTrig_ = 0.92;
	double pdAfMinCorr_ = 0.85;
	double pdAfLooseCorr_ = 0.50;	/* accepted for a large error */
	unsigned int pdAfMinN_ = 200;
	unsigned int pdAfAvg_ = 4;	/* frames averaged per probe/jump */
	double pdAfSum_ = 0.0;
	unsigned int pdAfAvgCount_ = 0;
	int pdAfWinPct_ = 25;		/* centre window, % of the sensor crop */
	bool pdAfWarned_ = false;

	/*
	 * PD jump mode (XAGA_AF_PD=2 / jump): the contrast engine keeps its
	 * continuous scan and provides the first lock; the disparity at that
	 * lens becomes the reference, and every later re-focus is a single
	 * calibrated jump dac = lens - k*(disp - disp_ref) with the slope k
	 * refined from the previous jump, exactly the vendor's
	 * calFocusLensPos() model.
	 */
	bool pdJump_ = false;
	bool pdJumpArmed_ = false;
	double pdJumpRef_ = 0.0;
	double pdJumpK_ = 250.0;	/* DAC per sensor px (EEPROM prior) */
	double pdJumpTrig_ = 0.06;	/* px error that starts a jump */
	unsigned int pdJumpMax_ = 4;
	unsigned int pdJumpMin_ = 12;	/* ignore jumps below this, DAC */
	unsigned int pdJumpIters_ = 0;	/* jump just applied, awaiting score */
	unsigned int pdJumpCount_ = 0;	/* jumps in the current sequence */
	unsigned int pdJumpBad_ = 0;	/* consecutive out-of-band frames */
	unsigned int pdJumpHold_ = 0;
	int pdJumpDac_ = 0;		/* last applied jump, DAC */
	double pdJumpErr_ = 0.0;	/* error before that jump */
	double pdJumpSign_ = 0.0;	/* sign/level of the confirmed error */
	unsigned int pdJumpWorse_ = 0;	/* consecutive jumps that made it worse */
	int pdJumpTest_ = 0;		/* one-shot defocus for testing */
	/*
	 * XAGA_AF_PD_AGGR=1: jump on every PD frame, no consistency gate and
	 * no deadband - the raw "does the jump model track this scene" mode,
	 * for watching the effect by eye.  DISP -> DAC is logged every jump.
	 */
	bool pdJumpAggr_ = false;
	unsigned int pdJumpAggrAvg_ = 1;
	unsigned int pdJumpAggrHold_ = 0;
	/*
	 * XAGA_AF_PD_RAW=1: no gate at all - every PD frame with any samples
	 * produces a jump.  Neither corr/n nor the deadband nor the iteration
	 * limit is applied, the only clamp is the lens range.  Meant for
	 * watching the loop against real scene movement by hand.
	 */
	bool pdJumpRaw_ = false;
	bool pdJumpRefFixed_ = false;	/* XAGA_AF_PD_REFVAL given */
	double pdJumpRefVal_ = 0.0;
	unsigned int pdJumpStep_ = 0;	/* max |jump| in DAC, 0 = off */
	unsigned int pdSlewStep_ = 0;	/* vendor-like slew cap, DAC/frame */
	/*
	 * XAGA_AF_PD_SLEW=<dac>: vendor-like continuous correction instead of
	 * jump-settle-confirm.  Every averaged decision moves the lens by the
	 * PD target, clamped to <dac>, with no settle hold, no sign
	 * confirmation and no jump limit - but the deadband and the
	 * correlation gate stay, which is what REF_ALWAYS lacks: it hammers
	 * +-25 DAC forever at idle because 25 DAC is exactly the frame-to-
	 * frame L/R alternation of the measurement.
	 */
	bool pdSlew_ = false;
	/*
	 * Slew gain, percent.  Full correction (100) with a 2-frame averaging
	 * lag is a unity-gain loop and oscillates where a move ends; 50 damps
	 * it while still converging in a few frames.  XAGA_AF_PD_SLEW_GAIN.
	 */
	unsigned int pdSlewGain_ = 50;
	/*
	 * XAGA_AF_PD_DRY=1: compute every PD measurement and log what the
	 * loop *would* do, but never move the lens.  The contrast engine is
	 * left idle too, so the lens stays wherever it is: this is the mode
	 * for mapping the PD signal against real scene distances by hand
	 * without the focus actuator confounding it.
	 */
	bool pdDry_ = false;
	void pdApplyLens(int dac, const char *what);
	void pdJumpTick();
	void pdAfTick();
	/*
	 * The AF window in *sensor* pixels.  Xaga3A keeps its copy in image
	 * pixels for the software meter, which is not the space the PD planes
	 * live in, so the sensor rect is latched here when the controls arrive.
	 */
	int afSensorX_ = 0;
	int afSensorY_ = 0;
	unsigned int afSensorW_ = 0;
	unsigned int afSensorH_ = 0;
	std::deque<std::pair<Request *, std::array<FrameBuffer *, 2>>> pdQueue_;
	unsigned int pdHeight_ = 0;
	unsigned int pdStride_ = 0;
	unsigned int pdSize_ = 0;
	bool pdDumped_ = false;
	bool pdRawDumped_ = false;
	bool pdActive_ = false;
	unsigned int pdMeasEvery_ = 2;	/* measure one PD frame in n */
	/*
	 * The jump loop is timed in milliseconds, not in frames.  A session
	 * that delivers 36 fps instead of 60 used to take 15/36 s per jump
	 * instead of 15/60 s, so the same tuning gave a visibly slower AF;
	 * these convert the design values (settle 50 ms, decision 66 ms,
	 * dwell 200 ms - the 60 fps frame counts 3/4/3x66) into frames using
	 * the period actually measured on the pipe.
	 */
	int64_t pdPeriodNs_ = 0;	/* smoothed PD frame period */
	/*
	 * The three times a jump costs, all in milliseconds so they mean the
	 * same at 30 and at 60 fps.  The vendor's loop has none of them: it
	 * slews the lens by at most ~25 DAC towards the PD target on every
	 * frame, which is far more aggressive than a jump-settle-confirm loop
	 * can be.  Defaults are the 60 fps frame counts the loop was tuned
	 * with (3 / 4 / 3 decisions).
	 */
	double pdSettleMs_ = 50.0;	/* VCM settle after a jump */
	double pdAvgMs_ = 66.0;		/* averaging window per decision */
	double pdDwellMs_ = 200.0;	/* how long the error must persist */
	unsigned int pdSettleFrames() const;
	unsigned int pdAvgFrames() const;
	unsigned int pdConfirmFrames() const;
	unsigned int pdFramesForMs(double ms) const;
	bool pdStreaming_ = false;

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

	/*
	 * XAGA_MEDIA_DUMP=1: the media graph as libcamera sees it.  Needed to
	 * tell which subdev and pads an sv-imgo pipe of the raw ctx hangs off,
	 * since the vendor video node for PDAF is not the standalone camsv one.
	 */
	if (getenv("XAGA_MEDIA_DUMP")) {
		for (MediaEntity *e : media_->entities()) {
			LOG(Xaga, Info) << "MEDIA " << e->name();
			for (MediaPad *pad : e->pads()) {
				for (MediaLink *l : pad->links())
					LOG(Xaga, Info) << "MEDIA   "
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

	if (info_->pd) {
		MediaEntity *pdVideoEntity =
			media_->getEntityByName("mtk-cam raw-0 sv-imgo-1");
		/*
		 * The raw ctx's sv pipe is backed by a CAMSV block, and that
		 * block's own sink/source pads carry the geometry the TG is
		 * programmed from.
		 */
		/*
		 * The sv pipe is backed either by a CAMSV block or by an MRAW
		 * block; the graph link decides which one the ctx registers
		 * (used_sv vs used_mraw).  The vendor streams PD on MRAW
		 * (1a130000.mraw1), and only the MRAW path arms a buffer that
		 * belongs to a media request.  XAGA_AF_PD_SUBDEV overrides it
		 * for A/B.
		 */
		const char *subdevName = getenv("XAGA_AF_PD_SUBDEV");

		pdSubdevName_ = subdevName && *subdevName ?
				subdevName : "mtk-cam camsv-0";
		MediaEntity *pdSubdevEntity =
			media_->getEntityByName(pdSubdevName_);

		if (!pdVideoEntity || !pdSubdevEntity) {
			LOG(Xaga, Error) << "Media graph has no PD pipe entities";
			return -ENODEV;
		}

		pdVideo_ = std::make_unique<XagaVideoDevice>(pdVideoEntity);
		pdSubdev_ = std::make_unique<XagaSubdevice>(pdSubdevEntity);

		/*
		 * The CAMSV block behind the sv pipe takes its TG geometry from
		 * its own main-stream node's format (mtk_cam_sv_dev_config()
		 * reads vdev_nodes[MAIN_STREAM_OUT].active_fmt), not from the
		 * node we capture on.  Left unset it defaults to 8192x6144 and
		 * the pipe captures nothing useful.
		 */
		if (MediaEntity *e = media_->getEntityByName("mtk-cam camsv-0 main-stream"))
			pdCamVideo_ = std::make_unique<XagaVideoDevice>(e);
	}

	std::vector<V4L2Subdevice *> subdevs{ sensor_.get(), seninf_.get(),
					     raw_.get() };

	/* The PD sv pipe is backed by this CAMSV block: keep its link enabled. */
	if (pdSubdev_)
		subdevs.push_back(pdSubdev_.get());


	for (V4L2Subdevice *subdev : subdevs) {
		int ret = subdev->open();

		if (ret) {
			LOG(Xaga, Error) << "Failed to open " << subdev->deviceNode();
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
			LOG(Xaga, Error) << "No PDAF link from " << seninfName_
					 << ":6 to " << pdSubdevName_;
			return -ENODEV;
		}

		ret = link->setEnabled(true);
		if (ret) {
			LOG(Xaga, Error) << "Failed to enable the PDAF link";
			return ret;
		}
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
	/*
	 * PD-only AF owns the lens: a clicked window must not retarget the
	 * metering block, AfTrigger must not start a contrast sweep and
	 * LensPosition must not fight the PD loop.  The window stays the
	 * centre rectangle configured in configure().
	 */
	if (pdAf_)
		return;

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
		if (valid) {
			afSensorX_ = window.x;
			afSensorY_ = window.y;
			afSensorW_ = window.width;
			afSensorH_ = window.height;
		} else {
			afSensorW_ = afSensorH_ = 0;
		}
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
}

unsigned int XagaCameraData::slotOf(V4L2Request *request) const
{
	auto it = slotOf_.find(request);

	return it == slotOf_.end() ? 0 : it->second;
}

/* ------------------------------------------------------------------------- */
/* PDAF (CAMSV) pipe                                                         */
/* ------------------------------------------------------------------------- */

/*
 * The two sub-aperture planes handed to userspace.  A CAMSV line carries one
 * PD pixel per 8 sensor pixels (two per 16-pixel PD block) of one *single*
 * sub-aperture row, and the 16 lines of a block row are 8 rows x 2
 * sub-apertures: lines 0..7 are one aperture, lines 8..15 the other one of
 * the same 8 rows.  Folding the frame to 8 lines per block row puts the two
 * apertures side by side as two planes of the same geometry, one sensor pixel
 * apart (i4PosR = i4PosL - (1,0)).
 */
Size XagaCameraData::pdStreamSize() const
{
	return Size(kPdWidth, pdHeight_ / 2);
}

/*
 * The CAMSV pipe taps the sensor's PD virtual channel through SENINF pad 6.
 * Both the SENINF pad and the two CAMSV pads have to carry the PD geometry
 * before the raw node is started: mtk_cam_ctx_stream_on() programs the CAMSV
 * from those formats while it walks the ctx's graph.
 */
int XagaCameraData::setupPd()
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
		LOG(Xaga, Error) << "SENINF PD S_FMT: " << strerror(errno);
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
			LOG(Xaga, Warning) << "camsv S_FMT pad " << pad << ": "
					   << strerror(errno);
	}

	for (unsigned int pad : { kPdSvPad, kPdSvPad2 }) {
		struct v4l2_subdev_format sf = fmt;

		sf.pad = pad;
		if (raw_->rawIoctl(VIDIOC_SUBDEV_S_FMT, &sf))
			LOG(Xaga, Warning) << "raw sv S_FMT pad " << pad << ": "
					   << strerror(errno);
	}

	LOG(Xaga, Info) << "PDAF: " << kPdWidth << "x" << pdHeight_
			<< " on seninf pad " << kPdSeninfPad
			<< " and the raw ctx's sv pipe (sv-imgo-1)";
	return 0;
}

int XagaCameraData::configurePd(StreamConfiguration &main)
{
	V4L2DeviceFormat format;
	int ret;

	(void)main;

	format.fourcc = V4L2PixelFormat(V4L2_PIX_FMT_SBGGR10P);
	format.size = Size(kPdWidth, pdHeight_);

	ret = pdVideo_->setFormat(&format);
	if (ret) {
		LOG(Xaga, Error) << "PD capture S_FMT: " << strerror(-ret);
		return ret;
	}

	if (pdCamVideo_) {
		V4L2DeviceFormat camFmt;

		camFmt.fourcc = V4L2PixelFormat(V4L2_PIX_FMT_SBGGR10P);
		camFmt.size = Size(kPdWidth, pdHeight_);
		if (pdCamVideo_->setFormat(&camFmt))
			LOG(Xaga, Warning) << "CAMSV main-stream S_FMT failed";
		else
			LOG(Xaga, Info) << "PDAF CAMSV geometry: " << camFmt.size
					<< " stride " << camFmt.planes[0].bpl;
	}

	pdStride_ = format.planes[0].bpl;
	/*
	 * The driver prepends 24 bytes of frame metadata to the DMA address,
	 * so its sizeimage is the payload plus that header - allocate exactly
	 * what it reports or the DMA writes past the end of the dma-buf
	 * (CAMSV "imgo_dma_err" and a stalled stream).
	 */
	pdSize_ = format.planes[0].size;
	LOG(Xaga, Info) << "PDAF capture: " << format.size << " stride "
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
int XagaCameraData::preparePd()
{

	/*
	 * pdSize_ is exactly 24 (frame metadata prefix) + stride * height.  The
	 * DMA writes in bursts and the FBC path can append counters, so an
	 * exactly-sized dma-buf makes the last burst run past the end of the
	 * mapping and the channel reports a DMA error after a few frames.  Give
	 * the capture buffer a page of slack.
	 */
	size_t size = (pdSize_ + 4095) & ~4095UL;
	int ret;

	pdBufs_.clear();
	for (unsigned int i = 0; i < kPdBuffers; i++) {
		XagaMem mem;

		ret = xagaHeapAlloc(size, &mem, true);
		if (ret)
			return ret;
		pdBufs_.push_back(std::move(mem));
	}

	ret = pdVideo_->importBuffers(kPdBuffers);
	if (ret) {
		LOG(Xaga, Error) << "PD importBuffers: " << strerror(-ret);
		return ret;
	}

	LOG(Xaga, Info) << "PDAF pool: " << kPdBuffers << " x " << size
			<< " bytes, one per request";
	return 0;
}

int XagaCameraData::startPd()
{
	int ret = pdVideo_->streamOn();

	if (ret) {
		LOG(Xaga, Error) << "PD streamOn: " << strerror(-ret);
		return ret;
	}

	pdStreaming_ = true;
	LOG(Xaga, Info) << "PDAF pipe streaming (raw ctx sv pipe, per request)";
	return 0;
}

/* One line a second for the main path: the reference the PD loop is judged
 * against, and the only way to see the 60 -> 30 halving (or the 1-2 s stall at
 * join) without a PD stream in the log. */
void XagaCameraData::mainRateTick(int64_t stampNs)
{
	if (mainRatePrev_ && stampNs > mainRatePrev_) {
		const int64_t dt = stampNs - mainRatePrev_;

		mainDtSum_ += dt;
		mainDtN_++;
		if (!mainDtMin_ || dt < mainDtMin_)
			mainDtMin_ = dt;
		if (dt > mainDtMax_)
			mainDtMax_ = dt;
	}
	mainRatePrev_ = stampNs;

	if (mainDtN_ < 60)
		return;

	LOG(Xaga, Debug) << "XAGA-MAIN rate "
			<< 1e9 * mainDtN_ / (double)mainDtSum_ << " fps dt avg "
			<< mainDtSum_ / (double)mainDtN_ / 1e6 << " ms ["
			<< mainDtMin_ / 1e6 << "," << mainDtMax_ / 1e6
			<< "] ms" << (pdStreaming_ ? " (PD joined)" : " (PD idle)");

	mainDtSum_ = 0;
	mainDtMin_ = 0;
	mainDtMax_ = 0;
	mainDtN_ = 0;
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
void XagaCameraData::stopPd()
{
	if (!pdVideo_)
		return;

	if (pdStreaming_) {
		pdStreaming_ = false;
		pdVideo_->streamOff();
	}

	pdVideo_->releaseBuffers();
	pdBufs_.clear();
	pdQueue_.clear();

	for (auto &entry : pdMaps_) {
		const FrameBuffer::Plane &plane = entry.first->planes()[0];

		if (entry.second)
			munmap(entry.second, plane.length);
	}
	pdMaps_.clear();
}

void XagaCameraData::queuePdFrame(Request *request)
{
	FrameBuffer *l = request->findBuffer(&pdLStream_);
	FrameBuffer *r = request->findBuffer(&pdRStream_);

	if (!l || !r)
		return;

	pdQueue_.push_back({ request, { l, r } });
}

void *XagaCameraData::mapPdStream(FrameBuffer *buffer)
{
	auto it = pdMaps_.find(buffer);

	if (it != pdMaps_.end())
		return it->second;

	const FrameBuffer::Plane &plane = buffer->planes()[0];
	void *va = mmap(nullptr, plane.length, PROT_READ | PROT_WRITE,
			MAP_SHARED, plane.fd.get(), plane.offset);

	if (va == MAP_FAILED) {
		LOG(Xaga, Error) << "mmap of an L/R buffer failed: "
				 << strerror(errno);
		return nullptr;
	}

	pdMaps_[buffer] = va;
	return va;
}

/*
 * One CAMSV frame per request's L/R pair, see unpackPd(): every line is one
 * sub-aperture row at 8-pixel sampling, and the block-row's upper 8 lines are
 * the left aperture, the lower 8 the right one.
 */
void XagaCameraData::handlePdBuffer(FrameBuffer *buffer)
{
	struct timespec tsEntry = {};

	/*
	 * A buffer can still arrive while the pipe is being stopped (streamOff
	 * drains the queued ones); there is nothing to measure then.
	 */
	if (!pdStreaming_)
		return;

	clock_gettime(CLOCK_MONOTONIC, &tsEntry);

	unsigned int index = pdBufs_.size();

	for (unsigned int i = 0; i < pdBufs_.size(); i++) {
		if (pdBufs_[i].buffer.get() == buffer) {
			index = i;
			break;
		}
	}

	if (index == pdBufs_.size() || !pdBufs_[index].va) {
		LOG(Xaga, Error) << "Unrecognised PDAF buffer";
		return;
	}

	/*
	 * Unpack into the "last frame" copies first: whichever request this
	 * frame belongs to, and the one that has to fall back to it because its
	 * own PD frame was dropped, read from here.
	 */
	if (pdLastL_.size() != kPdWidth * pdHeight_) {
		pdLastL_.resize(kPdWidth * pdHeight_);
		pdLastR_.resize(kPdWidth * pdHeight_);
	}

	/*
	 * The loop ticks on every frame (its settle/confirm counts are in
	 * frames), but only needs a fresh measurement at a fraction of that
	 * rate: XAGA_AF_PD_MEAS=n measures one frame in n.  Every measurement
	 * costs a large part of a frame's budget, and frame delivery needs it.
	 */
	const bool meas = !pdMeasEvery_ || !(pdFrames_ % pdMeasEvery_);

	if (meas) {
		struct timespec a = {}, b = {};

		clock_gettime(CLOCK_MONOTONIC, &a);
		unpackPd(static_cast<const uint8_t *>(pdBufs_[index].va),
			 pdHeight_, pdLastL_.data(), pdLastR_.data());
		clock_gettime(CLOCK_MONOTONIC, &b);
		pdUnpackNs_ += (b.tv_sec - a.tv_sec) * 1000000000LL +
			       (b.tv_nsec - a.tv_nsec);
	}
	pdLastSeq_ = buffer->metadata().sequence;

	/*
	 * XAGA_AF_PD_DUMP=<prefix>: write the two planes once so the live
	 * frames can be replayed through isp/af-analysis/pd_ref.py.
	 */
	if (!pdDumped_ && pdFrames_ >= 40) {
		if (const char *prefix = getenv("XAGA_AF_PD_DUMP")) {
			const size_t bytes = (size_t)kPdWidth * (pdHeight_ / 2) *
					     sizeof(uint16_t);
			std::string path = std::string(prefix) + "_L.raw";
			int fd = ::open(path.c_str(), O_CREAT | O_WRONLY | O_TRUNC, 0644);

			if (fd >= 0) {
				(void)!::write(fd, pdLastL_.data(), bytes);
				::close(fd);
			}
			path = std::string(prefix) + "_R.raw";
			fd = ::open(path.c_str(), O_CREAT | O_WRONLY | O_TRUNC, 0644);
			if (fd >= 0) {
				(void)!::write(fd, pdLastR_.data(), bytes);
				::close(fd);
			}
			LOG(Xaga, Info) << "XAGA-PD dump " << kPdWidth << "x"
					<< pdHeight_ / 2 << " at " << prefix
					<< " pd " << pdRoi_.pd << " lag "
					<< pdRoi_.lag << " r " << pdRoi_.corr;
			pdDumped_ = true;
		}
	}

	/*
	 * XAGA_PD_RAW_DUMP=<prefix>: the undecoded CAMSV PD buffer, once, so
	 * the line interleave can be settled offline instead of guessed.  The
	 * .txt sidecar carries the geometry the decode needs.
	 */
	if (!pdRawDumped_ && pdFrames_ >= 40) {
		if (const char *prefix = getenv("XAGA_PD_RAW_DUMP")) {
			const uint8_t *src =
				static_cast<const uint8_t *>(pdBufs_[index].va);
			const size_t bytes = (size_t)pdHeight_ * pdStride_;
			std::string path = std::string(prefix) + ".raw";
			int fd = ::open(path.c_str(), O_CREAT | O_WRONLY | O_TRUNC, 0644);

			if (fd >= 0) {
				(void)!::write(fd, src, bytes);
				::close(fd);
			}
			path = std::string(prefix) + ".txt";
			FILE *f = fopen(path.c_str(), "w");

			if (f) {
				fprintf(f, "pdHeight %u\npdStride %u\npdWidth %u\n"
					"lens %d\nframes %u\n", pdHeight_,
					pdStride_, kPdWidth, af_.lensPosition(),
					pdFrames_);
				fclose(f);
			}
			LOG(Xaga, Debug) << "XAGA-PD raw dump " << pdHeight_ << "x"
					<< pdStride_ << " at " << prefix;
			pdRawDumped_ = true;
		}
	}

	{
		struct timespec t0 = {}, t1 = {}, t2 = {};

		clock_gettime(CLOCK_MONOTONIC, &t0);
		if (meas)
			updatePdPhase();
		clock_gettime(CLOCK_MONOTONIC, &t1);
		pdPhaseNs_ += (t1.tv_sec - t0.tv_sec) * 1000000000LL +
			      (t1.tv_nsec - t0.tv_nsec);
		pdAfTick();
		clock_gettime(CLOCK_MONOTONIC, &t2);
		pdTickSum_ += (t2.tv_sec - t1.tv_sec) * 1000000000LL +
			      (t2.tv_nsec - t1.tv_nsec);
	}
	if (pdLogEvery_ && !(pdFrames_ % pdLogEvery_)) {
		char line[224];

		if (pdSlope_ != 0.0 && pdWin_.n && pdPhaseN_) {
			/*
			 * The focus signal: disparity to DAC.  The sign of the
			 * slope carries the direction (far vs close), the
			 * magnitude the distance, see pd_fit_cal.py.
			 */
			double dac = af_.lensPosition() -
				     pdSlope_ * (pdWin_.disparity - pdRef_);

			snprintf(line, sizeof(line),
				 "XAGA-PD phase %+.3f px corr %+.3f sharp %.1f n %u "
				 "win %+.3f corr %+.3f n %u dac %.0f cur %d seq %u",
				 pdPhase_, pdPhaseCorr_, pdSharp_, pdPhaseN_,
				 pdWin_.disparity, pdWin_.corr, pdWin_.n, dac,
				 af_.lensPosition(), pdLastSeq_);
		} else {
			snprintf(line, sizeof(line),
				 "XAGA-PD phase %+.3f px corr %+.3f sharp %.1f n %u "
				 "win %+.3f corr %+.3f n %u seq %u",
				 pdPhase_, pdPhaseCorr_, pdSharp_, pdPhaseN_,
				 pdWin_.disparity, pdWin_.corr, pdWin_.n,
				 pdLastSeq_);
		}
		LOG(Xaga, Debug) << line;

		/*
		 * The same periodic trace for the reference estimator, so a lens
		 * ramp with the PD loop disabled (XAGA_AF_FIXED) still shows
		 * pd against the lens position.
		 */
		if (pdRefEn_ && pdRoi_.nroi) {
			snprintf(line, sizeof(line),
				 "XAGA-PD ref pd %+.3f px lag %+.3f r %+.3f "
				 "roi %u box %u,%u,%u,%u spread [%+.3f,%+.3f] cur %d seq %u",
				 pdRoi_.pd, pdRoi_.lag, pdRoi_.corr, pdRoi_.nroi,
				 pdRoiBox_[0], pdRoiBox_[1], pdRoiBox_[2], pdRoiBox_[3],
				 pdRoi_.pdMin, pdRoi_.pdMax, af_.lensPosition(),
				 pdLastSeq_);
			LOG(Xaga, Debug) << line;
		}
	}
	pdFrames_++;

	if (!pdQueue_.empty()) {
		Request *request = pdQueue_.front().first;

		completePdPair(request, false);
	} else {
		/* The normal single-stream case: nobody asked for L/R. */
		pdNoReq_++;
	}


	/*
	 * Once a second: the CAMSV channel's own period (from the hardware
	 * stamps, so a dropped frame shows up as a 2x/3x dt), how long this
	 * process holds each buffer, and what the AF tick costs.  A loop that
	 * cannot keep up with the channel shows up as dt ~= n * work.
	 */
	{
		struct timespec tsExit = {};

		clock_gettime(CLOCK_MONOTONIC, &tsExit);
		/*
		 * Local clock, not metadata().timestamp: on the sv-imgo pipe the
		 * driver leaves the vb2 timestamp at 0/duplicate, which made this
		 * line report 3-25 fps for a stream the sequence numbers show at
		 * a steady 60.  What matters here is how fast this process gets
		 * the buffers.
		 */
		const int64_t stamp = tsExit.tv_sec * 1000000000LL +
				      tsExit.tv_nsec;

		pdWorkSum_ += (tsExit.tv_sec - tsEntry.tv_sec) * 1000000000LL +
			      (tsExit.tv_nsec - tsEntry.tv_nsec);

		if (pdStampPrev_ && stamp > pdStampPrev_) {
			const int64_t dt = stamp - pdStampPrev_;

			pdPeriodNs_ = pdPeriodNs_ ? (pdPeriodNs_ * 15 + dt) / 16
						  : dt;


			pdStampSum_ += dt;
			pdStampN_++;
			if (!pdStampMin_ || dt < pdStampMin_)
				pdStampMin_ = dt;
			if (dt > pdStampMax_)
				pdStampMax_ = dt;
		}
		pdStampPrev_ = stamp;

		if (pdStampN_ >= 30) {
			char path[96], freq[24] = "?";
			int cpu = sched_getcpu();
			int fd;

			snprintf(path, sizeof(path),
				 "/sys/devices/system/cpu/cpu%d/cpufreq/scaling_cur_freq",
				 cpu < 0 ? 0 : cpu);
			fd = ::open(path, O_RDONLY);
			if (fd >= 0) {
				ssize_t r = ::read(fd, freq, sizeof(freq) - 1);

				if (r > 0) {
					freq[r] = '\0';
					freq[strcspn(freq, "\n")] = '\0';
				} else {
					strcpy(freq, "?");
				}
				::close(fd);
			}

			const double winS = pdStampSum_ / 1e9;
			const double mainFps = winS > 0.2 ?
				(statsFrames_ - pdMainBase_) / winS : 0.0;

			pdMainBase_ = statsFrames_;
			LOG(Xaga, Debug) << "XAGA-PD rate "
					<< 1e9 * pdStampN_ / (double)pdStampSum_
					<< " fps dt avg "
					<< pdStampSum_ / (double)pdStampN_ / 1e6
					<< " ms [" << pdStampMin_ / 1e6 << ","
					<< pdStampMax_ / 1e6 << "] work "
					<< pdWorkSum_ / (double)pdStampN_ / 1e6
					<< " ms unpack "
					<< pdUnpackNs_ / (double)pdStampN_ / 1e6
					<< " phase "
					<< pdPhaseNs_ / (double)pdStampN_ / 1e6
					<< " ms af "
					<< pdTickSum_ / (double)pdStampN_ / 1e6
					<< " ms no-req " << pdNoReq_
					<< " main " << mainFps << " fps"
					<< " cpu " << cpu
					<< " @ " << freq << " kHz";

			pdStampSum_ = 0;
			pdStampMin_ = 0;
			pdStampMax_ = 0;
			pdStampN_ = 0;
			pdWorkSum_ = 0;
			pdTickSum_ = 0;
			pdUnpackNs_ = 0;
			pdPhaseNs_ = 0;
			pdNoReq_ = 0;
		}
	}
}

/*
 * Fill and complete the L/R buffers of one request from the most recent PD
 * frame.  Returns true when the pair was still pending (i.e. this call
 * completed it).
 *
 * A request's L/R buffers must be completed even when no CAMSV frame arrives
 * for it: libcamera only re-queues a request's buffers once *all* of them are
 * done, so a single missing PD completion drains the application's queue and
 * deadlocks the session (the raw pipe keeps running from stale composed CQ
 * entries while nothing is delivered).
 */
bool XagaCameraData::completePdPair(Request *request, bool useLast)
{
	auto it = std::find_if(pdQueue_.begin(), pdQueue_.end(),
			       [request](const std::pair<Request *, std::array<FrameBuffer *, 2>> &e) {
				       return e.first == request;
			       });

	if (it == pdQueue_.end())
		return false;

	std::array<FrameBuffer *, 2> buffers = it->second;
	pdQueue_.erase(it);

	for (unsigned int i = 0; i < 2; i++) {
		uint8_t *dst = static_cast<uint8_t *>(mapPdStream(buffers[i]));
		const std::vector<uint8_t> &src = i ? pdLastR_ : pdLastL_;

		if (!dst)
			continue;

		if (src.size() == static_cast<size_t>(kPdWidth) * pdHeight_)
			memcpy(dst, src.data(), src.size());
		else if (!useLast)
			memset(dst, 0, static_cast<size_t>(kPdWidth) * pdHeight_);

		buffers[i]->_d()->metadata().planes()[0].bytesused =
			kPdWidth * pdHeight_;
		buffers[i]->_d()->metadata().sequence = pdLastSeq_;
	}

	bool done = pipe()->completeBuffer(request, buffers[0]);
	done = pipe()->completeBuffer(request, buffers[1]) || done;
	if (done)
		pipe()->completeRequest(request);

	return true;
}

/*
 * Split one CAMSV PD frame into its two sub-aperture planes.
 *
 * A line holds kPdWidth RAW10 values = one PD pixel per 8 sensor pixels (two
 * per 16-pixel PD block) of one sub-aperture row.  The 16 lines of a PD block
 * row are 8 sensor rows x 2 sub-apertures: lines 0..7 carry one aperture,
 * lines 8..15 the other one of the same 8 rows (measured on live captures: the
 * two groups are 1 sensor pixel apart, i.e. i4PosL vs i4PosR, and correlate at
 * 0.99).  So folding every block row onto 8 rows yields the L/R pair planes.
 */
void XagaCameraData::unpackPd(const uint8_t *src, unsigned int height,
			      uint8_t *l, uint8_t *r)
{
	for (unsigned int y = 0; y < height; y++) {
		const uint8_t *line = src + y * pdStride_;
		/*
		 * The two sub-apertures are interleaved line by line inside a
		 * block row's 16 PD lines: even lines are the left aperture,
		 * odd lines the right one (measured on the device, see
		 * isp/af-analysis/pd-line-grouping.md - splitting the halves
		 * 0-7 / 8-15 instead leaves the planes the same image 4 rows
		 * apart and the disparity does not follow the lens at all).
		 */
		unsigned int slot = y & 15;
		unsigned int row = (y >> 4) * 8 + (slot >> 1);
		uint8_t *plane = (slot & 1) ? r : l;
		uint16_t *out = reinterpret_cast<uint16_t *>(plane +
				(size_t)row * kPdWidth * sizeof(uint16_t));

		for (unsigned int x = 0; x < kPdWidth; x += 4) {
			unsigned int b0 = line[0], b1 = line[1], b2 = line[2];
			unsigned int b3 = line[3], b4 = line[4];

			out[x + 0] = (b0 << 2) | (b4 & 3);
			out[x + 1] = (b1 << 2) | ((b4 >> 2) & 3);
			out[x + 2] = (b2 << 2) | ((b4 >> 4) & 3);
			out[x + 3] = (b3 << 2) | ((b4 >> 6) & 3);
			line += 5;
		}
	}
}

/*
 * Signed sub-aperture disparity in sensor pixels.
 *
 * Consecutive PD samples along a line are 8 sensor pixels apart, so with
 * R = L(x - s/8) the pair satisfies R - L = -(s/8) dL/di and a least squares
 * fit of R - L against the central difference of L gives s.  s = +1.0 px is
 * the structural offset of the two sampling grids (i4PosR = i4PosL - 1); a
 * defocused image moves it away from that, in opposite directions on either
 * side of focus.
 *
 * Both planes are low-passed along x before the fit (two [1 2 1] passes):
 * PD samples are 8 px apart, so scene detail finer than 16 px aliases on that
 * grid and folds the gradient model - the filter keeps the disparity in the
 * range where the linear model holds.  Masked samples keep clipped highlights
 * and the black level from biasing the fit.
 */
/*
 * Pixel noise variance of the PD planes, from the second difference of the
 * *unsmoothed* samples: for a locally smooth signal (x[i+1] - 2x[i] + x[i-1])
 * is ~0, so its median square / 6 is the noise variance (median used so scene
 * edges do not dominate).  Subsampled: a few thousand samples are plenty.
 */
static double pdNoiseVariance(const uint16_t *plane, unsigned int rows)
{
	std::vector<float> v;

	v.reserve(8192);
	for (unsigned int y = 0; y < rows; y += 4) {
		const uint16_t *p = plane + (size_t)y * kPdWidth;

		for (unsigned int x = 1; x + 1 < kPdWidth; x += 8)
			v.push_back(static_cast<float>(static_cast<int>(p[x + 1]) -
						       2 * static_cast<int>(p[x]) +
						       static_cast<int>(p[x - 1])));
	}

	if (v.empty())
		return 0.0;

	std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
	double med = v[v.size() / 2];

	return med * med / 6.0;
}

/*
 * The disparity fit is an errors-in-variables problem: pixel noise inflates
 * sum(G^2) but not sum(d*G), which scales the estimate down (the classic
 * attenuation bias - it made the same lens read +2.9 px in a bright frame and
 * +1.7 px in a darker one).  Removing n * k * sigma^2 from the denominator
 * undoes it; k was measured on captured frames by injecting noise of known
 * variance (see af-stats-and-pdaf.md 11).
 */
constexpr double kPdNoiseCoef = 0.181;

static void pdSmoothRow(const uint16_t *in, float *out, unsigned int n)
{
	float a[2][kPdWidth];

	for (unsigned int i = 0; i < n; i++)
		a[0][i] = in[i];

	for (unsigned int pass = 0; pass < 2; pass++) {
		const float *src = a[pass & 1];
		float *dst = a[(pass + 1) & 1];

		for (unsigned int i = 0; i < n; i++) {
			float l = i ? src[i - 1] : src[0];
			float r = i + 1 < n ? src[i + 1] : src[n - 1];

			dst[i] = (l + 2.0f * src[i] + r) * 0.25f;
		}
	}

	memcpy(out, a[0], n * sizeof(float));
}

XagaCameraData::PdEstimate
XagaCameraData::estimatePd(unsigned int x0, unsigned int y0, unsigned int x1,
			   unsigned int y1, unsigned int rowStep) const
{
	PdEstimate e;
	const unsigned int rows = pdHeight_ / 2;
	const uint16_t *lp = reinterpret_cast<const uint16_t *>(pdLastL_.data());
	const uint16_t *rp = reinterpret_cast<const uint16_t *>(pdLastR_.data());
	double num = 0.0, den = 0.0;
	double sl = 0.0, sr = 0.0, sll = 0.0, srr = 0.0, slr = 0.0;
	float rowL[kPdWidth], rowR[kPdWidth];
	unsigned int c0, c1, r0, r1;

	if (!rows || pdLastL_.empty() || pdLastR_.empty())
		return e;

	/*
	 * Sensor x -> PD column (8 px per sample), sensor y -> block row
	 * (16 px, 8 sampled rows per block).  Windows are rounded outwards so
	 * a partial block is still used.
	 */
	c0 = std::clamp(x0 / 8, 0u, kPdWidth - 2);
	c1 = std::clamp((x1 + 7) / 8, c0 + 2, kPdWidth - 1);
	r0 = std::min((y0 / 16) * 8, rows - 1);
	r1 = std::min(((y1 + 15) / 16) * 8 + 8, rows);
	if (r1 <= r0 || c1 <= c0 + 1)
		return e;

	for (unsigned int y = r0; y < r1; y += rowStep) {
		const uint16_t *l = lp + (size_t)y * kPdWidth;
		const uint16_t *r = rp + (size_t)y * kPdWidth;

		pdSmoothRow(l, rowL, kPdWidth);
		pdSmoothRow(r, rowR, kPdWidth);

		for (unsigned int x = c0 + 1; x + 1 < c1; x++) {
			float lv = rowL[x], rv = rowR[x];
			double g, d;

			if (lv <= 64 || lv >= 1016 || rv <= 64 || rv >= 1016)
				continue;

			g = (rowL[x + 1] - rowL[x - 1]) * 0.5;
			d = rv - lv;
			num += d * g;
			den += g * g;
			sl += lv;
			sr += rv;
			sll += (double)lv * lv;
			srr += (double)rv * rv;
			slr += (double)lv * rv;
			e.n++;
		}
	}

	if (!e.n || den <= 0.0)
		return e;

	e.sharp = den / e.n;

	double sigma2 = (pdNoiseVariance(lp, rows) + pdNoiseVariance(rp, rows)) * 0.5;
	double denCorr = den - e.n * kPdNoiseCoef * sigma2;

	/*
	 * When noise dominates there is nothing left to measure: report it as
	 * "no measurement" instead of a shrunk, misleading number.
	 */
	if (denCorr < 0.25 * den) {
		e.n = 0;
		return e;
	}

	e.disparity = -8.0 * num / denCorr;

	double vl = e.n * sll - sl * sl;
	double vr = e.n * srr - sr * sr;

	e.corr = (vl > 0.0 && vr > 0.0) ?
		(e.n * slr - sl * sr) / std::sqrt(vl * vr) : 0.0;
	return e;
}

/*
 * The 8 aperture lines of a block row each sample two x positions 8 px apart,
 * and the x phase cycles with the line: the EEPROM pair positions 2*j / 2*j+1
 * give (1,9), (3,11), (7,15), (5,13) for lines 0..3 and again for 4..7.  On
 * the 2-px PD grid those are the x indices below.
 */
static const unsigned int kPdXPhase[8][2] = {
	{ 0, 4 }, { 1, 5 }, { 3, 7 }, { 2, 6 },
	{ 0, 4 }, { 1, 5 }, { 3, 7 }, { 2, 6 },
};

/* Linear interpolation of v[0..n-1] at a fractional position. */
static double pdLerp(const float *v, unsigned int n, double pos)
{
	if (pos <= 0.0)
		return v[0];
	if (pos >= static_cast<double>(n - 1))
		return v[n - 1];

	unsigned int i = static_cast<unsigned int>(pos);
	double f = pos - i;

	return v[i] * (1.0 - f) + v[i + 1] * f;
}

/*
 * Sub-pixel peak of the normalised cross-correlation of two 1-D profiles, in
 * 2-px slots.  b is evaluated at a + pairOffset (the structural R = L + (1,0)
 * offset), the search covers +-maxLag slots of a x-ups interpolated grid and
 * the peak is refined with the same 3-point parabola the vendor uses.
 */
static double pdNccLag(const std::vector<float> &a0,
		       const std::vector<float> &b0, double pairOffset,
		       double *rOut)
{
	const unsigned int n = a0.size();
	const unsigned int m = (n - 1) * kPdRefUps + 1;
	const int lim = kPdRefMaxLag * kPdRefUps;
	std::vector<float> a(m), b(m);
	double ma = 0.0, mb = 0.0;

	for (unsigned int i = 0; i < m; i++) {
		double pos = static_cast<double>(i) / kPdRefUps;

		a[i] = pdLerp(a0.data(), n, pos);
		b[i] = pdLerp(b0.data(), n, pos + pairOffset);
		ma += a[i];
		mb += b[i];
	}
	ma /= m;
	mb /= m;
	for (unsigned int i = 0; i < m; i++) {
		a[i] -= ma;
		b[i] -= mb;
	}

	std::vector<double> curve(2 * lim + 1, 0.0);
	double best = -2.0;
	int bestK = 0;

	for (int k = -lim; k <= lim; k++) {
		unsigned int ia = k > 0 ? k : 0;
		unsigned int ib = k < 0 ? -k : 0;
		unsigned int cnt = m - (k > 0 ? k : -k);
		double saa = 0.0, sbb = 0.0, sab = 0.0;

		for (unsigned int i = 0; i < cnt; i++) {
			double x = a[ia + i], y = b[ib + i];

			saa += x * x;
			sbb += y * y;
			sab += x * y;
		}

		double r = (saa > 0.0 && sbb > 0.0) ? sab / std::sqrt(saa * sbb) : 0.0;

		curve[k + lim] = r;
		if (r > best) {
			best = r;
			bestK = k;
		}
	}

	double d = 0.0;

	if (bestK > -lim && bestK < lim) {
		double lo = curve[bestK + lim - 1], mid = curve[bestK + lim];
		double hi = curve[bestK + lim + 1];
		double den = lo - 2.0 * mid + hi;

		if (den != 0.0)
			d = 0.5 * (lo - hi) / den;
	}
	if (rOut)
		*rOut = best;

	return (bestK + d) / kPdRefUps;
}

/* Divide a profile by its local mean: the aperture envelope carries no phase,
 * and the contrast-normalised correlation is what tracks the vendor's
 * confidence (Spearman 0.82 on the golden set). */
static void pdFlatField(std::vector<float> &v)
{
	const unsigned int n = v.size();
	const unsigned int k = std::min<unsigned int>(kPdRefFlatWin, n / 2);

	if (k < 2)
		return;

	std::vector<float> sm(n);

	for (unsigned int i = 0; i < n; i++) {
		unsigned int lo = i >= k / 2 ? i - k / 2 : 0;
		unsigned int hi = std::min(n, lo + k);
		double s = 0.0;

		for (unsigned int j = lo; j < hi; j++)
			s += v[j];
		sm[i] = s / (hi - lo);
	}
	for (unsigned int i = 0; i < n; i++)
		v[i] /= std::max(std::fabs(sm[i]), 1.0f);
}

/*
 * One sub-ROI: scatter its 16 pair positions per block onto the 2-px grid,
 * integrate vertically, correlate.  Returns the peak lag in slots and the
 * contrast-normalised correlation of the same pair of profiles.
 */
void XagaCameraData::pdRefRoi(const uint16_t *pl, const uint16_t *pr,
			      unsigned int bx0, unsigned int by0,
			      unsigned int bw, unsigned int bh, double *lag,
			      double *corr, unsigned int *samples) const
{
	const unsigned int n = bw * 8;
	std::vector<float> la(n, 0.0f), ra(n, 0.0f);

	for (unsigned int j = 0; j < 8; j++) {
		for (unsigned int i = 0; i < 2; i++) {
			const unsigned int slot = kPdXPhase[j][i];

			for (unsigned int r = 0; r < bh; r++) {
				const size_t off = (size_t)((by0 + r) * 8 + j) * kPdWidth +
						   bx0 * 2 + i;
				const uint16_t *l = pl + off;
				const uint16_t *rr = pr + off;

				for (unsigned int b = 0; b < bw; b++) {
					la[b * 8 + slot] += l[b * 2];
					ra[b * 8 + slot] += rr[b * 2];
				}
			}
		}
	}

	std::vector<float> lf(la), rf(ra);

	pdFlatField(lf);
	pdFlatField(rf);
	double r = 0.0;

	*lag = pdNccLag(la, ra, kPdRefPairOffset, nullptr);
	(void)pdNccLag(lf, rf, kPdRefPairOffset, &r);
	*corr = r;
	*samples = bw * bh * 16;
}

/*
 * Per-ROI PD measurement over the AF window, split into the same 3x3 sub-ROI
 * grid the vendor uses.  The median is the estimate; the spread is reported so
 * the field logs say whether the ROI scatter is stable.
 */
XagaCameraData::PdRef XagaCameraData::estimatePdRef() const
{
	PdRef out;

	/*
	 * Everything derives from the plane height: 2592 PD lines in 1440p60
	 * give 162 block rows and 1296 plane rows, the full 4:3 mode 217/1736.
	 */
	const unsigned int planeRows = pdHeight_ / 2;
	const unsigned int blkNumX = kPdWidth / 2;
	const unsigned int blkNumY = planeRows / 8;

	/* pdLastL_ is a byte vector holding kPdWidth u16 per plane row. */
	const size_t need = (size_t)kPdWidth * planeRows * sizeof(uint16_t);

	if (!planeRows || pdLastL_.size() < need ||
	    pdLastR_.size() < need)
		return out;

	const uint16_t *pl = reinterpret_cast<const uint16_t *>(pdLastL_.data());
	const uint16_t *pr = reinterpret_cast<const uint16_t *>(pdLastR_.data());

	/*
	 * ROI: the centre pdAfWinPct_ window, in block coordinates.
	 *
	 * Deriving it in block space (rather than from the AF window in sensor
	 * px) is deliberate: the PD plane covers the mode's readout height (2592
	 * lines = 162 block rows in 1440p60) while the AF window is expressed
	 * in the full 3472-line array, and the crop between the two is not
	 * modelled here.  A centred percentage window is invariant to that
	 * crop, which is why it is the one assumption this port needs.
	 */
	unsigned int bw = blkNumX * pdAfWinPct_ / 100;
	unsigned int bh = blkNumY * pdAfWinPct_ / 100;

	bw = std::clamp(bw, 6u, blkNumX);
	bh = std::clamp(bh, 6u, blkNumY);

	unsigned int bx0 = (blkNumX - bw) / 2;
	unsigned int by0 = (blkNumY - bh) / 2;

	pdRoiBox_[0] = bx0;
	pdRoiBox_[1] = by0;
	pdRoiBox_[2] = bw;
	pdRoiBox_[3] = bh;

	std::vector<double> pds, lags, rs;
	const unsigned int sw = std::max(2u, bw / 3);
	const unsigned int sh = std::max(2u, bh / 3);

	for (unsigned int ry = 0; ry < 3; ry++) {
		for (unsigned int rx = 0; rx < 3; rx++) {
			unsigned int sx = bx0 + rx * sw;
			unsigned int sy = by0 + ry * sh;
			double lag = 0.0, r = 0.0;
			unsigned int samples = 0;

			if (sx + sw > blkNumX || sy + sh > blkNumY)
				continue;

			pdRefRoi(pl, pr, sx, sy, sw, sh, &lag, &r, &samples);
			if (!samples || r < 0.1)
				continue;

			lags.push_back(lag);
			rs.push_back(r);
			pds.push_back(kPdRefSlope * lag + kPdRefBias);
		}
	}

	if (pds.empty())
		return out;

	auto median = [](std::vector<double> &v) {
		std::sort(v.begin(), v.end());
		return v[v.size() / 2];
	};

	out.pdMin = *std::min_element(pds.begin(), pds.end());
	out.pdMax = *std::max_element(pds.begin(), pds.end());
	out.pd = median(pds);
	out.lag = median(lags);
	out.corr = median(rs);
	out.nroi = pds.size();

	return out;
}

/*
 * XAGA_AF_PD_REF recovery.  Called for every frame the loop cannot act on:
 * clamp < 0 means the target was pressed against pdAfLo_, > 0 against pdAfHi_,
 * 0 that there was no usable measurement at all.  After pdRefStuck_ such frames
 * in a row, and only if the last decision was pressed against a limit, move to
 * the middle of the AF range so the estimator gets a scene it can correlate
 * again; at a limit the lens can sit in a defocused state where the apertures
 * never decorrelate back (field: r 0.33 for 5 s at lens 821).  The reference
 * and the armed state are deliberately left alone.
 */
bool XagaCameraData::pdRefStuckTick(int clamp)
{
	if (!pdRefEn_)
		return false;

	/*
	 * Off by default: the disparity is an absolute distance here, so a
	 * defocused frame is the subject being out of the lens range, not a
	 * reason to throw the lens across the whole travel.  In the field this
	 * fired on ordinary subjects closer than the lens can focus, where PD
	 * is right and a contrast sweep can only make the picture worse for
	 * as long as the sweep runs.  XAGA_AF_PD_SWEEP=1 re-enables it for the
	 * pathological case it was written for (a blind loop - r under the
	 * gate - pinned against a limit and unable to act; the field freeze at
	 * 821 had r 0.33).
	 */
	{
		static const bool sweepEn = getenv("XAGA_AF_PD_SWEEP");

		if (!sweepEn)
			return false;
	}

	if (clamp)
		pdRefLastClamp_ = clamp;
	if (++pdRefStuckN_ < pdRefStuck_)
		return false;

	if (!pdRefLastClamp_) {
		pdRefStuckN_ = 0;
		return false;
	}

	/* Never fight the contrast engine while it is sweeping. */
	if (af_.state() == XagaAf::Scanning) {
		pdRefStuckN_ = 0;
		return false;
	}

	const unsigned int frames = pdRefStuckN_;

	pdRefStuckN_ = 0;
	pdRefLastClamp_ = 0;

	/*
	 * First choice: one contrast sweep.  Where the lens is stuck the PD
	 * estimator is blind (that is why it is stuck), while the contrast
	 * engine still has the scene.  It parks the lens on its own peak and
	 * the PD loop resumes from there with the constant reference; the
	 * sweep owns the lens while it runs (see the Scanning guard above).
	 * If that did not help and we stall again, fall back to the mid-range
	 * move so the lens at least leaves the limit.
	 */
	if (!pdRefSwept_) {
		pdRefSwept_ = true;
		LOG(Xaga, Info) << "XAGA-AF-PD-REF stuck: contrast sweep after "
				<< frames << " frames at " << af_.lensPosition()
				<< " (pd " << pdRoi_.pd << " r " << pdRoi_.corr
				<< " ref " << pdJumpRef_ << ")";
		af_.trigger();
		return true;
	}

	const int mid = (pdAfLo_ + pdAfHi_) / 2;

	pdRefSwept_ = false;
	LOG(Xaga, Info) << "XAGA-AF-PD-REF stuck: recovery to " << mid
			<< " after " << frames << " frames at "
			<< af_.lensPosition() << " (pd " << pdRoi_.pd << " r "
			<< pdRoi_.corr << " ref " << pdJumpRef_ << ", sweep did"
			<< " not help)";
	pdApplyLens(mid, "stuck recovery");
	pdJumpHold_ = pdAfSettle_;

	return true;
}

void XagaCameraData::updatePdPhase()
{
	static const bool lsqTrace = getenv("XAGA_PD_LSQ_TRACE");

	/*
	 * The LSQ estimator only feeds the A/B trace; the loop reads the
	 * per-ROI NCC estimate.  Its two scans (the whole plane, then the
	 * centre window) are a third of the per-frame budget, so they run only
	 * when the A/B is asked for: XAGA_PD_LSQ_TRACE=1.
	 */
	if (!pdRefEn_ || lsqTrace) {
		PdEstimate all = estimatePd(0, 0, sensorSize_.width,
					    sensorSize_.height, 2);

		pdPhase_ = all.disparity;
		pdPhaseCorr_ = all.corr;
		pdSharp_ = all.sharp;
		pdPhaseN_ = all.n;

		if (afSensorW_ && afSensorH_)
			pdWin_ = estimatePd(afSensorX_, afSensorY_,
					    afSensorX_ + afSensorW_,
					    afSensorY_ + afSensorH_, 1);
		else
			pdWin_ = all;
	} else {
		pdPhase_ = 0.0;
		pdPhaseCorr_ = 0.0;
		pdSharp_ = 0.0;
		pdPhaseN_ = 0;
		pdWin_ = PdEstimate();
		pdLsqSkip_++;
	}

	if (pdRefEn_)
		pdRoi_ = estimatePdRef();
}

/*
 * PD-only autofocus.
 *
 * The centre window's disparity is the only focus signal; contrast
 * statistics are not read and the application cannot retarget the window.
 * On this module disp(lens) has its maximum at the contrast peak (measured
 * on the live sensor, af-stats-and-pdaf.md 10.4), so the scan maximises it:
 * a coarse pass over 430..821, a fine pass around the winner, then tracking
 * that keeps the peak.  A drop of the disparity to < pdAfTrig_ * best for
 * three frames means the scene or the distance changed: rescan.
 */
void XagaCameraData::pdApplyLens(int dac, const char *what)
{
	if (pdDry_) {
		LOG(Xaga, Info) << "XAGA-AF-PD dry: would set lens " << dac
				<< " (" << what << "), staying at "
				<< af_.lensPosition();
		return;
	}
	af_.setManualLens(dac);
}

/*
 * PD jump mode: measure the disparity error against the reference latched
 * at the last in-focus lens, and move the lens by -k*err in one step.  k
 * starts from the EEPROM prior (~250 DAC/px) and is refined from the result
 * of every jump, so the second step already lands close.
 */
/* Frames needed to cover `ms` at the period this pipe actually delivers. */
unsigned int XagaCameraData::pdFramesForMs(double ms) const
{
	if (!pdPeriodNs_)
		return 1;

	const double frames = ms * 1e6 / (double)pdPeriodNs_;

	return std::clamp(static_cast<unsigned int>(std::lround(frames)), 1u,
			  60u);
}

unsigned int XagaCameraData::pdSettleFrames() const
{
	return pdFramesForMs(pdSettleMs_);	/* 3 frames at 60 fps */
}

unsigned int XagaCameraData::pdAvgFrames() const
{
	/* Never below 2: the two sub-apertures alternate frame to frame. */
	return std::max(2u, pdFramesForMs(pdAvgMs_));	/* 4 at 60 fps */
}

/*
 * pdJumpBad_ counts averaged *decisions*, not frames, so this is the number of
 * consecutive out-of-band decisions that make up the 200 ms dwell (3 at
 * 60 fps, 2 at 30 fps).
 */
unsigned int XagaCameraData::pdConfirmFrames() const
{
	if (!pdPeriodNs_)
		return 3;

	const double decisionMs = pdAvgFrames() * (double)pdPeriodNs_ / 1e6;

	return std::clamp(static_cast<unsigned int>(
			  std::lround(pdDwellMs_ / decisionMs)), 1u, 20u);
}

void XagaCameraData::pdJumpTick()
{
	/*
	 * XAGA_AF_PD_REF=1: the per-ROI NCC estimator replaces the global LSQ
	 * window fit for the whole loop; the gain becomes the EEPROM slope
	 * constant instead of the self-refining one, and the gate is the
	 * contrast-normalised correlation of that estimator.
	 */
	const double disp = pdRefEn_ ? pdRoi_.pd : pdWin_.disparity;
	const double corr = pdRefEn_ ? pdRoi_.corr : pdWin_.corr;
	const unsigned int n = pdRefEn_ ? pdRoi_.nroi : pdWin_.n;
	const double gain = pdRefEn_ ? pdRefK_ : pdJumpK_;
	const bool ok = pdRefEn_ ? (n > 0 && (pdRefAlways_ ||
					      corr >= pdRefMinR_))
				 : (pdJumpRaw_ ? n > 0
					       : (n >= pdAfMinN_ &&
						  corr >= pdAfMinCorr_));

	/*
	 * One trace line per PD frame in dry mode: the A/B needs the raw
	 * measurement even when the loop decides to sit still.
	 */
	if (pdRefEn_ && pdDry_ && n)
		LOG(Xaga, Debug) << "XAGA-AF-PD-REF meas: pd " << pdRoi_.pd
				<< " lag " << pdRoi_.lag << " r " << pdRoi_.corr
				<< " roi " << pdRoi_.nroi << " spread ["
				<< pdRoi_.pdMin << "," << pdRoi_.pdMax << "]"
				<< " ref " << pdJumpRef_ << " armed "
				<< pdJumpArmed_ << " K " << gain << " cur "
				<< af_.lensPosition();

	if (!pdJumpArmed_) {
		if (pdJumpRefFixed_) {
			pdJumpRef_ = pdJumpRefVal_;
			pdJumpArmed_ = true;
			pdJumpIters_ = 0;
			pdJumpCount_ = 0;
			pdJumpBad_ = 0;
			pdJumpHold_ = 0;
			LOG(Xaga, Info) << "XAGA-AF-PD fixed disp_ref "
					<< pdJumpRef_ << " (XAGA_AF_PD_REFVAL)"
					<< ", lens " << af_.lensPosition()
					<< ", k " << pdJumpK_;
			return;
		}
		/*
		 * REF mode: pd is absolute, so the reference is the module
		 * constant kPdRefFocus, never the live measurement - arming with
		 * the live value right after a contrast sweep latched -0.81 in
		 * the field (the lens was still moving at extreme close focus)
		 * and the loop then chased a target it could not reach.  Arm on
		 * the first frame with a measurement; no contrast lock needed,
		 * because the contrast engine is idled in this mode.
		 */
		if (pdRefEn_) {
			if (!n)
				return;

			pdJumpRef_ = kPdRefFocus;
			pdJumpArmed_ = true;
			pdJumpIters_ = 0;
			pdJumpCount_ = 0;
			pdJumpBad_ = 0;
			pdJumpHold_ = 0;
			pdRefStuckN_ = 0;
			pdRefSwept_ = false;
			if (pdRefAlways_)
				LOG(Xaga, Info) << "XAGA-AF-PD-REF always:"
						<< " jumping on every frame";
			LOG(Xaga, Info) << "XAGA-AF-PD-REF armed: ref "
					<< pdJumpRef_ << " (kPdRefFocus, constant)"
					<< " pd " << pdRoi_.pd << " r "
					<< pdRoi_.corr << " lens "
					<< af_.lensPosition() << " k " << gain;
			return;
		}

		/* Dry mode has no contrast lock to wait for: arm on the first
		 * frame and treat wherever the lens sits as the reference. */
		if (pdDry_) {
			if (!n)
				return;
		} else if (af_.state() != 2 /* XagaAf::Focused */ || !ok) {
			return;
		}

		pdJumpRef_ = disp;
		pdJumpArmed_ = true;
		pdJumpIters_ = 0;
		pdJumpCount_ = 0;
		pdJumpBad_ = 0;
		pdJumpHold_ = 0;
		LOG(Xaga, Info) << "XAGA-AF-PD jump armed: disp_ref "
				<< pdJumpRef_ << " lens " << af_.lensPosition()
				<< " k " << gain
				<< (pdRefEn_ ? " (per-ROI NCC)" : " (window LSQ)");

		/* XAGA_AF_PD_TEST: falsify the focus to watch it recover. */
		if (pdJumpTest_) {
			int dac = std::clamp(af_.lensPosition() + pdJumpTest_, 0, 1023);

			LOG(Xaga, Info) << "XAGA-AF-PD test defocus -> lens " << dac;
			pdApplyLens(dac, "test defocus");
			pdJumpHold_ = pdAfSettle_;
		}
		return;
	}

	if (pdJumpHold_) {
		pdJumpHold_--;
		if (!pdJumpHold_) {
			pdAfSum_ = 0.0;
			pdAfAvgCount_ = 0;
		}
		return;
	}
	/*
	 * A large error is believable even when the correlation is poor:
	 * correlation drops exactly when the lens is far out of focus, i.e.
	 * when the loop most needs to move.  Gating on 0.85 there is what left
	 * the lens parked at 430 in the 13:50 log (win corr 0.78); on the
	 * reference path a hard r >= 0.8 is what froze it at 821 (r 0.33 while
	 * pd asked for 401).  Accept a large error on a loose correlation, and
	 * count the frames where even that fails so the stuck detector can
	 * rescue the lens.
	 */
	if (!ok) {
		/* The LSQ path keeps its own thresholds; only the reference path
		 * gets the new loose gate. */
		const unsigned int need = pdRefEn_ ? 1u : pdAfMinN_;
		const double minCorr = pdRefEn_ ? pdRefLooseR_ : pdAfLooseCorr_;
		const bool loose = n >= need && corr >= minCorr &&
				   std::fabs(disp - pdJumpRef_) > 0.25;

		if (!loose) {
			pdRefStuckTick(0);
			return;
		}
		/* Rate-limited: at extreme defocus most frames take this path. */
		if (pdRefEn_ && !(pdRefLooseN_++ % 5))
			LOG(Xaga, Debug) << "XAGA-AF-PD-REF loose: pd "
					<< pdRoi_.pd << " lag " << pdRoi_.lag
					<< " r " << pdRoi_.corr << " roi "
					<< pdRoi_.nroi << " err "
					<< (disp - pdJumpRef_) << " ref "
					<< pdJumpRef_ << " K " << gain << " cur "
					<< af_.lensPosition();
	}

	/*
	 * The window disparity alternates by ~0.08 px from frame to frame
	 * (the sensor's two PD sub-exposures land on alternate frames), so a
	 * single frame is useless for a controller: average pdAfAvg_ frames
	 * first, which cancels the alternation.
	 */
	pdAfSum_ += disp;
	if (++pdAfAvgCount_ < (pdRefAlways_ || pdJumpRaw_ ? 1u :
			       pdJumpAggr_ ? pdJumpAggrAvg_ : pdAvgFrames()))
		return;

	double avg = pdAfSum_ / pdAfAvgCount_;

	pdAfSum_ = 0.0;
	pdAfAvgCount_ = 0;

	double err = avg - pdJumpRef_;

	/* A recovery sweep owns the lens until it parks. */
	if (pdRefEn_ && af_.state() == XagaAf::Scanning)
		return;

	/*
	 * A jump just landed: score it, refine k from the error it removed,
	 * and fall through to either the next jump or the in-focus state.
	 */
	if (pdJumpIters_ && pdDry_) {
		/* The lens did not move, so the "result" tells us nothing about
		 * k: just report the would-be jump and keep the reference. */
		LOG(Xaga, Info) << "XAGA-AF-PD dry #" << pdJumpIters_
				<< ": disp " << avg << " ref " << pdJumpRef_
				<< " err " << err << " (lens fixed at "
				<< af_.lensPosition() << ")";
		pdJumpIters_ = 0;
		return;
	}
	if (pdJumpIters_) {
		double gained = pdJumpErr_ - err;

		/* The reference path uses the EEPROM slope as a constant, so it
		 * does not refine k from the result of the jump. */
		if (!pdRefEn_ && std::fabs(gained) > 0.04 &&
		    std::abs(pdJumpDac_) > 40) {
			double k = std::fabs(static_cast<double>(pdJumpDac_) / gained);

			/* Keep k within the range the EEPROM slope implies
			 * (220..330 DAC/px): the raw estimate is corrupted by
			 * the disparity wander and 1164/649 overshot badly. */
			if (k > 80.0 && k < 600.0)
				pdJumpK_ = std::copysign(k, pdJumpK_);
		}

		/*
		 * The sign of d(disp)/d(dac) depends on the scene's depth layout
		 * and on the sensor's PD orientation, so a jump that makes the
		 * error worse means k has the wrong sign: flip it and say so.
		 * In aggressive mode this makes the controller find the direction
		 * by itself within two frames, which is what one wants when
		 * watching the loop by eye.
		 */
		/*
		 * pd's sign convention is fixed and known on the reference path
		 * (pd falls as the lens moves to the far end), so a jump that
		 * "looks worse" there is a fast-moving scene, not a wrong k:
		 * flipping k would only wreck the loop.
		 */
		if (!pdRefEn_ && std::fabs(err) > std::fabs(pdJumpErr_) + 1e-3) {
			if (++pdJumpWorse_ >= 2) {
				pdJumpK_ = -pdJumpK_;
				pdJumpWorse_ = 0;
				LOG(Xaga, Info) << "XAGA-AF-PD k sign flipped to "
						<< gain;
			}
		} else {
			pdJumpWorse_ = 0;
		}
		LOG(Xaga, Info) << "XAGA-AF-PD jump " << pdJumpIters_ << " result:"
				   " err " << err << " (was " << pdJumpErr_
				<< ") lens " << af_.lensPosition()
				<< " k " << gain;
		pdJumpIters_ = 0;
	}

	/* In focus: the reference stays put, nothing to do. */
	if ((pdSlew_ || (!pdRefAlways_ && !pdJumpAggr_ && !pdJumpRaw_)) &&
	    std::fabs(err) < pdJumpTrig_) {
		if (pdJumpBad_) {
			pdJumpBad_ = 0;
			LOG(Xaga, Info) << "XAGA-AF-PD settled at lens "
					<< af_.lensPosition() << " disp " << avg;
		}
		if (pdRefEn_)
			LOG(Xaga, Debug) << "XAGA-AF-PD-REF hold: pd " << pdRoi_.pd
					<< " lag " << pdRoi_.lag << " r "
					<< pdRoi_.corr << " roi " << pdRoi_.nroi
					<< " spread [" << pdRoi_.pdMin << ","
					<< pdRoi_.pdMax << "] err " << err
					<< " K " << gain << " cur "
					<< af_.lensPosition();
		pdJumpCount_ = 0;
		return;
	}

	/*
	 * Hand-held scenes make the window disparity wander by ~0.1 px per
	 * 50 ms, the same order as the focus response, so one out-of-band
	 * sample proves nothing: require a consistent error on three
	 * consecutive averaged frames before moving, and never leave the
	 * calibrated AF range.
	 */
	if (pdJumpAggr_ || pdJumpRaw_ || pdRefAlways_ || pdSlew_) {
		/* jump every frame, no sign confirmation */
	} else {
		if (err * pdJumpSign_ < 0.0) {
			pdJumpSign_ = err;
			pdJumpBad_ = 0;
			return;
		}
		pdJumpSign_ = err;
		if (++pdJumpBad_ < pdConfirmFrames())
			return;
		pdJumpBad_ = 0;
	}

	if (!pdRefAlways_ && !pdJumpAggr_ && !pdJumpRaw_ && !pdSlew_ &&
	    pdJumpCount_ >= pdJumpMax_) {
		LOG(Xaga, Info) << "XAGA-AF-PD jump limit reached (err " << err
				<< "), leaving lens at " << af_.lensPosition();
		pdJumpCount_ = 0;
		return;
	}

	/*
	 * XAGA_AF_PD_REF: target = cur - round(K * pd), with pd taken relative
	 * to the latched in-focus reference (the estimator's zero is a
	 * per-module constant, so it is either latched, like the LSQ path, or
	 * pinned with XAGA_AF_PD_REFVAL).  K is the EEPROM slope constant.
	 */
	double loopGain = gain;

	if (pdSlew_)
		loopGain = gain * pdSlewGain_ / 100.0;

	const int wanted = af_.lensPosition() -
			   static_cast<int>(std::lround(loopGain * err));
	int dac = pdJumpRaw_ ? std::clamp(wanted, 0, 1023)
			     : std::clamp(wanted, pdAfLo_, pdAfHi_);
	const int clamp = dac > wanted ? -1 : dac < wanted ? 1 : 0;

	if (std::abs(dac - af_.lensPosition()) <
	    static_cast<int>(pdRefAlways_ ? 1 :
			     (pdJumpAggr_ || pdJumpRaw_) ? 1 : pdJumpMin_)) {
		/*
		 * No move: either the lens is already where it should be, or an
		 * AF limit is holding it back.  The latter is the freeze the
		 * stuck detector exists for, so report it and let the detector
		 * count.
		 */
		if (clamp && pdRefEn_)
			LOG(Xaga, Info) << "XAGA-AF-PD-REF clamp: wanted "
					<< wanted << " clamped to " << dac << " ("
					<< (clamp < 0 ? "lo" : "hi") << "), err "
					<< err << " pd " << pdRoi_.pd
					<< " r " << pdRoi_.corr << " cur "
					<< af_.lensPosition();
		pdRefStuckTick(clamp);
		return;
	}
	pdRefStuckN_ = 0;
	pdRefSwept_ = false;

	if (pdJumpStep_) {
		int delta = dac - af_.lensPosition();

		delta = std::clamp(delta, -static_cast<int>(pdJumpStep_),
				   static_cast<int>(pdJumpStep_));
		dac = af_.lensPosition() + delta;
	}

	pdJumpDac_ = dac - af_.lensPosition();
	pdJumpErr_ = err;
	pdJumpIters_ = ++pdJumpCount_;
	pdApplyLens(dac, "jump");
	pdJumpHold_ = (pdRefAlways_ || pdJumpRaw_ || pdSlew_) ? 0
		    : pdJumpAggr_ ? pdJumpAggrHold_ : pdSettleFrames();
	LOG(Xaga, Info) << "XAGA-AF-PD jump " << pdJumpIters_ << ": disp "
			<< avg << " ref " << pdJumpRef_ << " err "
			<< err << " -> lens " << dac
			<< (clamp < 0 ? " (clamped lo)" :
			    clamp > 0 ? " (clamped hi)" : "");
	if (pdRefEn_)
		LOG(Xaga, Info) << "XAGA-AF-PD-REF pd " << pdRoi_.pd
				<< " lag " << pdRoi_.lag << " r " << pdRoi_.corr
				<< " roi " << pdRoi_.nroi << " spread ["
				<< pdRoi_.pdMin << "," << pdRoi_.pdMax << "]"
				<< " err " << err << " K " << gain
				<< " target " << dac << " cur "
				<< af_.lensPosition()
				<< (clamp < 0 ? " (clamped lo)" :
				    clamp > 0 ? " (clamped hi)" : "");
}

void XagaCameraData::pdAfTick()
{
	if (!pdAf_)
		return;

	if (pdJump_)
		return pdJumpTick();

	const bool ok = pdJumpRaw_ ? pdWin_.n > 0
				   : (pdWin_.n >= pdAfMinN_ &&
				      pdWin_.corr >= pdAfMinCorr_);

	if (pdAfState_ == PdAfIdle) {
		if (!pdWin_.n) {
			if (!pdAfWarned_) {
				pdAfWarned_ = true;
				LOG(Xaga, Info) << "PD-only AF is waiting for PD frames;"
						   " use the 1440p60 + PD mode";
			}
			return;
		}

		pdAfPhase_ = 0;
		pdAfPlan_.clear();
		for (unsigned int i = 0; i < pdAfCoarse_; i++)
			pdAfPlan_.push_back(pdAfLo_ + static_cast<int>(i) *
							      (pdAfHi_ - pdAfLo_) /
						      static_cast<int>(pdAfCoarse_ - 1));
		pdAfIdx_ = 0;
		pdAfBestDisp_ = 0.0;
		pdAfBestLens_ = pdAfPlan_[0];
		pdAfMiss_ = 0;
		pdApplyLens(pdAfPlan_[0], "scan probe 0");
		pdAfHold_ = pdAfSettle_;
		pdAfState_ = PdAfScan;
		LOG(Xaga, Info) << "XAGA-AF-PD scan " << pdAfLo_ << ".." << pdAfHi_
				<< " x" << pdAfCoarse_;
		return;
	}

	if (pdAfState_ == PdAfScan) {
		if (pdAfHold_) {
			pdAfHold_--;
			if (!pdAfHold_) {
				pdAfSum_ = 0.0;
				pdAfAvgCount_ = 0;
			}
			return;
		}
		if (!ok)
			return;

		/*
		 * One estimate per frame is noisy (a few hundredths of a pixel
		 * at corr ~0.99), and the whole PD scan rests on differences of
		 * that size: average a few frames per probe.
		 */
		pdAfSum_ += pdWin_.disparity;
		if (++pdAfAvgCount_ < pdAfAvg_)
			return;

		double d = pdAfSum_ / pdAfAvgCount_;
		int lens = af_.lensPosition();

		if (d > pdAfBestDisp_) {
			pdAfBestDisp_ = d;
			pdAfBestLens_ = lens;
		}
		LOG(Xaga, Info) << "XAGA-AF-PD probe " << pdAfIdx_ << " lens "
				<< lens << " disp " << d << " corr " << pdWin_.corr
				<< " n " << pdWin_.n << " sharp " << pdSharp_;

		if (++pdAfIdx_ < pdAfPlan_.size()) {
			pdApplyLens(pdAfPlan_[pdAfIdx_], "scan probe");
			pdAfHold_ = pdAfSettle_;
			return;
		}

		if (pdAfPhase_ == 0) {
			int span = (pdAfHi_ - pdAfLo_) /
				   static_cast<int>(pdAfCoarse_ - 1);
			int lo = std::clamp(pdAfBestLens_ - span, pdAfLo_, pdAfHi_);
			int hi = std::clamp(pdAfBestLens_ + span, pdAfLo_, pdAfHi_);

			pdAfPlan_.clear();
			for (unsigned int i = 0; i < pdAfFine_; i++)
				pdAfPlan_.push_back(lo + static_cast<int>(i) *
								 (hi - lo) /
							 static_cast<int>(pdAfFine_ - 1));
			pdAfIdx_ = 0;
			pdAfPhase_ = 1;
			pdApplyLens(pdAfPlan_[0], "scan probe fine");
			pdAfHold_ = pdAfSettle_;
			return;
		}

		pdApplyLens(pdAfBestLens_, "scan lock");
		pdAfMiss_ = 0;
		pdAfState_ = PdAfTrack;
		LOG(Xaga, Info) << "XAGA-AF-PD locked lens " << pdAfBestLens_
				<< " disp " << pdAfBestDisp_;
		return;
	}

	/* PdAfTrack */
	if (!ok)
		return;

	if (pdWin_.disparity > pdAfBestDisp_) {
		pdAfBestDisp_ = pdWin_.disparity;
		pdAfBestLens_ = af_.lensPosition();
		pdAfMiss_ = 0;
		return;
	}

	if (pdWin_.disparity < pdAfBestDisp_ * pdAfTrig_) {
		if (++pdAfMiss_ >= 3) {
			LOG(Xaga, Info) << "XAGA-AF-PD lost lock (disp "
					<< pdWin_.disparity << " best "
					<< pdAfBestDisp_ << "), rescan";
			pdAfMiss_ = 0;
			pdAfState_ = PdAfIdle;
		}
	} else {
		pdAfMiss_ = 0;
	}
}

/* ------------------------------------------------------------------------- */
/* Configuration                                                             */
/* ------------------------------------------------------------------------- */

CameraConfiguration::Status XagaCameraConfiguration::validate()
{
	Status status = Valid;

	if (config_.empty())
		return Invalid;

	if (config_.size() > 1 && !data_->info_->pd) {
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

			Size size = data_->pdStreamSize();
			if (pd.size != size) {
				pd.size = size;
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

	/*
	 * The PDAF camera always exposes two extra streams: the left and the
	 * right sub-aperture image of the CAMSV pipe.  They are not roles the
	 * application asks for - they come for free with this camera, and the
	 * pipeline fills them from every PD frame.
	 */
	/*
	 * The PDAF camera exposes two extra streams: the left and the right
	 * sub-aperture image of the CAMSV pipe.  They are offered only when the
	 * application asks for more than one stream (e.g. `cam -s role=viewfinder
	 * -s role=raw -s role=raw`), because libcamera requires the returned
	 * configuration to match the requested role count.
	 */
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
		if (data->pdVideo_)
			data->pdVideo_->bufferReady.connect(this, [this](FrameBuffer *buffer) {
				XagaCameraData *d = data_;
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
	data->af_.setPdRef(data->pdRefEn_);
	data->af_.setSwMeter(!getenv("XAGA_AF_HW"));

	if (data->pdAf_) {
		/* One fixed centre window, no tap-to-focus. */
		const Rectangle &c = kSensorCrop;
		unsigned int w = c.width * data->pdAfWinPct_ / 100;
		unsigned int h = c.height * data->pdAfWinPct_ / 100;
		Rectangle win{ c.x + (c.width - w) / 2, c.y + (c.height - h) / 2,
			       w, h };

		/* Scan mode owns the lens; jump mode lets the contrast engine
		 * do the initial acquisition and then takes over. */
		if (!data->pdJump_ || data->pdDry_)
			data->af_.setMode(0);
		data->af_.setWindow(true, win.x, win.y, win.width, win.height);
		data->afSensorX_ = win.x;
		data->afSensorY_ = win.y;
		data->afSensorW_ = win.width;
		data->afSensorH_ = win.height;
		LOG(Xaga, Info) << "PD-only AF: centre window " << win
				<< ", contrast AF disabled";
	}

	LOG(Xaga, Info) << "Capture: NV12 " << cfg.size << " stride " << cfg.stride
			<< " frame " << cfg.frameSize;

	ret = data->allocateBuffers();
	if (ret)
		return ret;

	cfg.setStream(&data->stream_);

	if (data->info_->pd) {
		ret = data->setupPd();
		if (ret)
			return ret;

		ret = data->configurePd(cfg);
		if (ret)
			return ret;

		for (unsigned int i = 1; i < config->size() && i < 3; i++) {
			StreamConfiguration &pd = config->at(i);

			data->pdActive_ = true;
			pd.size = data->pdStreamSize();
			pd.stride = pd.size.width * 2;
			pd.frameSize = pd.stride * pd.size.height;
			pd.setStream(i == 1 ? &data->pdLStream_ : &data->pdRStream_);
		}

		/*
		 * Applications that stream a single viewfinder (plasma-camera,
		 * most V4L2-style users) never ask for the L/R streams, but the
		 * PD pipe is what feeds AF.  Run it anyway with its own
		 * request-less buffers and expose nothing: frames are consumed
		 * by handlePdBuffer() for the disparity and are not completed
		 * into any request (pdQueue_ stays empty in that mode).
		 */
		if (!data->pdActive_) {
			data->pdActive_ = true;
			LOG(Xaga, Info) << "PDAF pipe streamed internally"
					   " (single-stream configuration)";
		}

		LOG(Xaga, Info) << "PDAF: " << kPdWidth << "x" << data->pdHeight_
				<< " stride " << data->pdStride_
				<< ", L/R " << data->pdStreamSize();
	}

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

	/* Leave the shared ctx before the raw pipe tears it down. */
	if (data->info_->pd)
		data->stopPd();
	data->pdActive_ = false;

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

	/* PDAF sub-aperture buffers are filled when the CAMSV frame lands. */
	if (data->info_->pd && data->pdActive_)
		data->queuePdFrame(request);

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

	if (data->info_->pd && data->pdActive_ && data->pdStreaming_) {
		ret = data->pdVideo_->queueBuffer(data->pdBufs_[index].buffer.get(),
						  v4l2Request);
		if (ret) {
			LOG(Xaga, Error) << "Failed to queue PD buffer: " << ret;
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
			if (completeBuffer(request, buffer))
				completeRequest(request);
		}
		return;
	}

	/*
	 * A request's PDAF buffers must never be left pending: complete them
	 * from the latest PD frame if the CAMSV frame that should have filled
	 * them did not arrive.  (libcamera stops draining the application's
	 * queue at the first incomplete request.)
	 */
	if (data->pdActive_)
		data->completePdPair(request, true);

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

	/*
	 * The request may also carry the two PDAF sub-aperture buffers, which
	 * complete later (from the CAMSV frame).  Only finish the request once
	 * every buffer it holds is done.
	 */
	if (completeBuffer(request, buffer))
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

	if (index == 0) {
		struct timespec ts = {};

		clock_gettime(CLOCK_MONOTONIC, &ts);
		data->mainStampNs_ = ts.tv_sec * 1000000000LL + ts.tv_nsec;
		data->statsFrames_++;
		data->mainRateTick(data->mainStampNs_);
	}

	/*
	 * The nonzero scan walks the whole payload (1.5 MB per frame across
	 * the three nodes), so keep it for the first frames only: it answers
	 * "did the DMAs run at all", and nothing else.
	 */
	if (logged < 8 * kStatsNodes) {
		for (size_t i = 0; i < length; i++)
			nonzero += p[i] ? 1 : 0;
	}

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

		if (info.pd) {
			streams.insert(&data->pdLStream_);
			streams.insert(&data->pdRStream_);
		}

		std::shared_ptr<Camera> camera =
			Camera::create(std::move(data), "xaga:" + std::to_string(index++),
				       streams);
		registerCamera(std::move(camera));
	}

	return true;
}

REGISTER_PIPELINE_HANDLER(PipelineHandlerXaga, "xaga")

} /* namespace libcamera */
