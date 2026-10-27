// SPDX-License-Identifier: GPL-2.0
/*
 * xaga_ccd - open replacement for the vendor libccd.so, step 1 (protocol).
 *
 * Reconstructed from libccd.so (Ghidra, isp/ghidra/xaga-ccd):
 *
 *   ccd_init():  open /dev/mtk_ccd, ioctl(0xc0046301) endpoint count,
 *                spawn masterservice.
 *   masterservice(): loop ioctl(0xc0286302) on a 0x28-byte control event;
 *                type 1 allocates a 0x40-byte per-session worker and spawns
 *                workerservice, type 2 marks it dead.
 *   workerservice(): loop ioctl(0xc40c6304) on a 0x40c-byte frame item
 *                {u32 src; u32 id; u8 data[1024]; u32 len}; dispatch to
 *                the camsys handler; handler answers with ioctl(0xc40c6305).
 *
 * The handler below implements session create/destroy and the frame ACK
 * shape; the CQ composer itself is the next stage (compose.c).  Until it
 * exists the ACK points at an empty CQ, which is enough to prove that our
 * library speaks the kernel protocol in place of the vendor blob.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include "cq.h"
static uint64_t g_serv_iova;
static void *g_serv_va;
static uint32_t g_serv_size;
#include "desc_table.h"
#include "sub_table.h"
#include "desc_table_first.h"
#include "sub_table_first.h"
#include "desc_table_4k.h"
#include "desc_table_4k_first.h"
#include "sub_table_4k.h"
#include "sub_table_4k_first.h"
#include "desc_table_46.h"
#include "desc_table_46_first.h"
#include "sub_table_46.h"
#include "sub_table_46_first.h"
#include "desc_table_m7.h"
#include "desc_table_m7_first.h"
#include "sub_table_m7.h"
#include "sub_table_m7_first.h"
#include "desc_table_m7k.h"
#include "desc_table_m7k_first.h"
#include "sub_table_m7k.h"
#include "sub_table_m7k_first.h"
#include "desc_table_s1736.h"
#include "desc_table_s1736_first.h"
#include "sub_table_s1736.h"
#include "sub_table_s1736_first.h"
#include "desc_table_s960.h"
#include "desc_table_s960_first.h"
#include "sub_table_s960.h"
#include "sub_table_s960_first.h"
#include "desc_table_s480.h"
#include "desc_table_s480_first.h"
#include "sub_table_s480.h"
#include "sub_table_s480_first.h"
#include "desc_table_s1440.h"
#include "desc_table_s1440_first.h"
#include "sub_table_s1440.h"
#include "sub_table_s1440_first.h"
#include "desc_table_s1440m7.h"
#include "desc_table_s1440m7_first.h"
#include "sub_table_s1440m7.h"
#include "sub_table_s1440m7_first.h"
#include "desc_table_s720.h"
#include "desc_table_s720_first.h"
#include "sub_table_s720.h"
#include "sub_table_s720_first.h"
#include "desc_table_s720m7.h"
#include "desc_table_s720m7_first.h"
#include "sub_table_s720m7.h"
#include "sub_table_s720m7_first.h"

#include "desc_table_front.h"
#include "desc_table_front_first.h"
#include "sub_table_front.h"
#include "sub_table_front_first.h"
#include "desc_table_macro.h"
#include "desc_table_macro_first.h"
#include "sub_table_macro.h"
#include "sub_table_macro_first.h"
#include "desc_table_uw.h"
#include "desc_table_uw_first.h"
#include "sub_table_uw.h"
#include "sub_table_uw_first.h"

#include "fho_template.h"
#include "xaga_drzs.h"
#include "xaga_meta_blob.h"

#define IOCTL_EP_GET_LIST_SIZE	0xc0046301u
#define IOCTL_MASTER_READ	0xc0286302u
#define IOCTL_WORKER_READ	0xc40c6304u
#define IOCTL_WORKER_WRITE	0xc40c6305u

struct ccd_item {
	uint32_t src;
	uint32_t id;
	uint8_t  data[1024];
	uint32_t len;
} __attribute__((packed));

struct worker {
	struct worker *next;
	struct worker *prev;
	uint32_t src;
	uint8_t  cfg[32];		/* copies control event +4..+0x24 */
	uint32_t state;			/* 1 active, 2 destroy */
	pthread_t th;
};

static int ccd_fd = -1;
static unsigned int ep_count;
static pthread_mutex_t wlock = PTHREAD_MUTEX_INITIALIZER;
static struct worker *whead;
static volatile int ccd_running;

/* session (one per worker) */
struct session {
	uint32_t src;
	uint64_t wb_iova;
	uint32_t wb_fd, wb_size;
	void *wb_va;
	uint64_t mb_iova;
	uint32_t mb_fd, mb_size;
	void *mb_va;
	uint64_t mb_phys;
	unsigned int frame_no;
	unsigned int seq;
};

static unsigned g_sensor_mode;
static unsigned g_sensor_w, g_sensor_h;

static void logmsg(const char *fmt, ...)
{
	va_list ap;
	static int on = -1;

	if (on < 0)
		on = getenv("CAP_CCDLOG") != NULL;
	if (!on)
		return;
	va_start(ap, fmt);
	vfprintf(stdout, fmt, ap);
	va_end(ap);
	fflush(stdout);
}

/* ---- frame ACK ------------------------------------------------------- */

static void send_ack(uint32_t src, const uint8_t *in, uint32_t cqoff,
		     uint32_t cqsize, uint32_t suboff, uint32_t subsize)
{
	struct ccd_item it;
	uint8_t ack[0x3b];

	memset(&it, 0, sizeof(it));
	memset(ack, 0, sizeof(ack));
	memcpy(ack, in, 5);		/* session id + frame id */
	ack[5] = 4;			/* CAM_CMD_ACK */
	ack[6] = in[5];		/* ack_cmd_id: CAM_CMD_FRAME */
	memcpy(ack + 11, &cqoff, 4);
	memcpy(ack + 15, &suboff, 4);
	memcpy(ack + 35, &cqsize, 4);
	memcpy(ack + 39, &subsize, 4);

	it.src = src;
	it.id = src;
	memcpy(it.data, ack, sizeof(ack));
	it.len = sizeof(ack);
	if (ioctl(ccd_fd, IOCTL_WORKER_WRITE, &it) < 0)
		logmsg("[xccd] WRITE ack: %s\n", strerror(errno));
}

/*
 * The driver zeroes the meta-input buffer after the first frame of a session:
 * the statistics enable bitmap, the whole af_param block (AF roi, thresholds,
 * and the ROI the ISP computes the AF statistics in) and the coefficient arena
 * are all gone from frame 1 on.  The application owns that buffer, so put the
 * settings back at compose time - after the driver's clear, before the ISP
 * consumes it.
 */
static uint8_t *g_blob;
static unsigned int g_blob_size;

static void load_blob(void)
{
	/*
	 * The vendor per-frame CCD settings blob is built into the library (it
	 * is ISP tuning data, not configuration), so this is just a pointer to
	 * the embedded copy.
	 */
	g_blob = (uint8_t *)kXagaMetaBlob;
	g_blob_size = kXagaMetaBlobSize;
}

/* ---- per-frame handler ----------------------------------------------- */

static struct session *sess;

static void session_reset(void);

static void handle_create(const uint8_t *d, unsigned int len)
{
	struct session *s;

	session_reset();
	s = calloc(1, sizeof(*s));

	if (!s)
		return;
	s->src = *(const uint32_t *)d;
	if (len >= 0x28) {
		memcpy(&s->wb_iova, d + 6, 8);
		memcpy(&s->wb_fd, d + 14, 4);
		memcpy(&s->wb_size, d + 18, 4);
		memcpy(&s->mb_iova, d + 22, 8);
		memcpy(&s->mb_fd, d + 30, 4);
		memcpy(&s->mb_size, d + 34, 4);
	}
	logmsg("[xccd] session src=%u workbuf fd=%u size=%u iova=%llx"
	       " msg fd=%u size=%u iova=%llx\n", s->src, s->wb_fd,
	       s->wb_size, (unsigned long long)s->wb_iova, s->mb_fd,
	       s->mb_size, (unsigned long long)s->mb_iova);
	if (s->wb_fd > 2 && s->wb_size >= 0x1000) {
		int fd = dup((int)s->wb_fd);

		if (fd >= 0) {
			s->wb_va = mmap(NULL, s->wb_size, PROT_READ | PROT_WRITE,
					MAP_SHARED, fd, 0);
			close(fd);
			if (s->wb_va == MAP_FAILED)
				s->wb_va = NULL;
		}
	}
	if (s->mb_fd > 2 && s->mb_size >= 0x1000) {
		int fd = dup((int)s->mb_fd);

		if (fd >= 0) {
			s->mb_va = mmap(NULL, s->mb_size, PROT_READ | PROT_WRITE,
					MAP_SHARED, fd, 0);
			close(fd);
			if (s->mb_va == MAP_FAILED)
				s->mb_va = NULL;
		}
	}
	{
		int pf = open("/proc/self/pagemap", O_RDONLY);
		uint64_t e = 0;

		if (s->mb_va && s->mb_va != MAP_FAILED)
			(void)*(volatile unsigned char *)s->mb_va;
		if (pf >= 0 && s->mb_va && s->mb_va != MAP_FAILED) {
			off_t o = ((uintptr_t)s->mb_va / 4096) * 8;
			if (pread(pf, &e, 8, o) == 8 && (e & (1ULL << 63)))
				s->mb_phys = ((e & ((1ULL << 55) - 1)) << 12) +
					     ((uintptr_t)s->mb_va & 0xfff);
			close(pf);
		}
	}
	sess = s;
}

static void patch_plane1(void *wb, uint64_t wb_iova, unsigned cqsize,
			 uint64_t iova)
{
	unsigned o;

	for (o = 0; o + 12 <= cqsize; o += 12) {
		unsigned ctrl, reg;
		uint64_t io;

		memcpy(&ctrl, (char *)wb + o, 4);
		memcpy(&io, (char *)wb + o + 4, 8);
		if ((ctrl & 0x6000000) == 0x6000000)
			break;
		reg = (ctrl & 0xffff) | (((ctrl >> 27) & 0x1f) << 16);
		if ((reg != 0x542b0 && reg != 0x942b0) || io < wb_iova ||
		    io - wb_iova + 4 > 0x10000)
			continue;
		*(uint32_t *)((char *)wb + (io - wb_iova)) = (uint32_t)iova;
	}
}

static void patch_geo(void *wb, uint64_t wb_iova, unsigned cqsize,
		      uint32_t w, uint32_t h)
{
	unsigned o;

	if (!w || !h)
		return;
	for (o = 0; o + 12 <= cqsize; o += 12) {
		unsigned ctrl, reg, n;
		uint64_t io;
		uint32_t *v;

		memcpy(&ctrl, (char *)wb + o, 4);
		memcpy(&io, (char *)wb + o + 4, 8);
		if ((ctrl & 0x6000000) == 0x6000000)
			break;
		reg = (ctrl & 0xffff) | (((ctrl >> 27) & 0x1f) << 16);
		n = ((ctrl >> 16) & 0x1ff) + 1;
		if (io < wb_iova || io - wb_iova + 4 > 0x10000)
			continue;
		v = (uint32_t *)((char *)wb + (io - wb_iova));
		switch (reg) {
		case 0x54210:
		case 0x94210:
			if (n >= 3) {
				v[0] = w - 1;
				v[1] = h - 1;
				v[2] = w;
			}
			break;
		case 0x542c0:
		case 0x942c0:
			if (n >= 3) {
				v[0] = w - 1;
				v[1] = h / 2 - 1;
				v[2] = w;
			}
			break;
		case 0x52940:
		case 0x92940:
			v[0] = (0x100u << 12) | h;
			v[1] = (w - 1) << 16;
			break;
		case 0x52980:
		case 0x92980:
			v[0] = (0x100u << 12) | (h / 2);
			v[1] = (w - 1) << 16;
			break;
		case 0x53000:
		case 0x93000:
		case 0x53040:
		case 0x93040:
			v[0] = (w / 2 - 1) << 16;
			v[1] = (h - 1) << 16;
			break;
		}
	}
}

/*
 * Digital zoom: the CAM_YUV scaler (DRZS8T/DRZH2N) takes a crop window out of
 * the input frame and scales it to the output size in one pass, so zooming
 * here costs no resolution beyond the stream size itself.  The window lives
 * in the input pixel grid of those blocks (word 1 of a DRZS8T block carries
 * it: in_h << 16 | in_w).
 *
 * The crop is set by the pipeline (controls::ScalerCrop) or, for tests, by
 * the environment: XAGA_ZOOM=<factor> centres a window of that factor and
 * XAGA_CROP=<x>,<y>,<w>,<h> takes an explicit rectangle.
 */
static struct xaga_crop g_crop;
static unsigned int g_array_w, g_array_h;
static int g_crop_on;
static int g_crop_api;
static int g_crop_logged;

/*
 * Digital zoom window, in the pixel array (the ScalerCropMaximum space).  A
 * zero size selects the full frame.  Called from the pipeline thread; the
 * composer reads it while composing a frame.
 */
void xccd_set_crop(unsigned int x, unsigned int y, unsigned int w, unsigned int h,
		   unsigned int array_w, unsigned int array_h)
{
	g_crop.x = x;
	g_crop.y = y;
	g_crop.w = w;
	g_crop.h = h;
	g_array_w = array_w;
	g_array_h = array_h;
	g_crop_on = w && h;
	g_crop_api = 1;
	g_crop_logged = 0;
}

static void crop_env(void)
{
	static int done;
	const char *z, *e;

	if (done)
		return;
	done = 1;
	if (g_crop_api)
		return;

	e = getenv("XAGA_CROP");
	if (e) {
		unsigned x, y, w, h;

		if (sscanf(e, "%u,%u,%u,%u", &x, &y, &w, &h) == 4) {
			g_crop.x = x;
			g_crop.y = y;
			g_crop.w = w;
			g_crop.h = h;
			g_crop_on = 1;
		}
	} else if ((z = getenv("XAGA_ZOOM"))) {
		double f = atof(z);

		if (f > 1.0 && g_sensor_w && g_sensor_h) {
			g_crop.w = ((unsigned)(g_sensor_w / f)) & ~1u;
			g_crop.h = ((unsigned)(g_sensor_h / f)) & ~1u;
			g_crop.x = (g_sensor_w - g_crop.w) / 2;
			g_crop.y = (g_sensor_h - g_crop.h) / 2;
			g_crop_on = 1;
		}
	}

	if (g_crop_on && !g_array_w) {
		/* environment test path: assume the pixel array is the frame */
		g_array_w = g_sensor_w;
		g_array_h = g_sensor_h;
	}
}

struct crop_blk {
	uint32_t *v;
	unsigned int reg;
};

/* Clamp and even-align a window against an input frame. */
static void crop_fit(struct xaga_crop *c, unsigned int in_w, unsigned int in_h)
{
	if (c->w > in_w)
		c->w = in_w;
	if (c->h > in_h)
		c->h = in_h;
	c->x &= ~1u;
	c->y &= ~1u;
	c->w &= ~1u;
	c->h &= ~1u;
	if (!c->w || !c->h)
		c->w = c->h = 0;
	if (c->x + c->w > in_w)
		c->x = in_w - c->w;
	if (c->y + c->h > in_h)
		c->y = in_h - c->h;
}

/*
 * Rewrite the scaler geometry blocks of the composed CQ for the requested
 * window.  A full-frame (or absent) crop leaves them untouched, so an
 * unzoomed stream is bit-identical to the descriptor table.
 *
 * Two program shapes exist:
 *
 *  - single bank: one 4640x3472 frame scaled to the stream size.  The window
 *    maps straight through (one DRZS8T/DRZH2N pair at 0x52540/0x525c0).
 *
 *  - dual bank (the 16:9 modes, sensor mode 2): the 4640x2612 frame is split
 *    into two overlapping halves.  Each half has its own scaler, fed with
 *    2352x2612, and produces half of the output (0x52540/0x525c0 and
 *    0x92540/0x925c0).  A window is expressed by giving each bank the part
 *    that falls inside its own half; that only describes a window centred on
 *    the seam (x + w/2 == frame_w/2), which is what the zoom control sends.
 */
static void patch_crop(void *wb, uint64_t wb_iova, unsigned cqsize)
{
	struct crop_blk blk[4];
	unsigned int nblk = 0, i;
	unsigned int in_w = 0, in_h = 0, out_w = 0, out_h = 0;
	unsigned int frame_w, frame_h, y_off;
	int dual;
	unsigned o;

	crop_env();
	if (!g_crop_on || !g_crop.w || !g_crop.h)
		return;

	for (o = 0; o + 12 <= cqsize && nblk < 4; o += 12) {
		unsigned ctrl, reg, n;
		uint64_t io;
		uint32_t *v;
		unsigned w, h, ow, oh;

		memcpy(&ctrl, (char *)wb + o, 4);
		memcpy(&io, (char *)wb + o + 4, 8);
		if ((ctrl & 0x6000000) == 0x6000000)
			break;
		reg = (ctrl & 0xffff) | (((ctrl >> 27) & 0x1f) << 16);
		n = ((ctrl >> 16) & 0x1ff) + 1;
		if (n != 9)
			continue;
		if (reg != 0x52540 && reg != 0x92540 &&
		    reg != 0x525c0 && reg != 0x925c0)
			continue;
		if (io < wb_iova || io - wb_iova + 36 > 0x10000)
			continue;

		v = (uint32_t *)((char *)wb + (io - wb_iova));
		w = v[1] & 0xffff;
		h = v[1] >> 16;
		ow = v[2] & 0xffff;
		oh = v[2] >> 16;
		if (w < 320 || h < 240 || ow < 2 || oh < 2)
			continue;

		blk[nblk].v = v;
		blk[nblk].reg = reg;
		nblk++;
		in_w = w;
		in_h = h;
		out_w = ow;
		out_h = oh;
	}
	if (!nblk || !in_w || !in_h)
		return;

	frame_w = g_array_w ? g_array_w : in_w;
	frame_h = in_h;
	y_off = g_array_h > frame_h ? (g_array_h - frame_h) / 2 : 0;

	/*
	 * Dual bank when the scaler is fed less than the frame width but the
	 * program carries the second bank's registers.
	 */
	dual = in_w < frame_w && nblk > 1;

	for (i = 0; i < nblk; i++) {
		struct xaga_crop c;
		int bank_b = (blk[i].reg & 0x40000) != 0;

		c = g_crop;

		if (!dual) {
			/*
			 * A banked program without the dual path enabled: its
			 * blocks describe one half of the frame, which a single
			 * window cannot drive.  Leave them untouched.
			 */
			if (in_w < frame_w)
				continue;
			crop_fit(&c, frame_w, frame_h);
			if (!c.w || !c.h)
				continue;
			if (c.y < y_off) {
				c.y = 0;
			} else if (c.y + c.h > y_off + frame_h) {
				c.y = y_off + frame_h - c.h;
				c.y = c.y > y_off ? c.y - y_off : 0;
			} else {
				c.y -= y_off;
			}
			if (c.x + c.w > frame_w)
				c.x = frame_w - c.w;
			if (c.w == frame_w && c.h == frame_h && !c.x && !c.y)
				continue;
			if (blk[i].reg == 0x52540 || blk[i].reg == 0x92540)
				xaga_drzs8t_words(blk[i].v, &c);
			else
				xaga_drzh2n_words(blk[i].v, &c);
			continue;
		}

		/*
		 * Dual bank (the 16:9 modes, sensor mode 2): the 4640x2612 frame
		 * is split in two halves, each with its own scaler producing
		 * half of the output.  The halves are wired the other way round
		 * from their register order: 0x5xxxx scales the *right* half and
		 * 0x9xxxx the left one.  The right half's scaler is fed from
		 * 32 pixels before the seam, so its window has to skip that
		 * overlap or the seam repeats.
		 *
		 * A window is described by giving each half the part that falls
		 * inside it; that only works for a window centred on the seam,
		 * which is what the zoom control sends.
		 */
		{
			unsigned int cw = (g_crop.w > frame_w) ? frame_w : g_crop.w;
			unsigned int ch;
			unsigned int cx, cy, yc;
			unsigned int origin = frame_w > in_w ? frame_w - in_w : 0;

			cw &= ~1u;
			if (!cw)
				continue;

			/*
			 * The window must have the frame's aspect ratio.  The
			 * application sends it in the pixel array space, which
			 * is 4:3 even when the sensor runs a 16:9 mode, so the
			 * height is derived from the width here.
			 */
			ch = (unsigned int)((uint64_t)cw * frame_h / frame_w) & ~1u;
			if (!ch)
				ch = 2;
			if (ch > frame_h)
				ch = frame_h;

			cx = (frame_w - cw) / 2;	/* centred window */
			yc = g_crop.y + g_crop.h / 2;
			yc = yc > y_off ? yc - y_off : frame_h / 2;
			cy = yc > ch / 2 ? yc - ch / 2 : 0;

			c.x = bank_b ? cx : cx + cw / 2 - origin;
			c.y = cy;
			c.w = cw / 2;
			c.h = ch;
			if (c.y + c.h > frame_h)
				c.y = frame_h - c.h;
			crop_fit(&c, in_w, frame_h);
			if (!c.w || !c.h)
				continue;
		}

		if (blk[i].reg == 0x52540 || blk[i].reg == 0x92540)
			xaga_drzs8t_words(blk[i].v, &c);
		else
			xaga_drzh2n_words(blk[i].v, &c);
	}

	if (!g_crop_logged && nblk) {
		g_crop_logged = 1;
		logmsg("[xccd] crop %u,%u %ux%u -> %s %ux%u out %ux%u, "
		       "A(%08x %08x %08x %08x %08x %08x %08x %08x %08x)\n",
		       g_crop.x, g_crop.y, g_crop.w, g_crop.h,
		       dual ? "dual" : "single", in_w, in_h, out_w, out_h,
		       blk[0].v[0], blk[0].v[1], blk[0].v[2], blk[0].v[3],
		       blk[0].v[4], blk[0].v[5], blk[0].v[6], blk[0].v[7],
		       blk[0].v[8]);
	}
}

static void patch_servant(void *wb, uint64_t wb_iova, unsigned cqsize,
			   uint64_t b0, uint64_t b1, uint64_t b2, uint64_t b3)
{
	static const struct { unsigned reg; int base; int32_t off; } m[] = {
		{0x34b40, 0, 0x478},           {0x349e0, 0, 0x80478},
		{0x34bf0, 1, 0x14},            {0x34ca0, 0, 0x1004e8},
		{0x34de0, 0, 0x103d28},        {0x34ce0, 0, 0x8e878},
		{0x34bc0, 0, 0x107568},        {0x34d20, 0, 0x96d68},
		{0x345d0, 2, 0x107ec},
		{0x54200, 3, 0x0},
		{0x54bc0, 0, 0x107568},
		{0x94200, 3, 0x0},
		{0x94bc0, 0, 0x107568},
		{0x74b40, 0, 0x478},           {0x749e0, 0, 0x80478},
		{0x74bf0, 1, 0x14},            {0x74ca0, 0, 0x1004e8},
		{0x74de0, 0, 0x103d28},        {0x74ce0, 0, 0x8e878},
		{0x74bc0, 0, 0x107568},        {0x74d20, 0, 0x96d68},
		/* Bank B reads the SAME lens-shading table as bank A: in every
		 * vendor capture of a mode-7 (60 fps, dual-bank) CQ both LSCI
		 * descriptors carry the identical address, meta_inputs[0].iova
		 * + 0x107ec.  A stale "-0x20000" here made the right half of
		 * 60 fps frames read 128 KB before the table, which showed up
		 * as a hard, colour-shifted seam down the middle of the image
		 * (the dual bank is the two halves, not alternating frames). */
		{0x745d0, 2, 0x107ec},
	};	uint64_t b[4];
	unsigned o, k;

	b[0] = b0; b[1] = b1; b[2] = b2; b[3] = b3;
	if (!b0)
		return;
	for (o = 0; o + 12 <= cqsize; o += 12) {
		unsigned ctrl, reg, n;
		uint64_t io;

		memcpy(&ctrl, (char *)wb + o, 4);
		memcpy(&io, (char *)wb + o + 4, 8);
		if ((ctrl & 0x6000000) == 0x6000000)
			break;
		reg = (ctrl & 0xffff) | (((ctrl >> 27) & 0x1f) << 16);
		n = ((ctrl >> 16) & 0x1ff) + 1;
		for (k = 0; k < sizeof(m) / sizeof(m[0]); k++)
			if (m[k].reg == reg)
				break;
		if (k == sizeof(m) / sizeof(m[0]) ||
		    io < wb_iova || io - wb_iova + 4 > 0x10000)
			continue;
		{
			uint32_t *v = (uint32_t *)((char *)wb + (io - wb_iova));
			uint64_t base = b[m[k].base];

			/*
			 * Keep the lens-shading table (LSCI, 0x345d0 /
			 * 0x745d0) inside the meta-input buffer: that buffer
			 * is mapped in the camera's IOMMU domain, while the
			 * CCD servant allocation is not (reading it faults
			 * larb12 port 4 and wedges the ISP after a frame or
			 * two).  The periodic brightness jump the servant copy
			 * used to work around is fixed at the source: the blob
			 * refill below restores the coefficient arena on every
			 * frame, right before the ISP reads it.
			 */
			if (!base)
				continue;

			if (reg == 0x54200 || reg == 0x542b0)
				logmsg("[xccd] p%04x b3=%llx old=%08x base=%08x off=%x\n",
				       reg, (unsigned long long)b[3], v[0],
				       (uint32_t)b[m[k].base], (uint32_t)m[k].off);
			v[0] = (uint32_t)base + (uint32_t)m[k].off;
		}
	}
}

/* Temporary experiment: replay captured vendor CQ slabs.
 *   CAP_REPLAY=<steady file>   CAP_REPLAY_FIRST=<first-frame file>
 * Only the live buffer addresses, the FHO chunk and the coefficient-table
 * pointers are patched; the captured main/sub sizes are reported. */
struct replay_slab {
	unsigned char *data;
	long len;
	unsigned cq, sub;
};

static int replay_load(struct replay_slab *r, const char *path)
{
	FILE *f;
	long len;
	unsigned o, n;

	if (!path)
		return -1;
	f = fopen(path, "rb");
	if (!f)
		return -1;
	fseek(f, 0, SEEK_END);
	len = ftell(f);
	fseek(f, 0, SEEK_SET);
	if (len < 0x1000) {
		fclose(f);
		return -1;
	}
	r->data = malloc((size_t)len);
	if (!r->data) {
		fclose(f);
		return -1;
	}
	if (fread(r->data, 1, (size_t)len, f) != (size_t)len) {
		free(r->data);
		r->data = NULL;
		fclose(f);
		return -1;
	}
	fclose(f);
	r->len = len;
	/* main list = first END, sub list = second END */
	for (o = 0, n = 0; o + 12 <= (unsigned)len; o += 12) {
		unsigned ctrl;

		memcpy(&ctrl, r->data + o, 4);
		if ((ctrl & 0x06000000) == 0x06000000) {
			if (!n) {
				r->cq = o + 12;
				n = 1;
			} else {
				r->sub = o + 12 - r->cq;
				break;
			}
		}
	}
	if (!r->cq || !r->sub)
		return -1;
	return 0;
}

static int compose_replay(struct session *s, uint8_t *wbv, uint64_t wbi,
			  const unsigned char *fp, unsigned int fplen,
			  uint32_t *cqsize, uint32_t *subsize)
{
	static struct replay_slab first, steady;
	static int tried;
	static unsigned int seq;
	const struct replay_slab *r;
	uint64_t b[4];
	unsigned o, n, off;
	uint8_t *chunk;
	uint64_t chunk_iova;

	if (!tried) {
		tried = 1;
		if (replay_load(&first, getenv("CAP_REPLAY_FIRST")))
			memset(&first, 0, sizeof(first));
		if (replay_load(&steady, getenv("CAP_REPLAY")))
			memset(&steady, 0, sizeof(steady));
		logmsg("[xccd] replay first=%d/%u/%u steady=%d/%u/%u\n",
		       first.data ? 1 : 0, first.cq, first.sub,
		       steady.data ? 1 : 0, steady.cq, steady.sub);
	}
	r = (s->frame_no == 0 && first.data) ? &first : &steady;
	if (!r->data)
		return -1;

	n = (unsigned)r->len < 0x10000 ? (unsigned)r->len : 0x10000;
	memcpy(wbv, r->data, n);
	*cqsize = r->cq;
	*subsize = r->sub;

	/* rebase descriptor value pointers into our slot */
	{
		uint64_t old_base;
		unsigned m;

		memcpy(&old_base, wbv + 4, 8);
		old_base &= ~0xffffULL;
		for (m = 0, n = *cqsize + *subsize; m + 12 <= n; m += 12) {
			unsigned ctrl;
			uint64_t io, ni;

			memcpy(&ctrl, wbv + m, 4);
			memcpy(&io, wbv + m + 4, 8);
			if ((ctrl & 0x06000000) == 0x06000000)
				continue;
			if ((io & ~0xffffULL) == old_base) {
				ni = wbi + (io & 0xffff);
				memcpy(wbv + m + 4, &ni, 8);
			}
		}
	}

	b[0] = fplen >= 0xa6bc + 8 ? *(const uint64_t *)(fp + 0xa6bc) : 0;
	b[1] = fplen >= 0xa6ce + 8 ? *(const uint64_t *)(fp + 0xa6ce) : 0;
	b[2] = fplen >= 0xa704 + 8 ? *(const uint64_t *)(fp + 0xa704) : 0;
	b[3] = fplen >= 0x4b6a + 0x618 ? *(const uint64_t *)(fp + 0x4b62 + 0x618) : 0;
	patch_servant(wbv, wbi, *cqsize, b[0], b[1], b[2], b[3]);
	{
		const unsigned char *f = fp + 0x516c;
		uint32_t gw = fplen >= 0x5180 ? *(const uint16_t *)(f + 4) : 0;
		uint32_t gh = fplen >= 0x5180 ? *(const uint16_t *)(f + 6) : 0;
		uint32_t gs = fplen >= 0x5180 ? *(const uint16_t *)(f + 8) : 0;

		if (gw && gh && b[3])
			patch_plane1(wbv, wbi, *cqsize + *subsize,
				     b[3] + (uint64_t)(gs ? gs : gw) * gh);
	}

	/* the coefficient tables the CQ points at live in the servant buffer */
	{
		uint64_t meta = fplen >= 0x9218 + 8 ?
			*(const uint64_t *)(fp + 0x9218) : 0;

		if (!meta && fplen >= 0x30 + 8)
			meta = *(const uint64_t *)(fp + 0x30);
		if (meta && g_serv_va && g_serv_size >= 0xB700)
			memcpy(g_serv_va, (const uint8_t *)meta + 0x10000, 0xB700);
	}

	chunk = wbv + 0xff40;
	chunk_iova = wbi + 0xff40;
	memset(chunk, 0, 0x40);
	chunk[0] = 0x10;
	*(uint64_t *)(chunk + 4) = wbi + 0xffc0;
	*(uint32_t *)(chunk + 0x0c) = ++seq;

	for (o = 0, n = *cqsize + *subsize; o + 12 <= n; o += 12) {
		unsigned ctrl, reg;
		uint64_t ni;

		memcpy(&ctrl, wbv + o, 4);
		if ((ctrl & 0x06000000) == 0x06000000)
			continue;
		reg = (ctrl & 0xffff) | (((ctrl >> 27) & 0x1f) << 16);
		if (reg == 0x4968 || reg == 0x4980 || reg == 0x4994) {
			off = reg == 0x4968 ? 0 : reg == 0x4980 ? 4 : 0xc;
			ni = chunk_iova + off;
		} else if (reg == 0x6000) {
			ni = g_serv_iova + (0x19974 - 0x10000);
		} else if (reg == 0x67fc) {
			ni = g_serv_iova + (0x1a170 - 0x10000);
		} else if (reg == 0x6ff8) {
			ni = g_serv_iova + (0x1a96c - 0x10000);
		} else if (reg == 0x77f4) {
			ni = g_serv_iova + (0x1b168 - 0x10000);
		} else {
			continue;
		}
		memcpy(wbv + o + 4, &ni, 8);
	}
	return 0;
}

/* The AFO statistics buffer starts with a 0x14-byte descriptor of which the
 * kernel only fills the payload offset/size (+0xc/+0x10, from
 * camsys_set_meta_stats_info at QBUF).  The rest is the composer's job:
 *
 *   +0x00  u8  af_stats_enabled, u8 af_qbn_r6_enabled
 *   +0x04  u32 blk_num_x      +0x08  u32 blk_num_y
 *
 * blk_num_x/y are the grid the AF block was programmed with, i.e. what
 * af_param (at +0x42e8 of the "All settings" blob) asks for:
 * roi.width / blk_pixel_xnum, roi.height / blk_pixel_ynum - 107x82 for the
 * 1716x1319 @ 16x16 settings xaga ships.  A consumer that finds zeros there
 * rejects the whole table (that is exactly what "invalid hdr bx=0 by=0" was).
 *
 * The destination is not reachable through the CQ, so the vendor libccd maps
 * the buffer by the ccd_fd that mtkcam_ipi_frame_param.meta_outputs[] carries
 * next to the iova and stores the words there (its mapping helper does
 * mmap(NULL, buf.size, 3, MAP_SHARED, buf.ccd_fd, 0) on the sw_buffer).  We do
 * the same, keeping one mapping per buffer. */
/* Map this frame's meta-input buffer (meta_inputs[0]) and use it as the
 * settings/arena VA.  The handler writes the blob into every meta buffer, so
 * whichever one this frame queued carries the arena; mapping its ccd_fd means
 * the composer does not depend on the caller passing a VA through the message
 * (that was the server's job with the ioctl interposer). */
struct buf_map { uint32_t fd, size; void *va; };
static struct buf_map g_meta_map[32];
static unsigned int g_meta_nmap;
static struct buf_map g_afo_map[32];
static unsigned int g_afo_nmap;
static uint32_t g_afo_bx, g_afo_by;

static uint64_t meta_input_va(const uint8_t *fp, unsigned int fplen)
{
#define map g_meta_map
#define nmap g_meta_nmap
	uint64_t iova;
	uint32_t fd, size;
	unsigned int i;

	if (fplen < 0xa714)
		return 0;
	memcpy(&iova, fp + 0xa704, 8);	/* meta_inputs[0].buf.iova */
	memcpy(&fd, fp + 0xa70c, 4);	/* .ccd_fd */
	memcpy(&size, fp + 0xa710, 4);	/* .size */
	if (!iova || !fd || fd == 0xffffffffu || size < 0x10000) {
		if (getenv("CAP_CCDLOG"))
			logmsg("[xccd] meta in: iova=%llx fd=%u size=%x\n",
			       (unsigned long long)iova, fd, size);
		return 0;
	}
	for (i = 0; i < nmap; i++)
		if (map[i].fd == fd)
			return map[i].va ? (uint64_t)(uintptr_t)map[i].va : 0;
	if (nmap == sizeof(map) / sizeof(map[0]))
		return 0;
	map[nmap].va = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	if (map[nmap].va == MAP_FAILED) {
		map[nmap].va = NULL;
		return 0;
	}
	map[nmap].fd = fd;
	map[nmap].size = size;
	return (uint64_t)(uintptr_t)map[nmap++].va;
#undef map
#undef nmap
}

static void patch_afo_header(const uint8_t *fp, unsigned int fplen,
			     uint64_t meta)
{
	static int logged;
#define map g_afo_map
#define nmap g_afo_nmap
	uint64_t iova;
	uint32_t fd, size, bx = 0, by = 0, w, h, px, py;
	unsigned int i;

	if (getenv("CAP_CCDLOG"))
		logmsg("[xccd] afo enter meta=%llx fplen=%u\n",
		       (unsigned long long)meta, fplen);
	if (!meta || fplen < 0xa6de) {
		if (getenv("CAP_CCDLOG"))
			logmsg("[xccd] afo skip meta=%llx fplen=%u\n",
			       (unsigned long long)meta, fplen);
		return;
	}
	memcpy(&iova, fp + 0xa6ce, 8);		/* meta_outputs[1].buf.iova */
	memcpy(&fd, fp + 0xa6d6, 4);		/* .ccd_fd */
	memcpy(&size, fp + 0xa6da, 4);		/* .size    */
	if (!iova || !fd || fd == 0xffffffffu || size < 0x18) {
		if (getenv("CAP_CCDLOG"))
			logmsg("[xccd] afo skip2 iova=%llx fd=%u size=%x\n",
			       (unsigned long long)iova, fd, size);
		return;
	}

	for (i = 0; i < nmap; i++)
		if (map[i].fd == fd)
			break;
	if (i == nmap) {
		void *va;

		if (nmap == sizeof(map) / sizeof(map[0]))
			return;
		va = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
		if (va == MAP_FAILED) {
			logmsg("[xccd] afo mmap fd=%u size=%x: %s\n",
			       fd, size, strerror(errno));
			return;
		}
		map[nmap].fd = fd;
		map[nmap].size = size;
		map[nmap].va = va;
		i = nmap++;
	}

	{
		/*
		 * The kernel rewrites the meta-input buffer of every frame, so
		 * the af_param block is only readable in the first one: cache
		 * the grid and reuse it (it is fixed for the configuration).
		 */
		memcpy(&w, (const uint8_t *)meta + 0x42e8 + 8, 4);	/* roi.width */
		memcpy(&h, (const uint8_t *)meta + 0x42e8 + 12, 4);	/* roi.height */
		memcpy(&px, (const uint8_t *)meta + 0x42e8 + 36, 4);	/* blk_pixel_xnum */
		memcpy(&py, (const uint8_t *)meta + 0x42e8 + 40, 4);	/* blk_pixel_ynum */
		if (px && py && w && h) {
			bx = w / px;
			by = h / py;
			g_afo_bx = bx;
			g_afo_by = by;
		} else {
			bx = g_afo_bx;
			by = g_afo_by;
		}
	}
	if (!bx || !by || (uint64_t)bx * by * 32 > map[i].size - 0x14) {
		if (getenv("CAP_CCDLOG"))
			logmsg("[xccd] afo skip3 bx=%u by=%u size=%x w=%u h=%u px=%u py=%u\n",
			       bx, by, map[i].size, w, h, px, py);
		return;
	}

	((uint32_t *)map[i].va)[0] = 1;		/* af_stats_enabled */
	((uint32_t *)map[i].va)[1] = bx;	/* blk_num_x */
	((uint32_t *)map[i].va)[2] = by;	/* blk_num_y */
	if (!logged || getenv("CAP_CCDLOG")) {
		logged = 1;
		logmsg("[xccd] afo hdr fd=%u iova=%llx size=%x grid=%ux%u\n",
		       fd, (unsigned long long)iova, size, bx, by);
	}
#undef map
#undef nmap
}

/* CAP_CQFULL=<path>: dump this slot once, like the server's debug hook. */
static void dump_cq_once(const void *wbv, unsigned int size)
{
	const char *path = getenv("CAP_CQFULL");
	const char *fr = getenv("CAP_CQFRAME");
	static unsigned int n;
	static int done;
	unsigned int target = fr ? (unsigned int)strtoul(fr, NULL, 0) : 0;
	FILE *f;

	if (done || !path)
		return;
	if (n++ != target)
		return;
	done = 1;
	f = fopen(path, "wb");
	if (!f)
		return;
	fwrite(wbv, 1, size, f);
	fclose(f);
}

/*
 * Drop every per-session mapping and the cached AF grid.  The kernel recycles
 * dma-buf fd numbers and iovas across a camera or mode switch, so a mapping
 * that survives a session boundary ends up pointing at a closed buffer: the
 * first frames after a switch render from stale memory, then more of them do,
 * and finally the process dies on the dead mapping.
 */
static void session_reset(void)
{
	unsigned int i;

	for (i = 0; i < g_meta_nmap; i++)
		if (g_meta_map[i].va && g_meta_map[i].va != MAP_FAILED)
			munmap(g_meta_map[i].va, g_meta_map[i].size);
	g_meta_nmap = 0;
	for (i = 0; i < g_afo_nmap; i++)
		if (g_afo_map[i].va && g_afo_map[i].va != MAP_FAILED)
			munmap(g_afo_map[i].va, g_afo_map[i].size);
	g_afo_nmap = 0;
	g_afo_bx = g_afo_by = 0;
	if (sess) {
		if (sess->wb_va)
			munmap(sess->wb_va, sess->wb_size);
		if (sess->mb_va)
			munmap(sess->mb_va, sess->mb_size);
		free(sess);
		sess = NULL;
	}
}

static int compose_frame(struct session *s, const uint8_t *fp,
			 unsigned int fplen, uint8_t frame, uint32_t *cqsize,
			 uint32_t *subsize)
{
	/* CAP_FPDUMP=<prefix>: dump the raw frame params this frame composed
	 * from, one file per composed frame, so they can be diffed against
	 * the reference server's frame params (CAP_FPDUMP there). */
	if (const char *fpd = getenv("CAP_FPDUMP")) {
		static int n;
		char p[256];
		FILE *df;

		if (n < 16) {
			snprintf(p, sizeof(p), "%s.f%d", fpd, n++);
			df = fopen(p, "wb");
			if (df) {
				fwrite(fp, 1, fplen, df);
				fclose(df);
			}
		}
	}

	struct cq c;
	unsigned int i;
	uint64_t meta = 0, meta_iova = 0;
	void *wbv;
	uint64_t wbi;
	unsigned int woff = 0;
	static int arena_done;

	if (getenv("CAP_CCDLOG")) {
		uint64_t mi;
		uint32_t mfd, msz;

		memcpy(&mi, fp + 0xa704, 8);
		memcpy(&mfd, fp + 0xa70c, 4);
		memcpy(&msz, fp + 0xa710, 4);
		logmsg("[xccd] fp dbg: %08x %08x %08x %08x mi=%llx fd=%u sz=%x\n",
		       *(const uint32_t *)(fp + 0x00), *(const uint32_t *)(fp + 0x04),
		       *(const uint32_t *)(fp + 0x08), *(const uint32_t *)(fp + 0x0c),
		       (unsigned long long)mi, mfd, msz);
	}
	if (fplen >= 4)
		woff = *(const uint32_t *)fp;
	if (woff + 0x10000 > s->wb_size)
		woff = 0;
	wbv = (uint8_t *)s->wb_va + woff;
	wbi = s->wb_iova + woff;
	if (getenv("CAP_REPLAY") && compose_replay(s, wbv, wbi, fp, fplen, cqsize, subsize) == 0)
		return 0;
	logmsg("[xccd] img planes=%llx %llx %llx\n",
	       (unsigned long long)*(const uint64_t *)(fp + 0x4b62 + 0x618),
	       (unsigned long long)*(const uint64_t *)(fp + 0x4b62 + 0x618 + 0x10),
	       (unsigned long long)*(const uint64_t *)(fp + 0x4b62 + 0x618 + 0x20));
	logmsg("[xccd] img iova=%llx %llx %llx %llx %llx\n",
	       (unsigned long long)*(const uint64_t *)(fp + 0x4b62),
	       (unsigned long long)*(const uint64_t *)(fp + 0x4b62 + 0x618),
	       (unsigned long long)*(const uint64_t *)(fp + 0x4b62 + 2 * 0x618),
	       (unsigned long long)*(const uint64_t *)(fp + 0x4b62 + 3 * 0x618),
	       (unsigned long long)*(const uint64_t *)(fp + 0x4b62 + 4 * 0x618));
	logmsg("[xccd] slot frame=%u woff=%x slot0= %08x %08x %08x %08x cur= %08x %08x %08x %08x\n", frame, woff,
	       *(unsigned int *)((char *)s->wb_va + 0xffc0),
	       *(unsigned int *)((char *)s->wb_va + 0xffc4),
	       *(unsigned int *)((char *)s->wb_va + 0xffc8),
	       *(unsigned int *)((char *)s->wb_va + 0xffcc),
	       *(unsigned int *)((char *)wbv + 0xffc0),
	       *(unsigned int *)((char *)wbv + 0xffc4),
	       *(unsigned int *)((char *)wbv + 0xffc8),
	       *(unsigned int *)((char *)wbv + 0xffcc));

	if (!s || !s->wb_va)
		return -1;
	meta = meta_input_va(fp, fplen);
	/*
	 * The server used to fill a "stats gate" in the per-frame message before
	 * the composer read it:
	 *   0x91c8/0x91d0 = AA descriptor VA / AA statistics iova
	 *   0x91e0/0x91e8 = AF descriptor VA / AFO statistics iova
	 *   0x9218, 0x30   = the settings blob VA
	 * and the composer addressed the AA/AFO DMAs through those.  The
	 * handler that replaced the server does not fill them, so do it here
	 * from the same values the composition uses (meta_outputs[0/1]) - the
	 * AF statistics DMA has to point at the AFO buffer, not at the meta
	 * input buffer.
	 */
	if (fplen >= 0x9218 + 8 && meta) {
		uint64_t aa = fplen >= 0xa6bc + 8 ?
			*(const uint64_t *)(fp + 0xa6bc) : 0;
		uint64_t af = fplen >= 0xa6ce + 8 ?
			*(const uint64_t *)(fp + 0xa6ce) : 0;

		*(uint32_t *)(fp + 0x91c8) = 0;	/* no descriptor override */
		*(uint64_t *)(fp + 0x91d0) = aa;
		*(uint32_t *)(fp + 0x91e0) = 0;
		*(uint64_t *)(fp + 0x91e8) = af;
		*(uint64_t *)(fp + 0x9218) = meta;
		*(uint64_t *)(fp + 0x30) = meta;
	}

	if (meta && g_blob && g_blob_size) {
		/*
		 * Refill the whole settings image the way the server did with
		 * its own mapping of the meta-input buffer: the statistics
		 * enable bitmap and the af_param block (AF enable, ROI,
		 * thresholds, block geometry) at 0..0x10000, and the
		 * coefficient arena at 0x10000 (which contains the lens-shading
		 * table at 0x107ec that the CQ addresses).  The driver clears
		 * this buffer after the first frame of a session, so it has to
		 * be put back on every frame, right before the ISP reads it.
		 */
		unsigned int n = g_blob_size < 0x1C000 ? g_blob_size : 0x1C000;

		memcpy((void *)(uintptr_t)meta, g_blob, n);
	} else if (getenv("CAP_AFLOG") && fplen >= 0xa714) {
		static int once;
		uint64_t iova;
		uint32_t fd, size;

		if (!once++) {
			memcpy(&iova, fp + 0xa704, 8);
			memcpy(&fd, fp + 0xa70c, 4);
			memcpy(&size, fp + 0xa710, 4);
			logmsg("[afdbg] no meta input: meta=%llx iova=%llx fd=%u "
			       "size=%x blob=%p/%u\n",
			       (unsigned long long)meta, (unsigned long long)iova,
			       fd, size, (void *)g_blob, g_blob_size);
		}
	}

	if (getenv("CAP_AFLOG") && meta) {
		/*
		 * What does the ISP actually see in this frame's meta-input
		 * buffer?  The AF block is enabled by the bitmap at offset 0 and
		 * configured by the af_param block at 0x42e8; if the driver
		 * rewrites the buffer behind the application's back, these bytes
		 * differ from the settings blob.
		 */
		static int n;
		if (n < 8) {
			const uint8_t *m = (const uint8_t *)meta;
			int32_t roi[6];

			memcpy(roi, m + 0x42e8, sizeof(roi));
			logmsg("[afdbg] %d hdr=%02x%02x%02x%02x%02x%02x%02x%02x"
			       " roi=%d,%d %dx%d blk=%dx%d fplen=%u\n",
			       n, m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7],
			       roi[0], roi[1], roi[2], roi[3], roi[4], roi[5],
			       fplen);
			n++;
		}
	}
	if (!meta && fplen >= 0x9218 + 8)
		meta = *(const uint64_t *)(fp + 0x9218);
	if (!meta && fplen >= 0x30 + 8)
		meta = *(const uint64_t *)(fp + 0x30);
	patch_afo_header(fp, fplen, meta);
	logmsg("[xccd] fp0: " 
	       "%08x %08x %08x %08x %08x %08x %08x %08x\n",
	       *(const unsigned int *)(fp + 0x00), *(const unsigned int *)(fp + 0x04),
	       *(const unsigned int *)(fp + 0x08), *(const unsigned int *)(fp + 0x0c),
	       *(const unsigned int *)(fp + 0x10), *(const unsigned int *)(fp + 0x14),
	       *(const unsigned int *)(fp + 0x18), *(const unsigned int *)(fp + 0x1c));
	logmsg("[xccd] compose meta=%llx mb_iova=%llx mb_va=%p mb_size=%x mb_phys=%llx\n",
	       (unsigned long long)meta, (unsigned long long)s->mb_iova, s->mb_va,
	       s->mb_size, (unsigned long long)s->mb_phys);
	if (meta && s->wb_va && s->wb_size > 0x2000 + 0xB700 && !arena_done) {
		memcpy((uint8_t *)wbv + 0x2000,
		       (const uint8_t *)meta + 0x10000, 0xB700);
		if (g_serv_va && g_serv_size >= 0xB700)
			memcpy(g_serv_va, (const uint8_t *)meta + 0x10000,
			       0xB700);
		if (0 && g_serv_iova) {
			uint32_t *w = (uint32_t *)((uint8_t *)wbv + 0x2000);
			unsigned i;

			for (i = 0; i < 0xB700 / 4; i++)
				if (w[i] >= 0xef000000u && w[i] < 0xf0000000u)
					w[i] = (uint32_t)(g_serv_iova +
						(uint64_t)((w[i] >> 19) -
						(0xef200000u >> 19)) * 0x80000 +
						(w[i] & 0x7ffff));
		}
		arena_done = 1;
	}
	if (fplen >= 0xa710) {
		unsigned i;
		for (i = 0; i < 4; i++)
			logmsg("[xccd] out%d iova=%llx\n", i,
			       (unsigned long long)*(const uint64_t *)
				       (fp + 0xa6bc + i * 18));
		for (i = 0; i < 4; i++)
			logmsg("[xccd] in%d iova=%llx\n", i,
			       (unsigned long long)*(const uint64_t *)
				       (fp + 0xa704 + i * 18));
	}
	if (fplen >= 0xa710) {
		uint64_t mi = *(const uint64_t *)(fp + 0xa704);
		uint32_t mfd = *(const uint32_t *)(fp + 0xa70c);

		if (mi) {
			logmsg("[xccd] meta_input iova=%llx fd=%u\n",
			       (unsigned long long)mi, mfd);
			meta_iova = mi;
		}
	}

	{
		/*
		 * The reference (server + this same composer) composes the FULL
		 * first-frame program on every frame: a steady-frame capture has
		 * 97 descriptors, the generated "steady" table only 91 - it
		 * drops the six 0x307xx registers and, worse, carries all-zero
		 * coefficient tables at 0x36000/0x367fc/0x36ff8.  With that
		 * program the AF statistics engine stops after the first frame
		 * (the AFO buffer freezes), which is exactly the failure the
		 * self-contained handler showed.
		 */
		int first = (s->frame_no == 0);
		uint32_t ow = 0, oh = 0, gw = 0, gh = 0, gs = 0;
		uint64_t gi = 0;
		int geo = 0;
		const struct cq_desc *tab;
		const struct sub_desc *stab;
		unsigned int ntab, nsub;

		if (fplen >= 0x5170 + 4) {
			ow = *(const uint16_t *)(fp + 0x5170);
			oh = *(const uint16_t *)(fp + 0x5172);
		}
		/*
		 * Sensor profiles, keyed by the sensor size from the config
		 * event (not by camera name: the client's camera array order is
		 * 0,3,2,1,... so index 1 is xaga:remote:3 (ultra-wide) and
		 * index 3 is xaga:remote:1 (front)).
		 *   3264x2448 -> remote:3 ultra-wide tables (desc_table_fr*)
		 *   1600x1200 -> remote:2 macro
		 *   2304x1728 -> remote:1 front tables (desc_table_uw*)
		 */
		if (g_sensor_w == 3264 && g_sensor_h == 2448) {
			tab = first ? cq_desc_table_fr_first : cq_desc_table_fr;
			ntab = first ? CQ_DESC_COUNT_fr_FIRST : CQ_DESC_COUNT_fr;
			stab = first ? sub_desc_table_fr_first : sub_desc_table_fr;
			nsub = first ? SUB_DESC_COUNT_fr_FIRST : SUB_DESC_COUNT_fr;
		} else if (g_sensor_w == 1600 && g_sensor_h == 1200) {
			tab = first ? cq_desc_table_ma_first : cq_desc_table_ma;
			ntab = first ? CQ_DESC_COUNT_ma_FIRST : CQ_DESC_COUNT_ma;
			stab = first ? sub_desc_table_ma_first : sub_desc_table_ma;
			nsub = first ? SUB_DESC_COUNT_ma_FIRST : SUB_DESC_COUNT_ma;
		} else if (g_sensor_w == 2304 && g_sensor_h == 1728) {
			tab = first ? cq_desc_table_uw_first : cq_desc_table_uw;
			ntab = first ? CQ_DESC_COUNT_uw_FIRST : CQ_DESC_COUNT_uw;
			stab = first ? sub_desc_table_uw_first : sub_desc_table_uw;
			nsub = first ? SUB_DESC_COUNT_uw_FIRST : SUB_DESC_COUNT_uw;
		} else if (g_sensor_mode == 2 && ow == 3840 && oh == 2160) {
			tab = first ? cq_desc_table_m7k_first : cq_desc_table_m7k;
			ntab = first ? CQ_DESC_COUNT_M7K_FIRST : CQ_DESC_COUNT_M7K;
			stab = first ? sub_desc_table_m7k_first : sub_desc_table_m7k;
			nsub = first ? SUB_DESC_COUNT_M7K_FIRST : SUB_DESC_COUNT_M7K;
		} else if (g_sensor_mode == 2 && ow == 1920 && oh == 1080) {
			tab = first ? cq_desc_table_m7_first : cq_desc_table_m7;
			ntab = first ? CQ_DESC_COUNT_M7_FIRST : CQ_DESC_COUNT_M7;
			stab = first ? sub_desc_table_m7_first : sub_desc_table_m7;
			nsub = first ? SUB_DESC_COUNT_M7_FIRST : SUB_DESC_COUNT_M7;
		} else if (ow == 3840 && oh == 2160 && g_sensor_mode != 2) {
			tab = first ? cq_desc_table_4k_first : cq_desc_table_4k;
			ntab = first ? CQ_DESC_COUNT_4K_FIRST : CQ_DESC_COUNT_4K;
			stab = first ? sub_desc_table_4k_first : sub_desc_table_4k;
			nsub = first ? SUB_DESC_COUNT_4K_FIRST : SUB_DESC_COUNT_4K;
		} else if (ow == 4640 && oh == 3472) {
			tab = first ? cq_desc_table_46_first : cq_desc_table_46;
			ntab = first ? CQ_DESC_COUNT_46_FIRST : CQ_DESC_COUNT_46;
			stab = first ? sub_desc_table_46_first : sub_desc_table_46;
			nsub = first ? SUB_DESC_COUNT_46_FIRST : SUB_DESC_COUNT_46;
		} else if (ow == 2320 && oh == 1736) {
			tab = first ? cq_desc_table_s1736_first : cq_desc_table_s1736;
			ntab = first ? CQ_DESC_COUNT_S1736_FIRST : CQ_DESC_COUNT_S1736;
			stab = first ? sub_desc_table_s1736_first : sub_desc_table_s1736;
			nsub = first ? SUB_DESC_COUNT_S1736_FIRST : SUB_DESC_COUNT_S1736;
		} else if (ow == 1280 && oh == 960) {
			tab = first ? cq_desc_table_s960_first : cq_desc_table_s960;
			ntab = first ? CQ_DESC_COUNT_S960_FIRST : CQ_DESC_COUNT_S960;
			stab = first ? sub_desc_table_s960_first : sub_desc_table_s960;
			nsub = first ? SUB_DESC_COUNT_S960_FIRST : SUB_DESC_COUNT_S960;
		} else if (ow == 640 && oh == 480) {
			tab = first ? cq_desc_table_s480_first : cq_desc_table_s480;
			ntab = first ? CQ_DESC_COUNT_S480_FIRST : CQ_DESC_COUNT_S480;
			stab = first ? sub_desc_table_s480_first : sub_desc_table_s480;
			nsub = first ? SUB_DESC_COUNT_S480_FIRST : SUB_DESC_COUNT_S480;
		} else if (g_sensor_mode != 2 && ow == 2560 && oh == 1440) {
			tab = first ? cq_desc_table_s1440_first : cq_desc_table_s1440;
			ntab = first ? CQ_DESC_COUNT_S1440_FIRST : CQ_DESC_COUNT_S1440;
			stab = first ? sub_desc_table_s1440_first : sub_desc_table_s1440;
			nsub = first ? SUB_DESC_COUNT_S1440_FIRST : SUB_DESC_COUNT_S1440;
		} else if (g_sensor_mode == 2 && ow == 2560 && oh == 1440) {
			tab = first ? cq_desc_table_s1440m7_first : cq_desc_table_s1440m7;
			ntab = first ? CQ_DESC_COUNT_S1440M7_FIRST : CQ_DESC_COUNT_S1440M7;
			stab = first ? sub_desc_table_s1440m7_first : sub_desc_table_s1440m7;
			nsub = first ? SUB_DESC_COUNT_S1440M7_FIRST : SUB_DESC_COUNT_S1440M7;
		} else if (g_sensor_mode != 2 && ow == 1280 && oh == 720) {
			tab = first ? cq_desc_table_s720_first : cq_desc_table_s720;
			ntab = first ? CQ_DESC_COUNT_S720_FIRST : CQ_DESC_COUNT_S720;
			stab = first ? sub_desc_table_s720_first : sub_desc_table_s720;
			nsub = first ? SUB_DESC_COUNT_S720_FIRST : SUB_DESC_COUNT_S720;
		} else if (g_sensor_mode == 2 && ow == 1280 && oh == 720) {
			tab = first ? cq_desc_table_s720m7_first : cq_desc_table_s720m7;
			ntab = first ? CQ_DESC_COUNT_S720M7_FIRST : CQ_DESC_COUNT_S720M7;
			stab = first ? sub_desc_table_s720m7_first : sub_desc_table_s720m7;
			nsub = first ? SUB_DESC_COUNT_S720M7_FIRST : SUB_DESC_COUNT_S720M7;
		} else if (g_sensor_mode != 2 && ow && oh && ow * 3 == oh * 4) {
			/* any other 4:3 size: native sensor program, geometry
			 * registers are derived from the output size */
			tab = first ? cq_desc_table_first : cq_desc_table;
			ntab = first ? CQ_DESC_COUNT_FIRST : CQ_DESC_COUNT;
			stab = first ? sub_desc_table_first : sub_desc_table;
			nsub = first ? SUB_DESC_COUNT_FIRST : SUB_DESC_COUNT;
			geo = 1;
		} else if (g_sensor_mode != 2 && ow && oh && ow * 9 == oh * 16) {
			/* other 16:9 sizes: use the 4K (cropped) program */
			tab = first ? cq_desc_table_4k_first : cq_desc_table_4k;
			ntab = first ? CQ_DESC_COUNT_4K_FIRST : CQ_DESC_COUNT_4K;
			stab = first ? sub_desc_table_4k_first : sub_desc_table_4k;
			nsub = first ? SUB_DESC_COUNT_4K_FIRST : SUB_DESC_COUNT_4K;
			geo = 1;
		} else if (g_sensor_mode == 2 && ow && oh && ow * 9 == oh * 16) {
			if ((uint64_t)ow * oh >= 2560ull * 1440ull) {
				tab = first ? cq_desc_table_m7k_first : cq_desc_table_m7k;
				ntab = first ? CQ_DESC_COUNT_M7K_FIRST : CQ_DESC_COUNT_M7K;
				stab = first ? sub_desc_table_m7k_first : sub_desc_table_m7k;
				nsub = first ? SUB_DESC_COUNT_M7K_FIRST : SUB_DESC_COUNT_M7K;
			} else {
				tab = first ? cq_desc_table_m7_first : cq_desc_table_m7;
				ntab = first ? CQ_DESC_COUNT_M7_FIRST : CQ_DESC_COUNT_M7;
				stab = first ? sub_desc_table_m7_first : sub_desc_table_m7;
				nsub = first ? SUB_DESC_COUNT_M7_FIRST : SUB_DESC_COUNT_M7;
			}
			geo = 1;
		} else {
			tab = first ? cq_desc_table_first : cq_desc_table;
			ntab = first ? CQ_DESC_COUNT_FIRST : CQ_DESC_COUNT;
			stab = first ? sub_desc_table_first : sub_desc_table;
			nsub = first ? SUB_DESC_COUNT_FIRST : SUB_DESC_COUNT;
		}
		if (getenv("CAP_CCDLOG")) {
			unsigned ii;

			for (ii = 0; ii < 4; ii++)
				logmsg("[xccd] mout%d uid=%u iova=%llx\n", ii,
				       *(const uint16_t *)(fp + 0xa6ba + ii * 18),
				       (unsigned long long)*(const uint64_t *)(fp + 0xa6bc + ii * 18));
			for (ii = 0; ii < 3; ii++)
				logmsg("[xccd] out%d iova=%llx fmt=%08x %ux%u\n", ii,
				       (unsigned long long)*(const uint64_t *)(fp + 0x4b62 + ii * 0x618),
				       *(const uint32_t *)(fp + 0x4b54 + ii * 0x618),
				       *(const uint16_t *)(fp + 0x4b58 + ii * 0x618),
				       *(const uint16_t *)(fp + 0x4b5a + ii * 0x618));
		}
		logmsg("[xccd] bases %llx %llx %llx %llx\n",
		       (unsigned long long)*(const uint64_t *)(fp + 0xa6bc),
		       (unsigned long long)*(const uint64_t *)(fp + 0xa6bc + 0x12),
		       (unsigned long long)*(const uint64_t *)(fp + 0xa704),
		       (unsigned long long)*(const uint64_t *)(fp + 0x4b62 + 0x618));
		logmsg("[xccd] profile sw=%u sh=%u mode=%u ow=%u oh=%u first=%d n=%u\n",
		       g_sensor_w, g_sensor_h, g_sensor_mode, ow, oh, first, ntab);
		uint8_t *chunk = (uint8_t *)wbv + 0xff40;
		uint64_t chunk_iova = wbi + 0xff40;

		memcpy(chunk, fho_tmpl, 0x3c);
		{
			uint32_t fn = ++s->seq;

			memcpy(chunk + 0x0c, &fn, 4);
		}
		{
			uint64_t v = wbi + 0xffc0;
			memcpy(chunk + 4, &v, 8);
		}
		s->frame_no++;

	/* leave 0xff80..0xffff for the kernel FHO info area */
	cq_init(&c, wbv, wbi, 0xff00);
	for (i = 0; i < ntab; i++) {
		const struct cq_desc *e = &tab[i];

		if (e->kind == CQ_RELOC) {
			uint64_t iova;
			uint64_t min0 = fplen >= 0xa704 + 8 ?
				*(const uint64_t *)(fp + 0xa704) : 0;

			/* The coefficient tables are already in the meta-input
			 * blob at their blob offsets; that buffer is mapped in
			 * the camera's IOMMU domain.  The CCD servant
			 * allocation is not (reading it faults larb12 port 4),
			 * and the workbuf copy is only a fallback. */
			if (min0)
				iova = min0 + e->off;
			else
				iova = s->wb_iova + 0x2000 + (e->off - 0x10000);
			if (cq_append_at(&c, e->reg, e->n, iova, e->flags))
				return -1;
		} else if (e->kind == CQ_LSCI) {
			uint32_t v[8];
			unsigned int k;

			for (k = 0; k < e->n && k < 8; k++)
				v[k] = e->vals[k];
			v[0] = (uint32_t)(s->wb_iova + 0x2000 + (0x107ec - 0x10000));
			if (cq_append(&c, e->reg, v, e->n, e->flags))
				return -1;
		} else if (cq_append(&c, e->reg, e->vals, e->n, e->flags)) {
			return -1;
		}
	}
	{ static int once; if (!once) { once = 1; logmsg("[xccd] ranges wb=%llx+%x serv=%llx\n", (unsigned long long)s->wb_iova, s->wb_size, (unsigned long long)g_serv_iova); } }
	{
		const unsigned char *f = fp + 0x516c;

		gw = *(const uint16_t *)(f + 4);
		gh = *(const uint16_t *)(f + 6);
		gs = *(const uint16_t *)(f + 8);
		gi = *(const uint64_t *)(fp + 0x4b62 + 0x618);
		if (gw && gh && gi)
			patch_plane1(wbv, wbi, cq_desc_size(&c),
				     gi + (uint64_t)(gs ? gs : gw) * gh);
		logmsg("[xccd] plane1 gw=%u gh=%u gs=%u gi=%llx\n", gw, gh, gs,
		       (unsigned long long)gi);
	}
	if (!(fplen >= 0x4b6a + 0x618 ? *(const uint64_t *)(fp + 0x4b62 + 0x618) : 0))
		logmsg("[xccd] b3-zero frame=%u\n", frame);
	patch_servant(wbv, wbi, cq_desc_size(&c),
		      fplen >= 0xa6ce ? *(const uint64_t *)(fp + 0xa6bc) : 0,
		      fplen >= 0xa6ce ? *(const uint64_t *)(fp + 0xa6ce) : 0,
		      fplen >= 0xa704 ? *(const uint64_t *)(fp + 0xa704) : 0,
		      fplen >= 0x4b6a + 0x618 ? *(const uint64_t *)(fp + 0x4b62 + 0x618) : 0);
	if (geo && gw && gh)
		patch_geo(wbv, wbi, cq_desc_size(&c), gw, gh);
	patch_crop(wbv, wbi, cq_desc_size(&c));
	cq_end(&c);
	*cqsize = cq_desc_size(&c);
	for (i = 0; i < nsub; i++) {
		const struct sub_desc *e = &stab[i];
		uint64_t off;

		if (e->reg == 0x4968 || e->reg == 0x4980 ||
		    e->reg == 0x4994) {
			unsigned int n = e->n;
			uint64_t at;

			off = e->reg == 0x4968 ? 0 : e->reg == 0x4980 ? 4 : 0xc;
			at = chunk_iova + off;
			if (cq_append_at(&c, e->reg, n, at, e->flags))
				return -1;
			continue;
		}
		if (cq_append(&c, e->reg, e->vals, e->n, e->flags))
			return -1;
	}
	cq_end(&c);
	*subsize = cq_desc_size(&c) - *cqsize;
	dump_cq_once(wbv, 0x10000);
	return 0;
	}
}

static void handle_frame(const uint8_t *d, unsigned int len, uint32_t handler_id)
{
	uint32_t off = 0, flen = 0, cqsize = 0, subsize = 0;
	const uint8_t *fp = NULL;

	if (len >= 14) {
		memcpy(&off, d + 6, 4);
		memcpy(&flen, d + 10, 4);
		if (sess && sess->mb_va && flen && off + flen <= sess->mb_size)
			fp = (const uint8_t *)sess->mb_va + off;
	}
	if (fp)
		logmsg("[xccd] frame %u off=%u len=%u meta=%llx fp+0x9218=%llx\n",
		       d[4], off, flen,
		       (unsigned long long)*(const uint64_t *)(fp + 0x9218),
		       (unsigned long long)*(const uint64_t *)(fp + 0x9218));
	if (fp && compose_frame(sess, fp, flen,
				(unsigned int)d[1] | ((unsigned int)d[2] << 8) |
				((unsigned int)d[3] << 16) |
				((unsigned int)d[4] << 24),
				&cqsize, &subsize) == 0)
		logmsg("[xccd] frame %u: cq %u bytes, sub %u bytes\n",
		       d[4], cqsize, subsize);
	else
		logmsg("[xccd] frame %u: compose failed (fp=%p len=%u)\n",
		       d[4], fp, flen);
	send_ack(handler_id, d, 0, cqsize, cqsize, subsize);
}

static void handler(uint32_t id, const uint8_t *d, unsigned int len)
{
	uint8_t cmd;

	if (len < 6) {
		logmsg("[xccd] short event id=%u len=%u\n", id, len);
		return;
	}
	cmd = d[5];
	switch (cmd) {
	case 0:
		handle_create(d, len);
		break;
	case 1:
		g_sensor_mode = d[14];
		g_sensor_w = d[20] | (d[21] << 8);
		g_sensor_h = d[22] | (d[23] << 8);
		logmsg("[xccd] config hex=%02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x\n",
		       d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7],
		       d[8], d[9], d[10], d[11], d[12], d[13], d[14], d[15],
		       d[16], d[17], d[18], d[19], d[20], d[21], d[22], d[23],
		       d[24], d[25], d[26], d[27]);
		logmsg("[xccd] config src=%u len=%u\n", *(const uint32_t *)d,
		       len);
		break;
	case 2:
		handle_frame(d, len, id);
		break;
	case 3:
		logmsg("[xccd] destroy src=%u\n", *(const uint32_t *)d);
		session_reset();
		send_ack(id, d, 0, 0, 0, 0);
		break;
	default:
		logmsg("[xccd] unknown cmd %u id=%u len=%u\n", cmd, id, len);
		break;
	}
}

/* ---- threads --------------------------------------------------------- */

static void *workerservice(void *arg)
{
	struct worker *w = arg;
	struct ccd_item it;
	char name[16];

	snprintf(name, sizeof(name), "xccd-%u", w->src);
	pthread_setname_np(pthread_self(), name);
	logmsg("[xccd] worker src=%u\n", w->src);

	while (w->state == 1) {
		memset(&it, 0, sizeof(it));
		it.src = w->src;
		if (ioctl(ccd_fd, IOCTL_WORKER_READ, &it) < 0) {
			if (errno == EINTR)
				continue;
			logmsg("[xccd] worker src=%u read: %s\n", w->src,
			       strerror(errno));
			break;
		}
		if (it.len >= 6 && it.len <= 1024)
			handler(it.id, it.data, it.len);
	}
	logmsg("[xccd] worker src=%u exit\n", w->src);
	return NULL;
}

static void *masterservice(void *arg)
{
	(void)arg;
	pthread_setname_np(pthread_self(), "xccd-master");
	logmsg("[xccd] master up (endpoints=%u)\n", ep_count);

	while (ccd_running) {
		uint8_t ev[0x28];
		uint32_t src, type;
		struct worker *w;

		memset(ev, 0, sizeof(ev));
		if (ioctl(ccd_fd, IOCTL_MASTER_READ, ev) < 0) {
			if (errno == EINTR)
				continue;
			logmsg("[xccd] master read: %s\n", strerror(errno));
			break;
		}
		src = *(uint32_t *)ev;
		type = *(uint32_t *)(ev + 0x24);
		if (type == 1) {
			w = calloc(1, sizeof(*w));
			if (!w)
				break;
			w->src = src;
			memcpy(w->cfg, ev + 4, 32);
			w->state = 1;
			pthread_mutex_lock(&wlock);
			w->next = whead;
			if (whead)
				whead->prev = w;
			whead = w;
			pthread_mutex_unlock(&wlock);
			if (pthread_create(&w->th, NULL, workerservice, w)) {
				logmsg("[xccd] worker create failed\n");
				break;
			}
			logmsg("[xccd] session %u created\n", src);
		} else if (type == 2) {
			pthread_mutex_lock(&wlock);
			for (w = whead; w; w = w->next)
				if (w->src == src)
					break;
			if (w)
				w->state = 2;
			pthread_mutex_unlock(&wlock);
			logmsg("[xccd] session %u destroyed\n", src);
		} else {
			logmsg("[xccd] master unknown type %u src %u\n", type,
			       src);
		}
	}
	return NULL;
}

/* ---- public API ------------------------------------------------------ */

__attribute__((visibility("default")))
int ccd_init(void)
{
	pthread_t th;
	struct timespec t0, t1, t2, t3;
	long long open_ms, alloc_ms, total_ms;

	clock_gettime(CLOCK_MONOTONIC, &t0);
	logmsg("[xccd] ccd_init\n");
	ccd_fd = open("/dev/mtk_ccd", O_RDWR);
	clock_gettime(CLOCK_MONOTONIC, &t1);
	{
		struct { uint64_t iova; uint32_t fd; uint32_t size; } ba =
			{ 0, 0, 0x800000 };

		if (ccd_fd >= 0 && ioctl(ccd_fd, 0xC0106306, &ba) == 0) {
			g_serv_iova = ba.iova;
			g_serv_size = ba.size;
			if (ba.fd)
				g_serv_va = mmap(NULL, ba.size,
						 PROT_READ | PROT_WRITE,
						 MAP_SHARED, ba.fd, 0);
			if (g_serv_va == MAP_FAILED)
				g_serv_va = NULL;
			logmsg("[xccd] servant buf iova=%llx size=%x va=%p\n",
			       (unsigned long long)ba.iova, ba.size, g_serv_va);

			/*
			 * Seed the resident coefficient arena (lens shading,
			 * CCM, ...) from the settings blob: the CQ now points
			 * its table descriptors here, so it must be valid from
			 * the first frame on and never depend on the per-frame
			 * meta-input buffer.
			 */
			if (g_serv_va && g_serv_size >= 0xB700 &&
			    kXagaMetaBlobSize >= 0x10000 + 0xB700) {
				memcpy(g_serv_va, kXagaMetaBlob + 0x10000, 0xB700);
				logmsg("[xccd] servant seeded from the embedded blob\n");
			}
		}
	}
	clock_gettime(CLOCK_MONOTONIC, &t2);
	open_ms = (t1.tv_sec - t0.tv_sec) * 1000 + (t1.tv_nsec - t0.tv_nsec) / 1000000;
	alloc_ms = (t2.tv_sec - t1.tv_sec) * 1000 + (t2.tv_nsec - t1.tv_nsec) / 1000000;
	if (ccd_fd < 0) {
		logmsg("[xccd] open /dev/mtk_ccd: %s\n", strerror(errno));
		return -1;
	}
	ep_count = 0;
	if (ioctl(ccd_fd, IOCTL_EP_GET_LIST_SIZE, &ep_count) < 0)
		logmsg("[xccd] endpoint size: %s\n", strerror(errno));
	load_blob();
	ccd_running = 1;
	if (pthread_create(&th, NULL, masterservice, NULL)) {
		close(ccd_fd);
		ccd_fd = -1;
		return -1;
	}
	clock_gettime(CLOCK_MONOTONIC, &t3);
	total_ms = (t3.tv_sec - t0.tv_sec) * 1000 + (t3.tv_nsec - t0.tv_nsec) / 1000000;
	if (getenv("CAP_LIBTIME"))
		fprintf(stderr, "[libtime] init open=%lld alloc=%lld total=%lld ms\n",
			open_ms, alloc_ms, total_ms);
	logmsg("[xccd] ccd_init done\n");
	return 0;
}

__attribute__((visibility("default")))
int camsys_set_env(const char *key, const char *val)
{
	logmsg("[xccd] set_env %s=%s (ignored)\n", key ? key : "?",
	       val ? val : "?");
	return 0;
}
