// SPDX-License-Identifier: GPL-2.0
/*
 * Rubens in-process MT6895 CCD composer, derived from the Xaga implementation.
 *
 * Reconstructed from libccd.so (Ghidra, isp/ghidra/xaga-ccd):
 *
 * The process owns a master listener. It starts a worker on endpoint
 * creation and joins it after the kernel has signalled endpoint teardown.
 *
 * A single active ISP session owns the frame buffers and the CCD endpoint.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include "cq.h"
#include "desc_table.h"
#include "sub_table.h"
#include "desc_table_first.h"
#include "sub_table_first.h"
#include "desc_table_front.h"
#include "desc_table_front_first.h"
#include "sub_table_front.h"
#include "sub_table_front_first.h"
#include "desc_table_macro.h"
#include "desc_table_macro_first.h"
#include "sub_table_macro.h"
#include "sub_table_macro_first.h"
#include "fho_template.h"
#include "isp.h"
#include "xaga_meta_blob.h"
#include "rubens_tuning.h"

static uint8_t g_otp_lsci[RUBENS_SENSOR_COUNT][RUBENS_LSC_CT_NUM][RUBENS_LSCI_SIZE];
static bool g_otp_lsci_valid[RUBENS_SENSOR_COUNT];

static int rubens_sensor_index(unsigned int w, unsigned int h)
{
	unsigned int i;

	for (i = 0; i < sizeof(rubens_tuning_table) / sizeof(rubens_tuning_table[0]); i++) {
		if (rubens_tuning_table[i].width == w && rubens_tuning_table[i].height == h)
			return (int)i;
	}
	return -1;
}

static uint64_t rubens_scale_sm20_triplet(uint64_t q, double scale)
{
	uint64_t out = 0;
	unsigned int k;

	for (k = 0; k < 3; k++) {
		uint32_t v = (uint32_t)((q >> (20 * k)) & 0xfffffu);
		uint32_t sign = v & 0x80000u;
		uint32_t mag = v & 0x7ffffu;
		double sm = (double)mag * scale;
		uint32_t nm = (uint32_t)(sm + 0.5);
		if (nm > 0x7ffffu)
			nm = 0x7ffffu;
		if (nm == 0)
			sign = 0;
		out |= ((uint64_t)(sign | nm)) << (20 * k);
	}
	return out;
}

int rubens_set_otp_lsc(unsigned int w, unsigned int h,
		       const uint8_t *raw, unsigned int len)
{
	int sidx = rubens_sensor_index(w, h);
	const struct rubens_sensor_tuning *t;
	double unit_grid[RUBENS_OTP_LSC_ELEMS];
	double gold_grid[RUBENS_OTP_LSC_ELEMS];
	double ratio[256][4];
	unsigned int i, r, c, ch, ct, k;
	double center_norm[4] = { 0, 0, 0, 0 };

	if (sidx < 0 || !raw || len < 0x44u + RUBENS_OTP_LSC_ELEMS * 2u)
		return -1;
	if (raw[8] != 15 || raw[9] != 0 || raw[10] != 15 || raw[11] != 0)
		return -1;

	t = &rubens_tuning_table[sidx];
	for (i = 0; i < RUBENS_OTP_LSC_ELEMS; i++) {
		uint16_t u = (uint16_t)(raw[0x44u + i * 2] | (raw[0x44u + i * 2 + 1] << 8));
		uint16_t g = t->lsc_golden[i];
		if (u < 4096u || u > 60000u || g < 4096u || g > 60000u)
			return -1;
		unit_grid[i] = (double)u;
		gold_grid[i] = (double)g;
	}

	/* Normalize each channel at the 15x15 centre vertex (7, 7). */
	for (ch = 0; ch < 4; ch++) {
		unsigned int ci = (7u * 15u + 7u) * 4u + ch;
		center_norm[ch] = unit_grid[ci] / gold_grid[ci];
	}

	/* Bilinearly sample unit/golden ratio at each 16x16 LSCI block centre.
	 * Channel order verified across all four sensors: LSCI[ch] = OTP[3-ch]. */
	for (r = 0; r < 16; r++) {
		double gy = ((double)r + 0.5) * (14.0 / 16.0);
		unsigned int y0 = (unsigned int)gy;
		unsigned int y1 = y0 < 14 ? y0 + 1 : 14;
		double fy = gy - (double)y0;
		for (c = 0; c < 16; c++) {
			double gx = ((double)c + 0.5) * (14.0 / 16.0);
			unsigned int x0 = (unsigned int)gx;
			unsigned int x1 = x0 < 14 ? x0 + 1 : 14;
			double fx = gx - (double)x0;
			unsigned int blk = r * 16 + c;
			for (ch = 0; ch < 4; ch++) {
				unsigned int och = 3u - ch;
				double r00 = (unit_grid[(y0 * 15 + x0) * 4 + och] /
					      gold_grid[(y0 * 15 + x0) * 4 + och]) / center_norm[och];
				double r01 = (unit_grid[(y0 * 15 + x1) * 4 + och] /
					      gold_grid[(y0 * 15 + x1) * 4 + och]) / center_norm[och];
				double r10 = (unit_grid[(y1 * 15 + x0) * 4 + och] /
					      gold_grid[(y1 * 15 + x0) * 4 + och]) / center_norm[och];
				double r11 = (unit_grid[(y1 * 15 + x1) * 4 + och] /
					      gold_grid[(y1 * 15 + x1) * 4 + och]) / center_norm[och];
				double top = r00 * (1.0 - fx) + r01 * fx;
				double bot = r10 * (1.0 - fx) + r11 * fx;
				double val = top * (1.0 - fy) + bot * fy;
				if (val < 0.85)
					val = 0.85;
				else if (val > 1.18)
					val = 1.18;
				ratio[blk][ch] = val;
			}
		}
	}

	for (ct = 0; ct < RUBENS_LSC_CT_NUM; ct++) {
		const uint8_t *src = t->lsci[ct];
		uint8_t *dst = g_otp_lsci[sidx][ct];
		for (i = 0; i < 256; i++) {
			for (ch = 0; ch < 4; ch++) {
				unsigned int off = i * 128u + ch * 32u;
				double sc = ratio[i][ch];
				for (k = 0; k < 4; k++) {
					uint64_t q;
					memcpy(&q, src + off + k * 8u, sizeof(q));
					q = rubens_scale_sm20_triplet(q, sc);
					memcpy(dst + off + k * 8u, &q, sizeof(q));
				}
			}
		}
	}
	g_otp_lsci_valid[sidx] = true;
	return 0;
}

const uint32_t *rubens_sensor_dm(unsigned int w, unsigned int h)
{
	int sensor = rubens_sensor_index(w, h);

	return sensor < 0 ? NULL : rubens_tuning_table[sensor].dm;
}

int rubens_init_meta(void *meta, size_t size)
{
	if (size < kXagaMetaBlobSize)
		return -EINVAL;
	memcpy(meta, kXagaMetaBlob, kXagaMetaBlobSize);
	memset((uint8_t *)meta + kXagaMetaBlobSize, 0, size - kXagaMetaBlobSize);
	return 0;
}

static uint32_t rubens_pack_s13_pair(int32_t lo, int32_t hi)
{
	return ((uint32_t)(lo & 0x1fff)) | (((uint32_t)(hi & 0x1fff)) << 16);
}

/* LSCI has four discrete tables. Express their three half-way boundaries
 * in R/B space so the hysteresis stays independent of CCM anchor spacing.
 * In particular the middle boundary is exactly ct2, near startup WB. */
unsigned int rubens_lsc_slot(unsigned int sensor, unsigned int red,
			     unsigned int blue, int previous)
{
	const struct rubens_ccm_ct *ccm;
	const double margin = 1.01;
	double rb;
	unsigned int i;

	if (sensor >= RUBENS_SENSOR_COUNT || !red || !blue)
		return 2;
	ccm = rubens_tuning_table[sensor].ccm;
	rb = (double)red / blue;
	for (i = 0; i + 1 < RUBENS_LSC_CT_NUM; ++i) {
		double pos = (i + 0.5) * (RUBENS_CCM_CT_NUM - 1) / (RUBENS_LSC_CT_NUM - 1);
		unsigned int lo = (unsigned int)pos;
		double a = (double)ccm[lo].rgain / ccm[lo].bgain;
		double b = (double)ccm[lo + 1].rgain / ccm[lo + 1].bgain;
		double boundary = a + (pos - lo) * (b - a);

		if (previous >= 0 && previous < (int)RUBENS_LSC_CT_NUM)
			boundary *= previous <= (int)i ? margin : 1.0 / margin;
		if (rb < boundary || (a == b && rb == boundary))
			break;
	}
	return i;
}

static unsigned int rubens_apply_tuning(uint8_t *meta, int last_lsc_idx,
					unsigned int sidx, unsigned int red, unsigned int blue)
{
	const struct rubens_sensor_tuning *t = &rubens_tuning_table[sidx];
	unsigned int i, lo = 0, hi = 0, lsc_idx;
	double rb, r0, r1, frac = 0.0;
	int32_t m[9];
	uint32_t packed[6];

	if (red && blue) {
		rb = (double)red / (double)blue;
		for (i = 0; i < RUBENS_CCM_CT_NUM - 1; i++) {
			r0 = (double)t->ccm[i].rgain / (double)t->ccm[i].bgain;
			r1 = (double)t->ccm[i + 1].rgain / (double)t->ccm[i + 1].bgain;
			if (rb <= r0) {
				lo = hi = i;
				frac = 0.0;
				break;
			}
			if (rb <= r1 && r1 > r0) {
				lo = i;
				hi = i + 1;
				frac = (rb - r0) / (r1 - r0);
				break;
			}
			lo = hi = i + 1;
			frac = 0.0;
		}
	} else {
		lo = hi = 2;
	}

	/* Interpolate CCM in Q9 and re-normalise each row sum to exactly 512. */
	for (i = 0; i < 9; i++) {
		double v = t->ccm[lo].m[i] * (1.0 - frac) + t->ccm[hi].m[i] * frac;
		m[i] = (int32_t)(v >= 0.0 ? v + 0.5 : v - 0.5);
	}
	m[0] += 512 - (m[0] + m[1] + m[2]);
	m[4] += 512 - (m[3] + m[4] + m[5]);
	m[8] += 512 - (m[6] + m[7] + m[8]);

	packed[0] = rubens_pack_s13_pair(m[0], m[1]);
	packed[1] = (uint32_t)(m[2] & 0x1fff);
	packed[2] = rubens_pack_s13_pair(m[3], m[4]);
	packed[3] = (uint32_t)(m[5] & 0x1fff);
	packed[4] = rubens_pack_s13_pair(m[6], m[7]);
	packed[5] = (uint32_t)(m[8] & 0x1fff);

	lsc_idx = rubens_lsc_slot(sidx, red, blue, last_lsc_idx);
	const uint8_t *lsci = g_otp_lsci_valid[sidx] ? g_otp_lsci[sidx][lsc_idx] : t->lsci[lsc_idx];
	memcpy(meta + RUBENS_LSCI_OFFSET, lsci, RUBENS_LSCI_SIZE);
	memcpy(meta + RUBENS_CCM_R1_OFF, packed, sizeof(packed));
	memcpy(meta + RUBENS_CCM_R2_OFF, packed, sizeof(packed));
	/* Patch DM (demosaic) meta copy: [0..12] = dm[0..12], [14..22] = dm[13..21]. */
	memcpy(meta + RUBENS_DM_OFF, t->dm, sizeof(uint32_t) * 13);
	memcpy(meta + RUBENS_DM_OFF + sizeof(uint32_t) * 14, t->dm + 13, sizeof(uint32_t) * 9);
	return lsc_idx;
}

#define IOCTL_MASTER_INIT	0xc0046301u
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
	uint32_t src;
	atomic_bool stopping;
	pthread_t thread;
};

static int ccd_fd = -1;

/* session (one per worker) */
struct session {
	uint64_t wb_iova;
	uint32_t wb_size;
	void *wb_va;
	uint32_t mb_size;
	void *mb_va;
	uint32_t frame_no;
	int last_lsc_idx;
	struct {
		uint32_t fd, size;
		void *va;
	} maps[2 * RUBENS_MAX_SLOTS];
	unsigned int num_maps;
};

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

/* The pipeline submits several requests ahead of the CCD worker.
 * Look up the immutable settings by meta_inputs[0].buf.ccd_fd, supplied
 * by mtk_cam-video.c. A media request leases its slot until completion. */
static pthread_mutex_t frame_lock = PTHREAD_MUTEX_INITIALIZER;
static struct {
	int fd;
	struct rubens_frame settings;
} slots[RUBENS_MAX_SLOTS];

/* A later stream may reuse the same fd numbers in different slots. */
void rubens_reset_frames(void)
{
	pthread_mutex_lock(&frame_lock);
	memset(slots, 0, sizeof(slots));
	pthread_mutex_unlock(&frame_lock);
}

void rubens_prepare_frame(unsigned int slot, int fd, const struct rubens_frame *frame)
{
	pthread_mutex_lock(&frame_lock);
	slots[slot].fd = fd;
	slots[slot].settings = *frame;
	pthread_mutex_unlock(&frame_lock);
}

static int frame_settings(const uint8_t *fp, struct rubens_frame *settings)
{
	int fd;
	unsigned int i;

	memcpy(&fd, fp + 0xa70c, sizeof(fd));
	pthread_mutex_lock(&frame_lock);
	for (i = 0; i < RUBENS_MAX_SLOTS; ++i) {
		if (slots[i].fd == fd && slots[i].settings.width) {
			*settings = slots[i].settings;
			break;
		}
	}
	pthread_mutex_unlock(&frame_lock);
	return i < RUBENS_MAX_SLOTS ? 0 : -1;
}

/* ---- per-frame handler ----------------------------------------------- */

static struct session *sess;

static void session_reset(void);

/* CREATE transfers two descriptors. The mappings keep the DMA-BUFs
 * alive. QBUF descriptors in the per-frame messages remain borrowed. */
static void *map_session_buffer(int fd, uint32_t size)
{
	if (fd < 0)
		return NULL;
	void *va = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	close(fd);
	return va == MAP_FAILED ? NULL : va;
}

static void handle_create(const uint8_t *d, unsigned int len)
{
	int wb_fd, mb_fd;

	session_reset();
	if (len < 38)
		return;
	memcpy(&wb_fd, d + 14, sizeof(wb_fd));
	memcpy(&mb_fd, d + 30, sizeof(mb_fd));
	sess = calloc(1, sizeof(*sess));
	if (!sess) {
		if (wb_fd >= 0)
			close(wb_fd);
		if (mb_fd >= 0)
			close(mb_fd);
		return;
	}
	sess->last_lsc_idx = -1;
	memcpy(&sess->wb_iova, d + 6, 8);
	memcpy(&sess->wb_size, d + 18, 4);
	memcpy(&sess->mb_size, d + 34, 4);
	sess->wb_va = map_session_buffer(wb_fd, sess->wb_size);
	sess->mb_va = map_session_buffer(mb_fd, sess->mb_size);
	if (!sess->wb_va || !sess->mb_va) {
		fprintf(stderr, "Rubens CCD: failed to map session buffers\n");
		session_reset();
	}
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
		      uint32_t w, uint32_t h, uint32_t stride, int half_crp)
{
	unsigned o;
	uint32_t st = stride ? stride : w;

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
				v[2] = st;
			}
			break;
		case 0x542c0:
		case 0x942c0:
			if (n >= 3) {
				v[0] = w - 1;
				v[1] = h / 2 - 1;
				v[2] = st;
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
			v[0] = ((half_crp ? w / 2 : w) - 1) << 16;
			v[1] = (h - 1) << 16;
			break;
		}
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
		{0x345d0, 2, RUBENS_LSCI_OFFSET},
		{0x54200, 3, 0x0},
		{0x54bc0, 0, 0x107568},
		{0x94200, 3, 0x0},
		{0x94bc0, 0, 0x107568},
		{0x74b40, 0, 0x478},           {0x749e0, 0, 0x80478},
		{0x74bf0, 1, 0x14},            {0x74ca0, 0, 0x1004e8},
		{0x74de0, 0, 0x103d28},        {0x74ce0, 0, 0x8e878},
		{0x74bc0, 0, 0x107568},        {0x74d20, 0, 0x96d68},
		/* Both banks read the lens-shading table at the same offset. */
		{0x745d0, 2, RUBENS_LSCI_OFFSET},
	};
	uint64_t b[] = { b0, b1, b2, b3 };
	unsigned o, k;

	if (!b0)
		return;
	for (o = 0; o + 12 <= cqsize; o += 12) {
		unsigned ctrl, reg;
		uint64_t io;

		memcpy(&ctrl, (char *)wb + o, 4);
		memcpy(&io, (char *)wb + o + 4, 8);
		if ((ctrl & 0x6000000) == 0x6000000)
			break;
		reg = (ctrl & 0xffff) | (((ctrl >> 27) & 0x1f) << 16);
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

/* One meta-input and one AFO mapping per slot. QBUF descriptors are
 * borrowed, so only the mappings belong to the session. */
static void *map_frame_buffer(struct session *s, uint32_t fd, uint32_t size)
{
	unsigned int i;

	if (!fd || fd == UINT32_MAX)
		return NULL;
	for (i = 0; i < s->num_maps; ++i)
		if (s->maps[i].fd == fd)
			return s->maps[i].size == size ? s->maps[i].va : NULL;
	if (i == sizeof(s->maps) / sizeof(s->maps[0]))
		return NULL;

	void *va = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	if (va == MAP_FAILED) {
		logmsg("[xccd] mmap fd=%u size=%x: %s\n", fd, size, strerror(errno));
		return NULL;
	}
	s->maps[i].va = va;
	s->maps[i].fd = fd;
	s->maps[i].size = size;
	s->num_maps++;
	return va;
}

static void patch_afo_header(struct session *s, const uint8_t *fp, const uint8_t *meta)
{
	uint32_t fd, size, w, h, px, py, bx, by;
	uint32_t *header;

	memcpy(&fd, fp + 0xa6d6, sizeof(fd));
	memcpy(&size, fp + 0xa6da, sizeof(size));
	if (size < 0x18)
		return;

	/* compose_frame restores af_param before every call. */
	memcpy(&w, meta + 0x42e8 + 8, sizeof(w));
	memcpy(&h, meta + 0x42e8 + 12, sizeof(h));
	memcpy(&px, meta + 0x42e8 + 36, sizeof(px));
	memcpy(&py, meta + 0x42e8 + 40, sizeof(py));
	if (!px || !py)
		return;
	bx = w / px;
	by = h / py;
	if (!bx || !by || (uint64_t)bx * by > (size - 0x14) / 32)
		return;

	header = map_frame_buffer(s, fd, size);
	if (!header)
		return;
	header[0] = 1; /* af_stats_enabled */
	header[1] = bx;
	header[2] = by;
	logmsg("[xccd] afo hdr fd=%u size=%x grid=%ux%u\n", fd, size, bx, by);
}

static void session_reset(void)
{
	if (!sess)
		return;
	for (unsigned int i = 0; i < sess->num_maps; ++i)
		munmap(sess->maps[i].va, sess->maps[i].size);
	if (sess->wb_va)
		munmap(sess->wb_va, sess->wb_size);
	if (sess->mb_va)
		munmap(sess->mb_va, sess->mb_size);
	free(sess);
	sess = NULL;
}

static int compose_frame(struct session *s, uint8_t *fp,
			 unsigned int fplen, uint32_t *cqsize, uint32_t *subsize)
{
	struct rubens_frame settings;
	struct cq c;
	unsigned int i;
	uint64_t wbi, meta_iova, aa, af, gi;
	uint32_t woff, fd, size;
	uint16_t ow, oh, gs;
	uint8_t *meta, *wbv;
	int geo = 0;
	const struct cq_desc *tab;
	const struct sub_desc *stab;
	unsigned int ntab, nsub;

	/* The last field read from this message is the meta-input size. */
	if (!s || !s->wb_va || fplen < 0xa714 || frame_settings(fp, &settings))
		return -1;
	if (settings.sensor >= RUBENS_SENSOR_COUNT ||
	    rubens_tuning_table[settings.sensor].width != g_sensor_w ||
	    rubens_tuning_table[settings.sensor].height != g_sensor_h)
		return -1;
	memcpy(&woff, fp, sizeof(woff));
	if (woff > s->wb_size || s->wb_size - woff < 0x10000)
		return -1;
	wbv = (uint8_t *)s->wb_va + woff;
	wbi = s->wb_iova + woff;
	memcpy(&meta_iova, fp + 0xa704, sizeof(meta_iova));
	memcpy(&fd, fp + 0xa70c, sizeof(fd));
	memcpy(&size, fp + 0xa710, sizeof(size));
	if (!meta_iova || size < kXagaMetaBlobSize)
		return -1;
	meta = map_frame_buffer(s, fd, size);
	if (!meta)
		return -1;

	/* Fill the statistics gate using the AA and AFO output addresses. */
	memcpy(&aa, fp + 0xa6bc, sizeof(aa));
	memcpy(&af, fp + 0xa6ce, sizeof(af));
	const uint64_t meta_va = (uintptr_t)meta;
	memset(fp + 0x91c8, 0, 4);
	memcpy(fp + 0x91d0, &aa, sizeof(aa));
	memset(fp + 0x91e0, 0, 4);
	memcpy(fp + 0x91e8, &af, sizeof(af));
	memcpy(fp + 0x9218, &meta_va, sizeof(meta_va));
	memcpy(fp + 0x30, &meta_va, sizeof(meta_va));

	/* The kernel clears the blob. Restore it around the LSCI window.
	 * Both the coefficient descriptors and LSCI use the meta-input IOVA. */
	const size_t tail = RUBENS_LSCI_OFFSET + RUBENS_LSCI_SIZE;
	memcpy(meta, kXagaMetaBlob, RUBENS_LSCI_OFFSET);
	memcpy(meta + tail, kXagaMetaBlob + tail, kXagaMetaBlobSize - tail);
	s->last_lsc_idx = rubens_apply_tuning(meta, s->last_lsc_idx, settings.sensor,
					      settings.red, settings.blue);
	if (af)
		patch_afo_header(s, fp, meta);

	int first = s->frame_no == 0;
	memcpy(&ow, fp + 0x5170, sizeof(ow));
	memcpy(&oh, fp + 0x5172, sizeof(oh));
	memcpy(&gs, fp + 0x5174, sizeof(gs));
	memcpy(&gi, fp + 0x4b62 + 0x618, sizeof(gi));
	/* Allow preview size (1604/1600x1200) or full sensor size for Photo mode. */
	if ((g_sensor_w == 4000 && g_sensor_h == 3000) ||
	    (g_sensor_w == 2592 && g_sensor_h == 1952)) {
		unsigned int def_w = g_sensor_w == 2592 ? 1600u : 1604u;
		int is_def = (ow == def_w && oh == 1200u);
		int is_full = (ow == g_sensor_w && oh == g_sensor_h);
		if (!is_def && !is_full)
			return -1;
		geo = (g_sensor_w == 2592) || is_full;
		tab = first ? cq_desc_table_first : cq_desc_table;
		ntab = first ? CQ_DESC_COUNT_FIRST : CQ_DESC_COUNT;
		stab = first ? sub_desc_table_first : sub_desc_table;
		nsub = first ? SUB_DESC_COUNT_FIRST : SUB_DESC_COUNT;
	} else if (g_sensor_w == 3264 && g_sensor_h == 2448) {
		if (!(ow == 1604u && oh == 1200u) &&
		    !(ow == g_sensor_w && oh == g_sensor_h))
			return -1;
		geo = (ow == g_sensor_w && oh == g_sensor_h);
		tab = first ? cq_desc_table_fr_first : cq_desc_table_fr;
		ntab = first ? CQ_DESC_COUNT_fr_FIRST : CQ_DESC_COUNT_fr;
		stab = first ? sub_desc_table_fr_first : sub_desc_table_fr;
		nsub = first ? SUB_DESC_COUNT_fr_FIRST : SUB_DESC_COUNT_fr;
	} else if (g_sensor_w == 1600 && g_sensor_h == 1200) {
		tab = first ? cq_desc_table_ma_first : cq_desc_table_ma;
		ntab = first ? CQ_DESC_COUNT_ma_FIRST : CQ_DESC_COUNT_ma;
		stab = first ? sub_desc_table_ma_first : sub_desc_table_ma;
		nsub = first ? SUB_DESC_COUNT_ma_FIRST : SUB_DESC_COUNT_ma;
	} else {
		return -1;
	}
	uint8_t *chunk = (uint8_t *)wbv + 0xff40;
	uint64_t chunk_iova = wbi + 0xff40;

	memcpy(chunk, fho_tmpl, 0x3c);
	{
		uint32_t fn = ++s->frame_no;

		memcpy(chunk + 0x0c, &fn, 4);
	}
	{
		uint64_t v = wbi + 0xffc0;
		memcpy(chunk + 4, &v, 8);
	}

	/* leave 0xff80..0xffff for the kernel FHO info area */
	cq_init(&c, wbv, wbi, 0xff00);
	for (i = 0; i < ntab; i++) {
		const struct cq_desc *e = &tab[i];

		if (e->kind == CQ_RELOC) {
			if (cq_append_at(&c, e->reg, e->n, meta_iova + e->off, e->flags))
				return -1;
		} else if (rubens_append(&c, e->reg, e->vals, e->n, e->flags,
					 g_sensor_w, g_sensor_h, &settings)) {
			return -1;
		}
	}
	if (ow && oh && gi)
		patch_plane1(wbv, wbi, cq_desc_size(&c), gi + (uint64_t)(gs ? gs : ow) * oh);
	patch_servant(wbv, wbi, cq_desc_size(&c), aa, af, meta_iova, gi);
	if (geo && ow && oh)
		patch_geo(wbv, wbi, cq_desc_size(&c), ow, oh, gs,
			  settings.sensor != RUBENS_SENSOR_S5K4H7);
	/* Xaga's >=2560-wide 2-pixel CQs (s1440/s2610/4k/46) route through
	 * DRZH2N_R3/R4 (0x52740/0x527c0) at half output size and flip
	 * 0x50008 (0x1e05f -> 0x1e65f) and 0x50064 (0x30 -> 0x50). */
	int need_r34 = geo && ow >= 2560u &&
		       ((g_sensor_w == 4000 && g_sensor_h == 3000) ||
			(g_sensor_w == 2592 && g_sensor_h == 1952));
	if (need_r34) {
		uint32_t in_sz = (oh << 16) | ow;
		uint32_t half_sz = ((oh / 2) << 16) | (ow / 2);
		uint32_t r3[9] = { 0x20217u, in_sz, half_sz, 0u, 0x40000u,
				   0u, 0x40000u, 0x80000u, 0x80000u };
		uint32_t r4[9] = { 0x20207u, in_sz, half_sz, 0u, 0x20000u,
				   0u, 0x40000u, 0x80000u, 0x80000u };
		if (cq_append(&c, 0x2740u, r3, 9, 0x5u) ||
		    cq_append(&c, 0x27c0u, r4, 9, 0x5u))
			return -1;
	}
	if (getenv("CAP_CCDLOG") && s->frame_no == 1) {
		unsigned o, cqsz = cq_desc_size(&c);
		for (o = 0; o + 12 <= cqsz; o += 12) {
			unsigned ctrl, reg, n, k;
			uint64_t io;
			const uint32_t *v;
			memcpy(&ctrl, (char *)wbv + o, 4);
			memcpy(&io, (char *)wbv + o + 4, 8);
			if ((ctrl & 0x6000000) == 0x6000000)
				break;
			reg = (ctrl & 0xffff) | (((ctrl >> 27) & 0x1f) << 16);
			n = ((ctrl >> 16) & 0x1ff) + 1;
			if (io < wbi || io - wbi + 4 * n > 0x10000)
				continue;
			if (reg != 0x52540 && reg != 0x525c0 && reg != 0x52940 &&
			    reg != 0x52980 && reg != 0x53000 && reg != 0x53040 &&
			    reg != 0x54200 && reg != 0x54210 && reg != 0x542b0 &&
			    reg != 0x542c0 && reg != 0x52508 && reg != 0x5250c)
				continue;
			v = (const uint32_t *)((const char *)wbv + (io - wbi));
			logmsg("[xccd] cq 0x%05x n=%u:", reg, n);
			for (k = 0; k < n && k < 9; k++)
				logmsg(" %x", v[k]);
			logmsg("\n");
		}
	}
	if (cq_end(&c))
		return -1;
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
		if (need_r34 && e->flags == 0x5u && e->reg == 0x0u && e->n >= 3) {
			uint32_t v[8];
			for (unsigned int k = 0; k < e->n && k < 8; k++)
				v[k] = e->vals[k];
			v[2] = 0x1e65fu;
			if (cq_append(&c, e->reg, v, e->n, e->flags))
				return -1;
			continue;
		}
		if (need_r34 && e->flags == 0x5u && e->reg == 0x60u && e->n >= 2) {
			uint32_t v[20];
			for (unsigned int k = 0; k < e->n && k < 20; k++)
				v[k] = e->vals[k];
			v[1] = 0x50u;
			if (cq_append(&c, e->reg, v, e->n, e->flags))
				return -1;
			continue;
		}
		if (rubens_append(&c, e->reg, e->vals, e->n, e->flags,
					 g_sensor_w, g_sensor_h, &settings))
			return -1;
	}
	if (cq_end(&c))
		return -1;
	*subsize = cq_desc_size(&c) - *cqsize;
	return 0;
}

static void handle_frame(const uint8_t *d, unsigned int len, uint32_t handler_id)
{
	uint32_t off = 0, flen = 0, cqsize = 0, subsize = 0;
	uint8_t *fp = NULL;

	if (len >= 14) {
		memcpy(&off, d + 6, 4);
		memcpy(&flen, d + 10, 4);
		if (sess && sess->mb_va && off <= sess->mb_size && flen <= sess->mb_size - off)
			fp = (uint8_t *)sess->mb_va + off;
	}
	if (fp && compose_frame(sess, fp, flen, &cqsize, &subsize) == 0)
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
		if (len < 24)
			break;
		g_sensor_w = d[20] | (d[21] << 8);
		g_sensor_h = d[22] | (d[23] << 8);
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

	while (!atomic_load(&w->stopping)) {
		memset(&it, 0, sizeof(it));
		it.src = w->src;
		if (ioctl(ccd_fd, IOCTL_WORKER_READ, &it) < 0) {
			if (errno == EINTR)
				continue;
			logmsg("[xccd] worker src=%u read: %s\n", w->src,
			       strerror(errno));
			break;
		}
		if (it.len >= 6 && it.len <= sizeof(it.data)) {
			handler(it.id, it.data, it.len);
			if (it.data[5] == 3) /* DESTROY_SESSION */
				break;
		}
	}
	/* Endpoint teardown may also interrupt an unfinished session. */
	session_reset();
	logmsg("[xccd] worker src=%u exit\n", w->src);
	return NULL;
}

static void *masterservice(void *arg)
{
	struct worker worker = { 0 };
	bool active = false;

	(void)arg;
	pthread_setname_np(pthread_self(), "rubens-ccd");
	for (;;) {
		struct {
			uint32_t src;
			char name[32];
			uint32_t type;
		} event = { 0 };

		if (ioctl(ccd_fd, IOCTL_MASTER_READ, &event) < 0) {
			if (errno == EINTR)
				continue;
			logmsg("[xccd] master read: %s\n", strerror(errno));
			break;
		}
		if (event.type == 1 && !active) {
			worker.src = event.src;
			atomic_store(&worker.stopping, false);
			int ret = pthread_create(&worker.thread, NULL, workerservice, &worker);
			if (ret)
				fprintf(stderr, "Rubens CCD: worker creation failed: %s\n", strerror(ret));
			else
				active = true;
		} else if (event.type == 2 && active && event.src == worker.src) {
			/* The kernel wakes WORKER_READ when destroying the endpoint.
			 * Join before a new session can reuse its source and mappings. */
			atomic_store(&worker.stopping, true);
			pthread_join(worker.thread, NULL);
			active = false;
		}
	}
	if (active) {
		atomic_store(&worker.stopping, true);
		pthread_join(worker.thread, NULL);
	}
	return NULL;
}

int rubens_ccd_init(void)
{
	pthread_t thread;
	uint32_t status = 0;
	int ret;

	if (ccd_fd >= 0)
		return 0;
	ccd_fd = open("/dev/mtk_ccd", O_RDWR | O_CLOEXEC);
	if (ccd_fd < 0)
		return -errno;

	/* All coefficients live in the per-request metadata. The vendor
	 * process-wide allocation is neither referenced nor mapped by this CQ. */
	if (ioctl(ccd_fd, IOCTL_MASTER_INIT, &status)) {
		ret = errno;
	} else {
		ret = pthread_create(&thread, NULL, masterservice, NULL);
		if (!ret) {
			pthread_detach(thread);
			return 0;
		}
	}
	close(ccd_fd);
	ccd_fd = -1;
	return -ret;
}
