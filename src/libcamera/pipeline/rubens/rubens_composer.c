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

static uint8_t g_otp_lsci[4][RUBENS_LSC_CT_NUM][RUBENS_LSCI_SIZE];
static bool g_otp_lsci_valid[4];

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

	if (sidx < 0 || sidx >= 4 || !raw || len < 0x44u + RUBENS_OTP_LSC_ELEMS * 2u)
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
	unsigned int i;

	for (i = 0; i < sizeof(rubens_tuning_table) / sizeof(rubens_tuning_table[0]); i++) {
		if (rubens_tuning_table[i].width == w && rubens_tuning_table[i].height == h)
			return rubens_tuning_table[i].dm;
	}
	return NULL;
}

static uint32_t rubens_pack_s13_pair(int32_t lo, int32_t hi)
{
	return ((uint32_t)(lo & 0x1fff)) | (((uint32_t)(hi & 0x1fff)) << 16);
}

static unsigned int rubens_apply_tuning(uint8_t *meta, uint8_t *wb_lsci,
					int *last_lsc_idx,
					unsigned int w, unsigned int h,
					unsigned int red, unsigned int blue)
{
	const struct rubens_sensor_tuning *t = NULL;
	int sidx = rubens_sensor_index(w, h);
	unsigned int i, lo = 0, hi = 0, lsc_idx = 2;
	double rb, r0, r1, frac = 0.0;
	int32_t m[9];
	uint32_t packed[6];

	if (sidx < 0)
		return lsc_idx;
	t = &rubens_tuning_table[sidx];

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

	/* Map 5-point CCM position (0..4) to the 4-slot LSCI table (0..3). */
	{
		double pos = (double)lo + frac;
		double scaled = pos * ((double)(RUBENS_LSC_CT_NUM - 1) /
				       (double)(RUBENS_CCM_CT_NUM - 1));
		int idx = (int)(scaled + 0.5);
		if (idx < 0)
			idx = 0;
		else if (idx >= (int)RUBENS_LSC_CT_NUM)
			idx = (int)RUBENS_LSC_CT_NUM - 1;
		lsc_idx = (unsigned int)idx;
	}

	{
		const uint8_t *lsci_src = g_otp_lsci_valid[sidx] ?
					  g_otp_lsci[sidx][lsc_idx] :
					  t->lsci[lsc_idx];
		memcpy(meta + RUBENS_LSCI_OFFSET, lsci_src, RUBENS_LSCI_SIZE);
		if (wb_lsci && (!last_lsc_idx || *last_lsc_idx != (int)lsc_idx)) {
			memcpy(wb_lsci, lsci_src, RUBENS_LSCI_SIZE);
			if (last_lsc_idx)
				*last_lsc_idx = (int)lsc_idx;
		}
	}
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
	unsigned int frame_no;
	unsigned int seq;
	int last_lsc_idx;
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
		/* Both banks read the lens-shading table at the same offset. */
		{0x745d0, 2, 0x107ec},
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
	if (!iova || !fd || fd == 0xffffffffu || size < kXagaMetaBlobSize) {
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
			 unsigned int fplen, uint32_t *cqsize, uint32_t *subsize)
{
	struct rubens_frame settings;
	struct cq c;
	unsigned int i;
	uint64_t meta, wbi;
	void *wbv;
	uint32_t woff;

	if (!s || !s->wb_va || fplen < 0xa714 || frame_settings(fp, &settings))
		return -1;
	memcpy(&woff, fp, sizeof(woff));
	if (woff > s->wb_size || s->wb_size - woff < 0x10000)
		return -1;
	wbv = (uint8_t *)s->wb_va + woff;
	wbi = s->wb_iova + woff;
	meta = meta_input_va(fp, fplen);
	if (!meta)
		return -1;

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

	/* The kernel clears the metadata buffer after the first frame.
	 * Copy kXagaMetaBlob around the LSCI window so rubens_apply_tuning()
	 * writes the 32 KiB Rubens lens-shading table only once per frame. */
	{
		uint8_t *m = (uint8_t *)(uintptr_t)meta;
		const size_t tail_off = RUBENS_LSCI_OFFSET + RUBENS_LSCI_SIZE;

		memcpy(m, kXagaMetaBlob, RUBENS_LSCI_OFFSET);
		memcpy(m + tail_off, kXagaMetaBlob + tail_off, kXagaMetaBlobSize - tail_off);
		if (!s->frame_no)
			s->last_lsc_idx = -1;
		rubens_apply_tuning(m,
				    (uint8_t *)wbv + 0x2000 + (RUBENS_LSCI_OFFSET - 0x10000),
				    &s->last_lsc_idx,
				    g_sensor_w, g_sensor_h, settings.red, settings.blue);
	}
	patch_afo_header(fp, fplen, meta);
	if (!s->frame_no)
		memcpy((uint8_t *)wbv + 0x2000, (const uint8_t *)meta + 0x10000, 0xb700);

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
	/* The 3264x2448 table is named "fr" in the original data. */
	if ((g_sensor_w == 4000 && g_sensor_h == 3000) ||
	    (g_sensor_w == 2592 && g_sensor_h == 1952)) {
		geo = g_sensor_w == 2592;
		if (ow != (geo ? 1600u : 1604u) || oh != 1200)
			return -1;
		tab = first ? cq_desc_table_first : cq_desc_table;
		ntab = first ? CQ_DESC_COUNT_FIRST : CQ_DESC_COUNT;
		stab = first ? sub_desc_table_first : sub_desc_table;
		nsub = first ? SUB_DESC_COUNT_FIRST : SUB_DESC_COUNT;
	} else if (g_sensor_w == 3264 && g_sensor_h == 2448) {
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
		} else if (rubens_append(&c, e->reg, e->vals, e->n, e->flags,
					 g_sensor_w, g_sensor_h, &settings)) {
			return -1;
		}
	}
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
	patch_servant(wbv, wbi, cq_desc_size(&c),
		      fplen >= 0xa6ce ? *(const uint64_t *)(fp + 0xa6bc) : 0,
		      fplen >= 0xa6ce ? *(const uint64_t *)(fp + 0xa6ce) : 0,
		      fplen >= 0xa704 ? *(const uint64_t *)(fp + 0xa704) : 0,
		      fplen >= 0x4b6a + 0x618 ? *(const uint64_t *)(fp + 0x4b62 + 0x618) : 0);
	if (geo && gw && gh)
		patch_geo(wbv, wbi, cq_desc_size(&c), gw, gh);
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
	const uint8_t *fp = NULL;

	if (len >= 14) {
		memcpy(&off, d + 6, 4);
		memcpy(&flen, d + 10, 4);
		if (sess && sess->mb_va && off <= sess->mb_size && flen <= sess->mb_size - off)
			fp = (const uint8_t *)sess->mb_va + off;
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
