/* SPDX-License-Identifier: GPL-2.0 */

#include <stdint.h>

#include <string.h>

#include "cq.h"
#include "isp.h"

#include "xaga_drzs.h"

/*
 * Two pixels per tick, one RAW bank. The reference program is 4640x3472.
 * TG and YUV use physical pixels. RAW horizontal counters downstream of
 * the unpacker count pairs. Leave DMA base addresses to the composer.
 */
static inline uint32_t rubens_pair(unsigned int hi, unsigned int lo)
{
	return (hi << 16) | lo;
}

static inline uint32_t rubens_recip(unsigned int cells)
{
	unsigned int shift = 0;

	while (cells > (3u << shift))
		++shift;
	return rubens_pair(shift, ((512u << shift) + cells / 2) / cells);
}

struct rubens_sensor_geo {
	int sony;
	uint32_t bayer_phase; /* 0x30070 low 2 bits; used for Sony two-pixel CQs */
	uint32_t obc;         /* Q12 signed black-level offset for 0x31040[46..49] */
	unsigned int out_w;   /* CAM_YUV preview output width */
};

static const struct rubens_sensor_geo rubens_geo[RUBENS_SENSOR_COUNT] = {
	[RUBENS_SENSOR_IMX582] = { 1, 0u, 0xfffc0000u, 1604u }, /* BGGR, -64.00 */
	[RUBENS_SENSOR_IMX596] = { 1, 3u, 0xfffc0000u, 1600u }, /* RGGB, -64.00 */
	[RUBENS_SENSOR_GC02M1] = { 0, 0u, 0xfffbfc00u, 1600u }, /* phase unused (sony=0), -64.25 */
	[RUBENS_SENSOR_S5K4H7] = { 0, 0u, 0xfffc0000u, 1604u }, /* phase unused (sony=0), -64.00 */
};

static const struct rubens_sensor_geo *rubens_geo_for(unsigned int sensor)
{
	return sensor < RUBENS_SENSOR_COUNT ? &rubens_geo[sensor] : NULL;
}

static inline uint32_t rubens_geometry_word(unsigned int reg, uint32_t v,
					    unsigned int w, unsigned int h,
					    const struct rubens_sensor_geo *geo)
{
	const unsigned int pairs = w / 2;
	const unsigned int rows = h / 2;
	const unsigned int gx = (w + 9) / 10, gy = (h + 7) / 8;
	const unsigned int nx = (gx + 1) / 2, ny = (gy + 1) / 2;
	const unsigned int ax = (pairs / 128) & ~1u, ay = (h / 96) & ~1u;
	const unsigned int bx = (w / 40) & ~1u, by = (h / 60) & ~1u;
	const unsigned int tx = (w + 23) / 24 * 4, ty = (h + 23) / 24 * 4;
	const unsigned int lx = w - 5 * tx, ly = h - 5 * ty;

	/* The sub-CQ selects the physical Bayer phase, BGGR or RGGB. */
	if (reg == 0x30070)
		return (v & ~3u) | geo->bayer_phase;

	switch (reg) {
	case 0x30708: return w << 16;
	case 0x3070c: return h << 16;
	case 0x30884: case 0x31004: case 0x52508:
		return (w - 1) << 16;
	case 0x30888: case 0x31008: case 0x324c8:
		return h;
	case 0x30940: case 0x324c4: case 0x32578: case 0x325f8:
	case 0x32680: case 0x327c0: case 0x32b00: case 0x32e00: case 0x51084:
		return (pairs - 1) << 16;
	case 0x30944: case 0x32684: case 0x327c4: case 0x32b04:
	case 0x32e04: case 0x5250c:
		return (h - 1) << 16;
	case 0x31110: return rubens_pair(h - 1, w - 1);

	/* Lens shading uses a 16 by 16 grid of Bayer cells. */
	case 0x32184: return rubens_pair(2, pairs / 16);
	case 0x32188: return rubens_pair(2, rows / 16);
	case 0x3218c: case 0x32190:
		return rubens_pair(pairs - 15 * (pairs / 16), rows - 15 * (rows / 16));
	case 0x3219c: case 0x53340: return rubens_pair(w, h);
	case 0x32308: return rubens_pair(gy, gx);
	case 0x3230c: return rubens_recip(gx);
	case 0x32310: return rubens_recip(gy);
	case 0x32324: return (gx - 1) << 16;
	case 0x32328: return (gy - 1) << 16;
	case 0x3236c: case 0x504ac: return rubens_pair(h, w);
	case 0x32508: return rubens_pair(ny, nx);
	case 0x3250c: case 0x325bc: case 0x325c0: case 0x325c4: return nx * ny;
	case 0x32514: case 0x325a8: case 0x325ac: case 0x325b0: return 2 * nx * ny;
	case 0x32570: return rubens_pair(h, pairs);
	case 0x32574: return rubens_pair(rows, pairs);
	case 0x3257c: case 0x325fc: return (rows - 1) << 16;

	/* Centre the existing 107 x 82 statistics grid. It has a fixed
	 * 32-byte record size and remains inside the existing AFO plane. */
	case 0x326d0: return w;
	case 0x326d4: return rubens_pair((h - 82 * 16) / 2, (w - 107 * 16) / 2);
	case 0x32844: return rubens_pair((h - 96 * ay) / 2, (pairs - 128 * ax) / 2);
	case 0x32848: case 0x3284c: return rubens_pair(ay, ax);
	case 0x32894: case 0x3289c: return ((1u << 26) + ax * ay / 2) / (ax * ay);
	case 0x32898: return ((1u << 25) + ax * ay / 2) / (ax * ay);
	case 0x328a0: return (ax * ay * 5 + 16) / 32;
	case 0x32a00: return rubens_pair(rows - 1, w / 8 - 1);
	case 0x32ac4: return rubens_pair((h - by * 60) / 2, (w - bx * 40) / 4);
	case 0x32ac8: case 0x32acc: return rubens_pair(by, bx);
	case 0x32ad4: case 0x32adc: return ((1u << 26) + bx * by / 2) / (bx * by);
	case 0x32ad8: return ((1u << 25) + bx * by / 2) / (bx * by);
	/* FLKO consumes even horizontal block counts. Its DMA height
	 * must equal the number of three-row groups the block emits. */
	case 0x32b88: return rubens_pair((h - 46) / 3, (pairs / 6) & ~1u);
	case 0x34d34: return 3 * ((h - 46) / 3) - 1;

	/* YUV local tone map tile geometry, including the short final tile. */
	case 0x51088: return rows;
	case 0x5178c: return rubens_pair(w * 2, h * 8);
	case 0x51c20: return rubens_pair(pairs, rows);
	case 0x51c44: return rubens_pair(tx, tx * 4);
	case 0x51c48: return tx * tx;
	case 0x51c50: return rubens_pair(lx, lx * 4);
	case 0x51c54: return tx * tx;
	case 0x51c58: case 0x51c5c: return tx * lx;
	case 0x51c60: return lx * lx;
	case 0x51c64: return tx * ty;
	case 0x51c68: return lx * ty;
	case 0x51c6c: return tx * ly;
	case 0x51c70: return lx * ly;
	case 0x51c84: return rubens_pair(w * 2 - 4, h * 8 - 16);
	default:
		if ((reg >= 0x32988 && reg <= 0x329ac) ||
		    (reg >= 0x329c0 && reg <= 0x329e4))
			return (((reg & 4) ? w / 8 : rows) - 1) << 16;
		return v;
	}
}

/* Transform inline words before the composer sets the DMA addresses. */
int rubens_append(struct cq *cq, unsigned int reg,
		  const uint32_t *src, unsigned int n, unsigned int flags,
		  unsigned int w, unsigned int h, const struct rubens_frame *frame)
{
	uint32_t words[511];
	unsigned int base = (flags << 16) | reg;

	/* The RAW white balance block precedes the ISP colour matrix.
	 * Keep both green fields, and change red and blue in the same CQ. */
	if (base == 0x321c0) {
		uint32_t gains = rubens_pair(frame->red, frame->blue);

		if (n < 2 || n > sizeof(words) / sizeof(words[0]))
			return -1;
		memcpy(words, src, n * sizeof(*words));
		words[0] = (src[0] & 0xffff0000u) | (gains & 0xffffu);
		words[1] = (src[1] & 0xffffu) | (gains & 0xffff0000u);
		return cq_append(cq, reg, words, n, flags);
	}

	/* Per-sensor OBC (black-level) offset from Rubens ISP_param.db obcofst
	 * plus 3-tier ISO-adaptive BPC (bpcbpc entries [0], [9], [10]).
	 * DB stores Q2 22-bit signed (-256 = -64.0, GC02M1 -257 = -64.25);
	 * hardware block 0x31040 words[46..49] store Q12 32-bit signed (<< 10). */
	if (base == 0x31040 && n >= 50 && n <= sizeof(words) / sizeof(words[0])) {
		static const uint32_t bpc_hi[15] = {
			0xc0000000u, 0x00a00274u, 0x03f0075cu, 0x06130600u, 0x05f21024u,
			0x93000000u, 0x008c02c8u, 0x02b80828u, 0x07e8e600u, 0x530a2800u,
			0x01414640u, 0x24800000u, 0x05e02800u, 0x80000000u, 0x00800000u
		};
		static const uint32_t bpc_vhi[15] = {
			0xc0000000u, 0x00ea0310u, 0x04540588u, 0x053d0600u, 0x051c0e98u,
			0x93000000u, 0x0070029cu, 0x02ac0658u, 0x0720e600u, 0x53022c00u,
			0x01414640u, 0x24800000u, 0x05e02800u, 0x80000000u, 0x00800000u
		};
		const struct rubens_sensor_geo *geo = rubens_geo_for(frame->sensor);
		uint32_t obc = geo ? geo->obc : 0xfffc0000u;

		memcpy(words, src, n * sizeof(*words));
		if (frame->gain >= 20480u)
			memcpy(words, bpc_vhi, sizeof(bpc_vhi));
		else if (frame->gain >= 12288u)
			memcpy(words, bpc_hi, sizeof(bpc_hi));
		words[46] = obc;
		words[47] = obc;
		words[48] = obc;
		words[49] = obc;
		return cq_append(cq, reg, words, n, flags);
	}

	/* Per-sensor DM (demosaic) block from Rubens ISP_param.db.
	 * Preserve upper control bits of words[0] and the two reserved words [13..14]. */
	if (base == 0x50400 && n == 23) {
		const uint32_t *dm = rubens_sensor_dm(w, h);

		if (dm) {
			memcpy(words, src, n * sizeof(*words));
			words[0] = (src[0] & 0xff000000u) | (dm[0] & 0x00ffffffu);
			memcpy(words + 1, dm + 1, sizeof(uint32_t) * 12);
			memcpy(words + 15, dm + 13, sizeof(uint32_t) * 8);
			return cq_append(cq, reg, words, n, flags);
		}
	}

	const struct rubens_sensor_geo *geo = rubens_geo_for(frame->sensor);
	const int sony = geo && geo->sony;
	const int scaler = base == 0x52540 || base == 0x525c0;
	const unsigned int out_w = frame->out_w ? frame->out_w : (geo ? geo->out_w : 1604u);
	const unsigned int out_h = frame->out_h ? frame->out_h : 1200u;
	const int default_out = geo && out_w == geo->out_w && out_h == 1200u;
	if (!sony && (!scaler || (frame->width == w && frame->height == h && default_out)))
		return cq_append(cq, reg, src, n, flags);
	if (n > sizeof(words) / sizeof(words[0]))
		return -1;
	for (unsigned int i = 0; i < n; ++i)
		words[i] = sony ? rubens_geometry_word(base + 4 * i, src[i], w, h, geo) : src[i];
	if (scaler) {
		struct xaga_crop crop = { frame->x, frame->y, frame->width, frame->height };
		uint32_t expected = rubens_pair(1200u, 1604u);
		uint32_t expected_ma = rubens_pair(1200u, 1600u);

		if (n != 9 || (words[2] != expected && words[2] != expected_ma))
			return -1;
		words[1] = rubens_pair(h, w);
		words[2] = rubens_pair(out_h, out_w);
		if (base == 0x52540) {
			xaga_drzs8t_words(words, &crop);
		} else {
			xaga_drzh2n_words(words, &crop);
			/* Stock 1:1 tables (desc_table_46.h / desc_table_macro.h) keep 0x20207. */
			words[0] = 0x20207u;
		}
	}
	return cq_append(cq, reg, words, n, flags);
}
