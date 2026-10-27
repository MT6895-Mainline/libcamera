/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once
/*
 * xaga_drzs - CAM_YUV scaler geometry for a crop window.
 *
 * The vendor libccd derives two nine-word register blocks from the crop
 * rectangle of the image output and the output size:
 *
 *   DRZS8T_R2 (yuv base + 0x2540, CQ 0x52540):
 *     [0] tap/quality field        [1] input  (in_h  << 16 | in_w)
 *     [2] output size (out_h << 16 | out_w)
 *     [3] horizontal step (Q15)    [4] vertical step (Q15)
 *     [5] horizontal phase integer [6] horizontal phase fraction (15 bit)
 *     [7] vertical phase integer   [8] vertical phase fraction (15 bit)
 *
 *   DRZH2N_R2 (yuv base + 0x25c0, CQ 0x525c0):
 *     [0] mode (0x20207 / 0x50507) [1] input word (same as above)
 *     [2] output size
 *     [3] start offset x (Q20) high, [4] low 20 bit fraction
 *     [5] start offset y (Q20) high, [6] low 20 bit fraction
 *     [7] horizontal step (Q20)    [8] vertical step (Q20)
 *
 * Both formulas are transcribed from the vendor binary
 * (config_drzs8t @ 0x122dc4, config_drzh2n @ 0x1231ac) and reproduce the
 * words of every cached per-size descriptor table exactly when the crop is
 * the full input frame, which is what the tables were captured with.
 *
 * The crop window is expressed in the same pixel grid as the input word,
 * i.e. the full resolution of the raw path feeding the YUV scaler.
 */

#include <stdint.h>

struct xaga_crop {
	uint32_t x;
	uint32_t y;
	uint32_t w;
	uint32_t h;
};

/* Tap/quality field of DRZS8T word 0 for one direction. */
static inline uint32_t xaga_drzs8t_taps(uint32_t out, uint32_t win)
{
	int64_t q, d;
	uint32_t f;

	if (out == win)
		return 0x1f;

	/* vendor: (out * 0x1400 + win / 2) / win, then 0x1440 - q */
	q = ((int64_t)out * 0x1400 + win / 2) / win;
	d = 0x1440 - q;
	if (d < 0)
		d = 0x14bf - q;
	if (d < 0)
		return 0;
	f = (uint32_t)(d >> 7);
	if (f > 0x1d)
		f = 0x1e;
	return f & 0x1f;
}

/*
 * Starting phase of one DRZS8T direction: both operands are in the input
 * grid, the step is the Q15 ratio computed by xaga_drzs8t_words().  The
 * result is split into an integer part and a 15 bit fraction; a negative
 * phase (only possible when the window is upscaled) is wrapped the same way
 * the vendor code does it.
 */
static inline void xaga_drzs8t_phase(uint32_t out, uint32_t win, uint32_t start,
				     uint32_t step, uint32_t *hi, uint32_t *lo)
{
	int64_t v, t, u, l;

	/* vendor: v = win * 0x8000 - (out - 1) * step */
	v = (int64_t)win * 0x8000 - (int64_t)(out - 1) * step;
	t = v - 0x8000;
	if (t < 0) {
		int64_t a = 2 - t;

		if (1 - t > -1)
			a = 1 - t;
		t = -(a >> 1);
	} else {
		int64_t a = v - 0x7ffe;

		if (v - 0x7fff > -1)
			a = v - 0x7fff;
		t = a >> 1;
	}

	u = t + (int64_t)start * 0x8000;
	if (u >= 0) {
		*hi = (uint32_t)(u >> 15);
		*lo = (uint32_t)(u & 0x7fff);
		return;
	}

	l = 0xfffe - u;
	if (0x7fff - u > -1)
		l = 0x7fff - u;
	*hi = (uint32_t)((uint64_t)l & 0x7fff8000u) << 1;
	*lo = (uint32_t)(((uint64_t)l & 0xffff8000u) + (uint64_t)u);
}

/*
 * Rewrite a nine-word DRZS8T block for @c.  @v must already hold the block
 * as captured for a full frame: word 1 carries the input size and word 2 the
 * output size, both are preserved.
 */
static inline void xaga_drzs8t_words(uint32_t v[9], const struct xaga_crop *c)
{
	uint32_t out_w = v[2] & 0xffff;
	uint32_t out_h = v[2] >> 16;
	uint32_t step_x, step_y;

	if (!out_w || !out_h || !c->w || !c->h)
		return;

	/* vendor: ((out >> 1) | (win << 15)) / out */
	step_x = ((out_w >> 1) | (c->w << 15)) / out_w;
	step_y = ((out_h >> 1) | (c->h << 15)) / out_h;

	v[0] = (xaga_drzs8t_taps(out_h, c->h) << 24) |
	       (xaga_drzs8t_taps(out_w, c->w) << 16);
	v[3] = step_x;
	v[4] = step_y;
	xaga_drzs8t_phase(out_w, c->w, c->x, step_x, &v[5], &v[6]);
	xaga_drzs8t_phase(out_h, c->h, c->y, step_y, &v[7], &v[8]);
}

/*
 * Rewrite a nine-word DRZH2N block for @c.  Only the mode this driver uses
 * (vendor call site 0 = "not the first frame", phase tag 0x17) is modelled.
 */
static inline void xaga_drzh2n_words(uint32_t v[9], const struct xaga_crop *c)
{
	uint32_t out_w = v[2] & 0xffff;
	uint32_t out_h = v[2] >> 16;
	int64_t step_x, step_y, ax, ay, ix, iy;

	if (!out_w || !out_h || !c->w || !c->h)
		return;

	/* vendor: ((win >> 1) | (out << 20)) / win */
	step_x = (((int64_t)c->w >> 1) | ((int64_t)out_w << 20)) / c->w;
	step_y = (((int64_t)c->h >> 1) | ((int64_t)out_h << 20)) / c->h;

	v[0] = (out_w == c->w && out_h == c->h) ? 0x50507 : 0x20207;
	v[7] = (uint32_t)step_x;
	v[8] = (uint32_t)step_y;

	ax = (int64_t)(c->w - 1) * step_x - (int64_t)(out_w - 1) * 0x100000;
	ax = (ax + (ax + 2 > -1 ? 2 : 5)) >> 2;
	ay = (int64_t)(c->h - 1) * step_y - (int64_t)(out_h - 1) * 0x100000;
	ay = (ay + (ay + 2 > -1 ? 2 : 5)) >> 2;
	/* phase tag 0x17 adds a half tap of the vertical step */
	ay += (0x100002 - step_y) >> 2;

	ix = (int64_t)c->x * step_x;
	ix = (ix + (ix + 1 > -1 ? 1 : 2)) >> 1;
	iy = (int64_t)c->y * step_y;
	iy = (iy + (iy + 1 > -1 ? 1 : 2)) >> 1;

	ix += ax;
	iy += ay;

	v[3] = (uint32_t)(ix >> 20);
	v[4] = (uint32_t)(ix & 0xfffff);
	v[5] = (uint32_t)(iy >> 20);
	v[6] = (uint32_t)(iy & 0xfffff);
}
