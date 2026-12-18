/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct cq;

int rubens_ccd_init(void);

/* A metadata buffer belongs to one media request until requestDone. */
#define RUBENS_MAX_SLOTS 12
struct rubens_frame {
	uint32_t x, y, width, height;
	unsigned int red, blue;
	unsigned int gain; /* sensor analogue gain, 1024 = 1x */
};

void rubens_reset_frames(void);
void rubens_prepare_frame(unsigned int slot, int fd, const struct rubens_frame *frame);

int rubens_append(struct cq *cq, unsigned int reg, const uint32_t *src,
		  unsigned int n, unsigned int flags, unsigned int w, unsigned int h,
		  const struct rubens_frame *frame);

const uint32_t *rubens_sensor_dm(unsigned int w, unsigned int h);

int rubens_set_otp_lsc(unsigned int w, unsigned int h,
		       const uint8_t *raw, unsigned int len);

#ifdef __cplusplus
}
#endif
