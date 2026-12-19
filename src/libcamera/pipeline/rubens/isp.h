/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct cq;

int rubens_ccd_init(void);
int rubens_init_meta(void *meta, size_t size);

/* Sensor indices matching profiles.h and rubens_tuning_table[]. */
enum rubens_sensor {
	RUBENS_SENSOR_IMX582 = 0,
	RUBENS_SENSOR_IMX596 = 1,
	RUBENS_SENSOR_GC02M1 = 2,
	RUBENS_SENSOR_S5K4H7 = 3,
	RUBENS_SENSOR_COUNT = 4,
};

/* A metadata buffer belongs to one media request until requestDone. */
#define RUBENS_MAX_SLOTS 12
struct rubens_frame {
	uint32_t x, y, width, height;
	uint32_t out_w, out_h; /* CAM_YUV output size */
	unsigned int red, blue;
	unsigned int gain; /* sensor analogue gain, 1024 = 1x */
	unsigned int sensor; /* enum rubens_sensor */
};

void rubens_reset_frames(void);
void rubens_prepare_frame(unsigned int slot, int fd, const struct rubens_frame *frame);

int rubens_append(struct cq *cq, unsigned int reg, const uint32_t *src,
		  unsigned int n, unsigned int flags, unsigned int w, unsigned int h,
		  const struct rubens_frame *frame);

const uint32_t *rubens_sensor_dm(unsigned int w, unsigned int h);

unsigned int rubens_lsc_slot(unsigned int sensor, unsigned int red,
			     unsigned int blue, int previous);

int rubens_set_otp_lsc(unsigned int w, unsigned int h,
		       const uint8_t *raw, unsigned int len);

#ifdef __cplusplus
}
#endif
