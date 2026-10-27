/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Start the in-process CCD composer: open /dev/mtk_ccd, allocate the servant
 * buffer and start the master/worker threads that answer the CREATE, CONFIG,
 * FRAME and DESTROY events.  Returns 0 on success, negative errno otherwise.
 */
int ccd_init(void);

/*
 * Digital zoom: select the crop window that the CAM_YUV scaler feeds to the
 * output.  The rectangle is in the full-resolution input grid (the sensor
 * frame); a zero width or height restores the full frame.  Only the scaler
 * geometry changes - the stream size stays what the pipeline negotiated.
 */
void xccd_set_crop(unsigned int x, unsigned int y, unsigned int w, unsigned int h,
		    unsigned int array_w, unsigned int array_h);

#ifdef __cplusplus
}
#endif
