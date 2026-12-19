/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Multi-frame HDR+-style burst fusion + Guided Filter Local Tone Mapping
 * for the Rubens photo source and native still requests.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include <libcamera/geometry.h>

namespace libcamera {

/* Fast parallel NV12 bilinear/area downsample for dual-stream software split. */
void rubensDownsampleNV12(const uint8_t *src, const Size &srcSize, unsigned int srcStride,
			  uint8_t *dst, const Size &dstSize, unsigned int dstStride);

/* CPU and Vulkan consume the same alignment. The reference frame is
 * first. Each tile has one source origin per remaining frame. */
struct RubensFusion {
	Size size;
	unsigned int stride;
	float invThreshold;
	std::vector<const uint8_t *> frames;
	std::vector<int> xs, ys;
	std::vector<float> winY, winUV;
	std::vector<Point> origins;
};

class RubensPhoto
{
public:
	RubensPhoto();
	~RubensPhoto();

	RubensPhoto(const RubensPhoto &) = delete;
	RubensPhoto &operator=(const RubensPhoto &) = delete;

	void start();
	void reset();

	/* The capture thread recycles a slot only after every snapshot drops it. */
	using Frame = std::vector<uint8_t>;
	using Burst = std::vector<std::shared_ptr<const Frame>>;

	bool pushFrame(const uint8_t *pixels, size_t totalBytes, const Size &size,
		       unsigned int stride, int exposureLines, int gain, bool forceReset);
	Burst snapshot() const;
	bool usedVulkan() const;

	bool fuseSnapshot(const Burst &frames,
			  const Size &size, unsigned int stride,
			  uint8_t *dstPixels, size_t totalBytes,
			  unsigned int dstStride);

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} /* namespace libcamera */
