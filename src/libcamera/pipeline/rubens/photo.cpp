/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "photo.h"
#include "photo_vk.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <thread>
#include <vector>

#if defined(__ARM_NEON)
#include <arm_neon.h>
#endif

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

namespace libcamera {

LOG_DECLARE_CATEGORY(Rubens)

namespace {

float estimateNoise(const uint8_t *y, int w, int h, int stride)
{
	std::array<int, 64> hist{};
	int step = w >= 2400 ? 4 : 2;
	int total = 0;
	for (int r = 0; r + 1 < h; r += step) {
		const uint8_t *r0 = y + r * stride;
		const uint8_t *r1 = r0 + stride;
		for (int c = 0; c + 1 < w; c += step) {
			int d = std::abs((int(r0[c]) - int(r0[c + 1])) -
					 (int(r1[c]) - int(r1[c + 1])));
			hist[std::min(d, 63)]++;
			total++;
		}
	}
	int target = total / 2;
	int acc = 0, med = 2;
	for (int i = 0; i < 64; ++i) {
		acc += hist[i];
		if (acc >= target) {
			med = i;
			break;
		}
	}
	return std::max(med * 0.741f, 1.0f);
}

double sharpnessScore(const uint8_t *y, int w, int h, int stride)
{
	int y0 = h / 4, y1 = (h * 3) / 4;
	int x0 = w / 4, x1 = (w * 3) / 4;
	int step = w >= 2400 ? 4 : 2;
	double sum = 0.0, sum2 = 0.0;
	uint64_t n = 0;
	for (int r = std::max(y0, 1); r < std::min(y1, h - 1); r += step) {
		const uint8_t *row = y + r * stride;
		const uint8_t *up = row - stride;
		const uint8_t *dn = row + stride;
		for (int c = std::max(x0, 1); c < std::min(x1, w - 1); c += step) {
			int lap = 4 * int(row[c]) - int(up[c]) - int(dn[c]) -
				  int(row[c - 1]) - int(row[c + 1]);
			sum += lap;
			sum2 += double(lap) * lap;
			n++;
		}
	}
	if (!n)
		return 0.0;
	double mean = sum / n;
	return std::max(sum2 / n - mean * mean, 0.0);
}

void downsample2U8(const uint8_t *src, int w, int h, int stride,
		   std::vector<uint8_t> &dst, int &dw, int &dh)
{
	dw = w / 2;
	dh = h / 2;
	dst.resize(static_cast<size_t>(dw) * dh);
	for (int r = 0; r < dh; ++r) {
		const uint8_t *r0 = src + (r * 2) * stride;
		const uint8_t *r1 = r0 + stride;
		uint8_t *out = dst.data() + static_cast<size_t>(r) * dw;
		int c = 0;
#if defined(__ARM_NEON)
		for (; c + 8 <= dw; c += 8) {
			uint8x16_t a = vld1q_u8(r0 + c * 2);
			uint8x16_t b = vld1q_u8(r1 + c * 2);
			uint16x8_t sum = vaddq_u16(vpaddlq_u8(a), vpaddlq_u8(b));
			vst1_u8(out + c, vshrn_n_u16(sum, 2));
		}
#endif
		for (; c < dw; ++c) {
			int x = c * 2;
			out[c] = static_cast<uint8_t>((r0[x] + r0[x + 1] + r1[x] + r1[x + 1] + 2) >> 2);
		}
	}
}

inline uint32_t sadRowU8(const uint8_t *a, const uint8_t *b, int len)
{
	uint32_t sum = 0;
	int x = 0;
#if defined(__ARM_NEON)
	uint32x4_t acc = vdupq_n_u32(0);
	for (; x + 16 <= len; x += 16) {
		uint8x16_t d = vabdq_u8(vld1q_u8(a + x), vld1q_u8(b + x));
		acc = vpadalq_u16(acc, vpaddlq_u8(d));
	}
	sum = vaddvq_u32(acc);
#endif
	for (; x < len; ++x)
		sum += std::abs(int(a[x]) - int(b[x]));
	return sum;
}

void globalShift(const std::vector<uint8_t> &refD, const std::vector<uint8_t> &altD,
		 int dw, int dh, int &gdx, int &gdy)
{
	gdx = 0;
	gdy = 0;
	constexpr int cols = 8, rows = 6, patch = 32, maxS = 16;
	if (dw < 2 * maxS + patch + 4 || dh < 2 * maxS + patch + 4)
		return;
	uint32_t bestErr = UINT32_MAX;
	auto score = [&](int sx, int sy) -> uint32_t {
		uint32_t err = 0;
		for (int ry = 0; ry < rows; ++ry) {
			int py = maxS + ry * (dh - 2 * maxS - patch) / (rows - 1);
			for (int rx = 0; rx < cols; ++rx) {
				int px = maxS + rx * (dw - 2 * maxS - patch) / (cols - 1);
				for (int yy = 0; yy < patch; yy += 4) {
					const uint8_t *a = refD.data() + static_cast<size_t>(py + yy) * dw + px;
					const uint8_t *b = altD.data() + static_cast<size_t>(py + sy + yy) * dw + px + sx;
					err += sadRowU8(a, b, patch);
				}
			}
		}
		return err;
	};
	for (int sy = -maxS; sy <= maxS; sy += 4) {
		for (int sx = -maxS; sx <= maxS; sx += 4) {
			uint32_t e = score(sx, sy);
			if (e < bestErr) {
				bestErr = e;
				gdx = sx;
				gdy = sy;
			}
		}
	}
	int cx = gdx, cy = gdy;
	for (int sy = -2; sy <= 2; ++sy) {
		for (int sx = -2; sx <= 2; ++sx) {
			int nx = std::clamp(cx + sx, -maxS, maxS);
			int ny = std::clamp(cy + sy, -maxS, maxS);
			uint32_t e = score(nx, ny);
			if (e < bestErr) {
				bestErr = e;
				gdx = nx;
				gdy = ny;
			}
		}
	}
	gdx *= 2;
	gdy *= 2;
}

/* Fast O(W*H) separable box filter with edge clamping. */
void boxFilter(const std::vector<float> &src, std::vector<float> &tmp,
	       std::vector<float> &dst, int w, int h, int r)
{
	const float inv = 1.0f / float(2 * r + 1);
	tmp.resize(static_cast<size_t>(w) * h);
	dst.resize(static_cast<size_t>(w) * h);

	for (int y = 0; y < h; ++y) {
		const float *in = src.data() + static_cast<size_t>(y) * w;
		float *out = tmp.data() + static_cast<size_t>(y) * w;
		float sum = in[0] * float(r + 1);
		for (int i = 1; i <= r; ++i)
			sum += in[std::min(i, w - 1)];
		out[0] = sum * inv;
		for (int x = 1; x < w; ++x) {
			sum += in[std::min(x + r, w - 1)] - in[std::max(x - r - 1, 0)];
			out[x] = sum * inv;
		}
	}

	std::vector<float> colSum(w, 0.0f);
	for (int x = 0; x < w; ++x)
		colSum[x] = tmp[x] * float(r + 1);
	for (int i = 1; i <= r; ++i) {
		const float *row = tmp.data() + static_cast<size_t>(std::min(i, h - 1)) * w;
		for (int x = 0; x < w; ++x)
			colSum[x] += row[x];
	}
	for (int x = 0; x < w; ++x)
		dst[x] = colSum[x] * inv;
	for (int y = 1; y < h; ++y) {
		const float *addRow = tmp.data() + static_cast<size_t>(std::min(y + r, h - 1)) * w;
		const float *subRow = tmp.data() + static_cast<size_t>(std::max(y - r - 1, 0)) * w;
		float *out = dst.data() + static_cast<size_t>(y) * w;
		for (int x = 0; x < w; ++x) {
			colSum[x] += addRow[x] - subRow[x];
			out[x] = colSum[x] * inv;
		}
	}
}

/* Compute the low-frequency illumination base via a 4x-downsampled guided filter
 * (16x fewer pixels), then bilinearly upsample a/b so detail stays full-res sharp. */
struct GuidedScratch {
	std::vector<float> sub, sub2, tmp, meanI, meanII, a, b, meanA, meanB;
};

void guidedFilterFast(const float *img, std::vector<float> &baseOut,
		      int w, int h, int fullR, float eps, int numThreads,
		      GuidedScratch &sc)
{
	constexpr int s = 4;
	const int sw = std::max(w / s, 1);
	const int sh = std::max(h / s, 1);
	const int sr = std::max(fullR / s, 2);
	const size_t sn = static_cast<size_t>(sw) * sh;

	sc.sub.resize(sn);
	sc.sub2.resize(sn);
	sc.a.resize(sn);
	sc.b.resize(sn);
	for (int y = 0; y < sh; ++y) {
		int sy = std::min(y * s, h - 1);
		const float *inRow = img + static_cast<size_t>(sy) * w;
		float *sRow = sc.sub.data() + static_cast<size_t>(y) * sw;
		float *s2Row = sc.sub2.data() + static_cast<size_t>(y) * sw;
		for (int x = 0; x < sw; ++x) {
			float v = inRow[std::min(x * s, w - 1)];
			sRow[x] = v;
			s2Row[x] = v * v;
		}
	}

	boxFilter(sc.sub, sc.tmp, sc.meanI, sw, sh, sr);
	boxFilter(sc.sub2, sc.tmp, sc.meanII, sw, sh, sr);
	for (size_t i = 0; i < sn; ++i) {
		float var = std::max(sc.meanII[i] - sc.meanI[i] * sc.meanI[i], 0.0f);
		sc.a[i] = var / (var + eps);
		sc.b[i] = sc.meanI[i] - sc.a[i] * sc.meanI[i];
	}
	boxFilter(sc.a, sc.tmp, sc.meanA, sw, sh, sr);
	boxFilter(sc.b, sc.tmp, sc.meanB, sw, sh, sr);

	baseOut.resize(static_cast<size_t>(w) * h);
	const float invS = 1.0f / float(s);
	std::vector<int> x0s(w), x1s(w);
	std::vector<float> wxs(w);
	for (int x = 0; x < w; ++x) {
		float fx = std::clamp((x + 0.5f) * invS - 0.5f, 0.0f, float(sw - 1));
		x0s[x] = static_cast<int>(fx);
		x1s[x] = std::min(x0s[x] + 1, sw - 1);
		wxs[x] = fx - x0s[x];
	}

	std::vector<std::thread> pool;
	for (int t = 0; t < numThreads; ++t) {
		pool.emplace_back([&, t]() {
			for (int y = t; y < h; y += numThreads) {
				float fy = std::clamp((y + 0.5f) * invS - 0.5f, 0.0f, float(sh - 1));
				int y0 = static_cast<int>(fy);
				int y1 = std::min(y0 + 1, sh - 1);
				float wy = fy - y0;
				float iwy = 1.0f - wy;
				const float *ma0 = sc.meanA.data() + static_cast<size_t>(y0) * sw;
				const float *ma1 = sc.meanA.data() + static_cast<size_t>(y1) * sw;
				const float *mb0 = sc.meanB.data() + static_cast<size_t>(y0) * sw;
				const float *mb1 = sc.meanB.data() + static_cast<size_t>(y1) * sw;
				const float *inRow = img + static_cast<size_t>(y) * w;
				float *outRow = baseOut.data() + static_cast<size_t>(y) * w;
				for (int x = 0; x < w; ++x) {
					int x0 = x0s[x];
					int x1 = x1s[x];
					float wx = wxs[x];
					float iwx = 1.0f - wx;
					float ma = (ma0[x0] * iwx + ma0[x1] * wx) * iwy +
						   (ma1[x0] * iwx + ma1[x1] * wx) * wy;
					float mb = (mb0[x0] * iwx + mb0[x1] * wx) * iwy +
						   (mb1[x0] * iwx + mb1[x1] * wx) * wy;
					outRow[x] = std::clamp(ma * inRow[x] + mb, 0.0f, 1.0f);
				}
			}
		});
	}
	for (auto &th : pool)
		th.join();
}

inline float smoothstep(float e0, float e1, float x)
{
	float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
	return t * t * (3.0f - 2.0f * t);
}

} /* namespace */

struct RubensPhoto::Impl {
	size_t targetFrames = 4;
	Size size;
	unsigned int stride = 0;
	int lastExp = 0;
	int lastGain = 0;

	std::vector<std::shared_ptr<Frame>> framePool;
	Burst ring;
	std::vector<float> accY, wgtY, accU, accV, wgtUV;
	GuidedScratch gfScratch;
	std::unique_ptr<RubensVulkanFusion> gpu;
	bool usedVulkan = false;

	void mergeCpu(const RubensFusion &burst, int numThreads)
	{
		const auto &[s, srcStride, invThresh, frames, xs, ys, winY, winUV, origins] = burst;
		const int w = s.width, h = s.height, st = srcStride;
		const int uw = w / 2, uh = h / 2;
		const int tile = winY.size(), halfTile = tile / 2;
		const uint8_t *refY = frames[0];
		const uint8_t *refUV = refY + st * h;
		const size_t yCount = size_t(w) * h, uvCount = yCount / 4;
		std::array<float, 256> wienerLut;
		for (int i = 0; i < 256; ++i) {
			float d = i * invThresh;
			float d2 = d * d;
			wienerLut[i] = 1.0f / (1.0f + d2 * d2);
		}

		accY.assign(yCount, 0.f);
		accU.assign(uvCount, 0.f);
		accV.assign(uvCount, 0.f);
		wgtY.assign(yCount, 0.f);
		wgtUV.assign(uvCount, 0.f);

		/* Three disjoint row bands guarantee zero write races even on the clamped last row. */
		for (size_t phase = 0; phase < 3 && phase < ys.size(); ++phase) {
			auto worker = [&](int tid) {
				std::vector<float> mY(tile * tile), mW(tile * tile), pW(tile * tile);
				std::vector<float> mU(halfTile * halfTile), mV(halfTile * halfTile),
						   mWUV(halfTile * halfTile);

				for (size_t yi = phase + 3 * tid; yi < ys.size(); yi += 3 * numThreads) {
					int ty = ys[yi];
					for (size_t xi = 0; xi < xs.size(); ++xi) {
						int tx = xs[xi];
						size_t index = (yi * xs.size() + xi) * (frames.size() - 1);
						for (int y = 0; y < tile; ++y) {
							const uint8_t *row = refY + (ty + y) * st + tx;
							for (int x = 0; x < tile; ++x) {
								mY[y * tile + x] = row[x];
								mW[y * tile + x] = 1.0f;
							}
						}
						for (int y = 0; y < halfTile; ++y) {
							const uint8_t *row = refUV + (ty / 2 + y) * st + tx;
							for (int x = 0; x < halfTile; ++x) {
								mU[y * halfTile + x] = row[x * 2];
								mV[y * halfTile + x] = row[x * 2 + 1];
								mWUV[y * halfTile + x] = 1.0f;
							}
						}

						for (size_t n = 1; n < frames.size(); ++n) {
							const Point &origin = origins[index++];
							int ax0 = origin.x, ay0 = origin.y;
							for (int y = 0; y < tile; ++y) {
								const uint8_t *rP = refY + (ty + y) * st + tx;
								const uint8_t *aP = frames[n] + (ay0 + y) * st + ax0;
								float *my = mY.data() + y * tile;
								float *mw = mW.data() + y * tile;
								float *pwRow = pW.data() + y * tile;
								for (int x = 0; x < tile; ++x) {
									int av = aP[x];
									float pw = wienerLut[std::abs(av - int(rP[x]))];
									pwRow[x] = pw;
									my[x] += float(av) * pw;
									mw[x] += pw;
								}
							}

							int ux0 = ax0 / 2;
							int uy0 = ay0 / 2;
							for (int y = 0; y < halfTile; ++y) {
								const uint8_t *aUV = frames[n] + st * h + (uy0 + y) * st + ux0 * 2;
								const float *pw0 = pW.data() + (y * 2) * tile;
								const float *pw1 = pw0 + tile;
								for (int x = 0; x < halfTile; ++x) {
									float pw = (pw0[x * 2] + pw0[x * 2 + 1] +
										    pw1[x * 2] + pw1[x * 2 + 1]) * 0.25f;
									mU[y * halfTile + x] += float(aUV[x * 2]) * pw;
									mV[y * halfTile + x] += float(aUV[x * 2 + 1]) * pw;
									mWUV[y * halfTile + x] += pw;
								}
							}
						}

						for (int y = 0; y < tile; ++y) {
							float wy = winY[y];
							size_t rowOff = static_cast<size_t>(ty + y) * w + tx;
							for (int x = 0; x < tile; ++x) {
								float ww = wy * winY[x];
								accY[rowOff + x] += (mY[y * tile + x] / mW[y * tile + x]) * ww;
								wgtY[rowOff + x] += ww;
							}
						}
						for (int y = 0; y < halfTile; ++y) {
							float wy = winUV[y];
							size_t rowOff = static_cast<size_t>(ty / 2 + y) * uw + tx / 2;
							for (int x = 0; x < halfTile; ++x) {
								float ww = wy * winUV[x];
								float inv = 1.0f / mWUV[y * halfTile + x];
								accU[rowOff + x] += (mU[y * halfTile + x] * inv) * ww;
								accV[rowOff + x] += (mV[y * halfTile + x] * inv) * ww;
								wgtUV[rowOff + x] += ww;
							}
						}
					}
				}
			};

			std::vector<std::thread> pool;
			for (int t = 0; t < numThreads; ++t)
				pool.emplace_back(worker, t);
			for (auto &th : pool)
				th.join();
		}

		{
			std::vector<std::thread> normPool;
			for (int t = 0; t < numThreads; ++t) {
				normPool.emplace_back([&, t]() {
					for (int r = t; r < h; r += numThreads) {
						size_t off = static_cast<size_t>(r) * w;
						for (int c = 0; c < w; ++c) {
							size_t i = off + c;
							accY[i] = std::clamp((accY[i] / std::max(wgtY[i], 1e-6f)) * (1.0f / 255.0f), 0.0f, 1.0f);
						}
					}
					for (int r = t; r < uh; r += numThreads) {
						size_t off = static_cast<size_t>(r) * uw;
						for (int c = 0; c < uw; ++c) {
							size_t i = off + c;
							float inv = 1.0f / std::max(wgtUV[i], 1e-6f);
							accU[i] *= inv;
							accV[i] *= inv;
						}
					}
				});
			}
			for (auto &th : normPool)
				th.join();
		}
	}

	void fuseAndToneFrom(const Burst &frames,
			     int count, const Size &s, unsigned int srcSt,
			     uint8_t *dstPixels, unsigned int dstSt)
	{
		const auto t0 = std::chrono::steady_clock::now();
		const int w = s.width;
		const int h = s.height;
		const int st = srcSt;
		const size_t srcYBytes = static_cast<size_t>(st) * h;
		const size_t dstYBytes = static_cast<size_t>(dstSt) * h;
		const int uw = w / 2;
		const int uh = h / 2;
		const int tile = (w >= 2400) ? 128 : 64;
		const int step = tile / 2;
		const int halfTile = tile / 2;
		const int coarseRad = (w >= 2400) ? 8 : 6;
		const int fineRad = 2;

		/* 1. Select sharpest frame and drop motion-blurred frames. */
		std::vector<double> scores(count);
		for (int i = 0; i < count; ++i)
			scores[i] = sharpnessScore(frames[i]->data(), w, h, st);
		int refIdx = static_cast<int>(
			std::max_element(scores.begin(), scores.end()) - scores.begin());
		double bestScore = scores[refIdx];
		std::vector<int> alts;
		for (int i = 0; i < count; ++i) {
			if (i != refIdx && scores[i] >= 0.85 * bestScore)
				alts.push_back(i);
		}

		const uint8_t *refY = frames[refIdx]->data();
		const uint8_t *refUV = refY + srcYBytes;
		const float sigma = estimateNoise(refY, w, h, st);
		const float invThresh = 1.0f / std::max(2.6f * sigma, 1.0f);
		std::vector<uint8_t> refD;
		int dw = 0, dh = 0;
		if (!alts.empty())
			downsample2U8(refY, w, h, st, refD, dw, dh);

		struct AltInfo {
			const uint8_t *y;
			std::vector<uint8_t> d;
			int gdx;
			int gdy;
		};
		const int numThreads = std::clamp<int>(
			std::thread::hardware_concurrency(), 1, 4);
		std::vector<AltInfo> altList(alts.size());
		if (!alts.empty()) {
			std::vector<std::thread> prep;
			for (int t = 0; t < numThreads; ++t) {
				prep.emplace_back([&, t]() {
					for (size_t i = t; i < alts.size(); i += numThreads) {
						const uint8_t *ay = frames[alts[i]]->data();
						altList[i].y = ay;
						int adw = 0, adh = 0;
						downsample2U8(ay, w, h, st, altList[i].d, adw, adh);
						globalShift(refD, altList[i].d, dw, dh,
							    altList[i].gdx, altList[i].gdy);
					}
				});
			}
			for (auto &th : prep)
				th.join();
		}

		const auto t1 = std::chrono::steady_clock::now();

		/* 2. Half-overlapped Hann-windowed tile alignment and robust merge. */
		const size_t yCount = static_cast<size_t>(w) * h;
		const size_t uvCount = static_cast<size_t>(uw) * uh;
		const float *merged = nullptr;
		auto aligned = t1;
		if (altList.empty() || w < tile || h < tile) {
			accY.resize(yCount);
			accU.resize(uvCount);
			accV.resize(uvCount);
			for (int r = 0; r < h; ++r) {
				const uint8_t *src = refY + r * st;
				float *out = accY.data() + static_cast<size_t>(r) * w;
				for (int c = 0; c < w; ++c)
					out[c] = src[c] * (1.0f / 255.0f);
			}
			for (int r = 0; r < uh; ++r) {
				const uint8_t *src = refUV + r * st;
				for (int c = 0; c < uw; ++c) {
					size_t idx = static_cast<size_t>(r) * uw + c;
					accU[idx] = src[c * 2];
					accV[idx] = src[c * 2 + 1];
				}
			}
		} else {
			RubensFusion burst{};
			burst.size = s;
			burst.stride = srcSt;
			burst.invThreshold = invThresh;
			burst.frames.push_back(refY);
			for (const auto &alt : altList)
				burst.frames.push_back(alt.y);
			auto hann = [](int n) {
				std::vector<float> window(n);
				for (int i = 0; i < n; ++i)
					window[i] = 0.5f - 0.5f * std::cos(2.f * float(M_PI) * (i + 1) / (n + 1));
				return window;
			};
			burst.winY = hann(tile);
			burst.winUV = hann(halfTile);
			auto axis = [&](int extent) {
				std::vector<int> positions;
				for (int i = 0; i < extent - tile; i += step)
					positions.push_back(i);
				positions.push_back(extent - tile);
				return positions;
			};
			burst.xs = axis(w);
			burst.ys = axis(h);

			/* Both backends use the same bounded NEON search, including
			 * odd-pixel matches and the final clamped tile at each edge. */
			auto match = [&](const AltInfo &alt, int tx, int ty) {
				int bestDx = alt.gdx;
				int bestDy = alt.gdy;
				uint32_t bestErr = UINT32_MAX;

				/* NEON-accelerated 2-stage coarse SAD on 2x downsampled plane */
				int dy0 = ty / 2, dx0 = tx / 2;
				auto coarseSad = [&](int sx, int sy) -> uint32_t {
					int yy = dy0 + alt.gdy / 2 + sy;
					int xx = dx0 + alt.gdx / 2 + sx;
					if (yy < 0 || yy + halfTile > dh ||
					    xx < 0 || xx + halfTile > dw)
						return UINT32_MAX;
					uint32_t err = 0;
					for (int y = 0; y < halfTile; y += 4) {
						err += sadRowU8(
							refD.data() + static_cast<size_t>(dy0 + y) * dw + dx0,
							alt.d.data() + static_cast<size_t>(yy + y) * dw + xx,
							halfTile);
					}
					return err;
				};
				int csx = 0, csy = 0;
				for (int sy = -coarseRad; sy <= coarseRad; sy += 4) {
					for (int sx = -coarseRad; sx <= coarseRad; sx += 4) {
						uint32_t err = coarseSad(sx, sy);
						if (err < bestErr) {
							bestErr = err;
							csx = sx;
							csy = sy;
						}
					}
				}
				int rsx = csx, rsy = csy;
				for (int sy = csy - 2; sy <= csy + 2; sy += 2) {
					for (int sx = csx - 2; sx <= csx + 2; sx += 2) {
						if (sx == csx && sy == csy)
							continue;
						uint32_t err = coarseSad(sx, sy);
						if (err < bestErr) {
							bestErr = err;
							rsx = sx;
							rsy = sy;
						}
					}
				}
				bestDx = alt.gdx + rsx * 2;
				bestDy = alt.gdy + rsy * 2;

				/* Fine refinement at full resolution */
				int cx = bestDx, cy = bestDy;
				bestErr = UINT32_MAX;
				for (int sy = -fineRad; sy <= fineRad; ++sy) {
					int yy = ty + cy + sy;
					if (yy < 0 || yy + tile > h)
						continue;
					for (int sx = -fineRad; sx <= fineRad; ++sx) {
						int xx = tx + cx + sx;
						if (xx < 0 || xx + tile > w)
							continue;
						uint32_t err = 0;
						for (int y = 0; y < tile; y += 8) {
							err += sadRowU8(
								refY + (ty + y) * st + tx,
								alt.y + (yy + y) * st + xx,
								tile);
						}
						if (err < bestErr) {
							bestErr = err;
							bestDx = cx + sx;
							bestDy = cy + sy;
						}
					}
				}

				int ay0 = std::clamp(ty + bestDy, 0, h - tile);
				int ax0 = std::clamp(tx + bestDx, 0, w - tile);
				return Point(ax0, ay0);
			};
			const auto &xs = burst.xs, &ys = burst.ys;
			burst.origins.resize(xs.size() * ys.size() * altList.size());
			std::vector<std::thread> workers;
			for (int t = 0; t < numThreads; ++t) {
				workers.emplace_back([&, t]() {
					for (size_t y = t; y < ys.size(); y += numThreads) {
						size_t index = y * xs.size() * altList.size();
						for (int x : xs)
							for (const auto &alt : altList)
								burst.origins[index++] = match(alt, x, ys[y]);
					}
				});
			}
			for (auto &worker : workers)
				worker.join();
			aligned = std::chrono::steady_clock::now();

			const char *backend = utils::secure_getenv("RUBENS_PHOTO_BACKEND");
			if (backend ? !std::strcmp(backend, "vulkan") : w >= 2400) {
				if (!gpu)
					gpu = std::make_unique<RubensVulkanFusion>();
				merged = gpu->merge(burst);
			}
			if (!merged)
				mergeCpu(burst, numThreads);
		}

		usedVulkan = merged != nullptr;
		const float *yn = merged ? merged : accY.data();
		const float *outU = merged ? yn + yCount : accU.data();
		const float *outV = merged ? outU + uvCount : accV.data();
		const auto t2 = std::chrono::steady_clock::now();

		/* 3. Fast 4x-downsampled Guided Filter LTM (reuse luma weights for the base). */
		std::vector<float> &base = wgtY;
		const int fullR = std::max(w / 34, 48);
		guidedFilterFast(yn, base, w, h, fullR, 0.025f, numThreads, gfScratch);

		std::array<uint32_t, 256> hist{};
		const size_t hStep = w >= 2400 ? 16 : 4;
		uint64_t totalHist = 0;
		for (size_t i = 0; i < yCount; i += hStep) {
			hist[std::clamp(int(base[i] * 255.0f + 0.5f), 0, 255)]++;
			totalHist++;
		}
		auto pct = [&](double p) -> float {
			uint64_t target = static_cast<uint64_t>(totalHist * p);
			uint64_t acc = 0;
			for (int i = 0; i < 256; ++i) {
				acc += hist[i];
				if (acc >= target)
					return float(i) / 255.0f;
			}
			return 1.0f;
		};
		float bp = std::min(pct(0.015) * 0.90f, 0.14f);
		float wp = std::min(std::max(pct(0.996), 0.78f) + 0.03f, 1.0f);
		float invSpan = 1.0f / std::max(wp - bp, 0.2f);
		float medBase = std::clamp((pct(0.5) - bp) * invSpan, 0.0f, 1.0f);
		float gamma = (medBase < 0.25f) ? std::clamp(0.92f + 0.32f * medBase, 0.92f, 1.0f) : 1.0f;
		const float detailCoring = std::max(sigma * 0.8f / 255.0f, 0.010f);

		std::array<float, 1024> gammaLut;
		const bool useGamma = gamma < 1.0f;
		if (useGamma) {
			for (int i = 0; i < 1024; ++i)
				gammaLut[i] = std::pow(float(i) * (1.0f / 1023.0f), gamma);
		}

		/* Process two luma rows and their chroma together. Match the
		 * balanced preview's saturation mask on pre-tone luma, avoiding
		 * another full-size Y plane and a second thread launch. */
		uint8_t *dstUV = dstPixels + dstYBytes;
		std::vector<std::thread> pool;
		for (int t = 0; t < numThreads; ++t) {
			pool.emplace_back([&, t]() {
				for (int r = t; r < uh; r += numThreads) {
					const size_t row = static_cast<size_t>(2 * r) * w;
					for (int dy = 0; dy < 2; ++dy) {
						uint8_t *dst = dstPixels + static_cast<size_t>(2 * r + dy) * dstSt;
						for (int c = 0; c < w; ++c) {
							size_t i = row + dy * w + c;
							float bs = std::clamp((base[i] - bp) * invSpan, 0.0f, 1.0f);
							float sc = bs * bs * (3.0f - 2.0f * bs);
							float bm = std::clamp(bs * 0.55f + sc * 0.45f, 0.0f, 1.0f);
							if (useGamma)
								bm = gammaLut[static_cast<int>(bm * 1023.0f + 0.5f)];
							float detail = yn[i] - base[i];
							float gate = smoothstep(detailCoring, detailCoring * 2.5f, std::abs(detail));
							float dGain = 1.0f + 0.25f * gate;
							dst[c] = static_cast<uint8_t>(
								std::clamp((bm + detail * dGain) * 255.0f + 0.5f, 0.0f, 255.0f));
						}
					}
					uint8_t *dst = dstUV + static_cast<size_t>(r) * dstSt;
					for (int c = 0; c < uw; ++c) {
						const size_t i = static_cast<size_t>(r) * uw + c;
						const size_t j = row + 2 * c;
						float ym = (yn[j] + yn[j + 1] + yn[j + w] + yn[j + w + 1]) * (255.f / 4);
						float mask = smoothstep(14.0f, 48.0f, ym) *
							     (1.0f - 0.5f * smoothstep(210.0f, 250.0f, ym));
						float scale = 1.0f + 0.13f * mask;
						dst[2 * c] = std::clamp(128.5f + (outU[i] - 128.f) * scale, 0.f, 255.f);
						dst[2 * c + 1] = std::clamp(128.5f + (outV[i] - 128.f) * scale, 0.f, 255.f);
					}
				}
			});
		}
		for (auto &th : pool)
			th.join();

		const auto t3 = std::chrono::steady_clock::now();
		auto ms = [](auto a, auto b) {
			return std::chrono::duration_cast<std::chrono::milliseconds>(b - a).count();
		};
		LOG(Rubens, Info) << "Photo burst " << w << "x" << h
				  << " fused " << (altList.size() + 1) << "/" << count
				  << " frames (sigma=" << sigma << ") in " << ms(t0, t3)
				  << " ms (prep=" << ms(t0, t1)
				  << " align=" << ms(t1, aligned)
				  << (usedVulkan ? " vulkan=" : " cpu=") << ms(aligned, t2)
				  << " ltm=" << ms(t2, t3) << ")";
	}
};

RubensPhoto::RubensPhoto()
	: impl_(std::make_unique<Impl>())
{
}

RubensPhoto::~RubensPhoto() = default;

void RubensPhoto::start()
{
	reset();
	if (const char *env = utils::secure_getenv("RUBENS_PHOTO_FRAMES"))
		impl_->targetFrames = std::clamp(std::atoi(env), 2, 12);
	impl_->ring.reserve(impl_->targetFrames);
	LOG(Rubens, Info) << "Photo burst history: " << impl_->targetFrames << " frames";
}

void RubensPhoto::reset()
{
	/* Release full-resolution history and fusion scratch on stream stop. */
	*impl_ = Impl{};
}

void rubensDownsampleNV12(const uint8_t *src, const Size &srcSize, unsigned int srcStride,
			  uint8_t *dst, const Size &dstSize, unsigned int dstStride)
{
	const int sw = srcSize.width, sh = srcSize.height;
	const int dw = dstSize.width, dh = dstSize.height;
	if (!src || !dst || sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0)
		return;

	const size_t srcYBytes = static_cast<size_t>(srcStride) * sh;
	const size_t dstYBytes = static_cast<size_t>(dstStride) * dh;
	if (sw == dw && sh == dh) {
		for (int r = 0; r < sh; ++r)
			std::memcpy(dst + static_cast<size_t>(r) * dstStride,
				    src + static_cast<size_t>(r) * srcStride, dw);
		for (int r = 0; r < sh / 2; ++r)
			std::memcpy(dst + dstYBytes + static_cast<size_t>(r) * dstStride,
				    src + srcYBytes + static_cast<size_t>(r) * srcStride, dw);
		return;
	}

	const int numThreads = std::clamp<int>(std::thread::hardware_concurrency(), 1, 4);
	/* Precompute horizontal bilinear coordinates in Q8 fixed point. */
	std::vector<int> lx0(dw), lwx(dw);
	for (int x = 0; x < dw; ++x) {
		float fx = (x + 0.5f) * (float(sw) / dw) - 0.5f;
		fx = std::clamp(fx, 0.0f, float(sw - 1));
		int x0 = static_cast<int>(fx);
		lx0[x] = std::min(x0, sw - 2);
		lwx[x] = static_cast<int>((fx - lx0[x]) * 256.0f + 0.5f);
	}
	const int suw = sw / 2, duw = dw / 2;
	const int suh = sh / 2, duh = dh / 2;
	std::vector<int> cx0(duw), cwx(duw);
	for (int x = 0; x < duw; ++x) {
		float fx = (x + 0.5f) * (float(suw) / duw) - 0.5f;
		fx = std::clamp(fx, 0.0f, float(suw - 1));
		int x0 = static_cast<int>(fx);
		cx0[x] = std::min(x0, suw - 2);
		cwx[x] = static_cast<int>((fx - cx0[x]) * 256.0f + 0.5f);
	}

	const uint8_t *srcUV = src + srcYBytes;
	uint8_t *dstUV = dst + dstYBytes;
	std::vector<std::thread> pool;
	for (int t = 0; t < numThreads; ++t) {
		pool.emplace_back([&, t]() {
			for (int y = t; y < dh; y += numThreads) {
				float fy = (y + 0.5f) * (float(sh) / dh) - 0.5f;
				fy = std::clamp(fy, 0.0f, float(sh - 1));
				int y0 = std::min(static_cast<int>(fy), sh - 2);
				int wy = static_cast<int>((fy - y0) * 256.0f + 0.5f);
				int iwy = 256 - wy;
				const uint8_t *r0 = src + static_cast<size_t>(y0) * srcStride;
				const uint8_t *r1 = r0 + srcStride;
				uint8_t *out = dst + static_cast<size_t>(y) * dstStride;
				for (int x = 0; x < dw; ++x) {
					int x0 = lx0[x];
					int wx = lwx[x];
					int iwx = 256 - wx;
					int top = r0[x0] * iwx + r0[x0 + 1] * wx;
					int bot = r1[x0] * iwx + r1[x0 + 1] * wx;
					out[x] = static_cast<uint8_t>((top * iwy + bot * wy + 32768) >> 16);
				}
			}
			for (int y = t; y < duh; y += numThreads) {
				float fy = (y + 0.5f) * (float(suh) / duh) - 0.5f;
				fy = std::clamp(fy, 0.0f, float(suh - 1));
				int y0 = std::min(static_cast<int>(fy), suh - 2);
				int wy = static_cast<int>((fy - y0) * 256.0f + 0.5f);
				int iwy = 256 - wy;
				const uint8_t *r0 = srcUV + static_cast<size_t>(y0) * srcStride;
				const uint8_t *r1 = r0 + srcStride;
				uint8_t *out = dstUV + static_cast<size_t>(y) * dstStride;
				for (int x = 0; x < duw; ++x) {
					int x0 = cx0[x] * 2;
					int wx = cwx[x];
					int iwx = 256 - wx;
					int ut = r0[x0] * iwx + r0[x0 + 2] * wx;
					int ub = r1[x0] * iwx + r1[x0 + 2] * wx;
					int vt = r0[x0 + 1] * iwx + r0[x0 + 3] * wx;
					int vb = r1[x0 + 1] * iwx + r1[x0 + 3] * wx;
					out[x * 2] = static_cast<uint8_t>((ut * iwy + ub * wy + 32768) >> 16);
					out[x * 2 + 1] = static_cast<uint8_t>((vt * iwy + vb * wy + 32768) >> 16);
				}
			}
		});
	}
	for (auto &th : pool)
		th.join();
}

bool RubensPhoto::pushFrame(const uint8_t *pixels, size_t totalBytes, const Size &size,
			    unsigned int stride, int exposureLines, int gain, bool forceReset)
{
	if (!pixels || !size.width || !size.height || stride < size.width ||
	    (size.width & 1u) || (size.height & 1u))
		return false;

	const size_t bytes = static_cast<size_t>(stride) * size.height * 3 / 2;
	if (totalBytes < bytes)
		return false;

	if (impl_->size != size || impl_->stride != stride) {
		impl_->size = size;
		impl_->stride = stride;
		impl_->framePool.clear();
		forceReset = true;
	}
	auto changed = [](int a, int b, float ratio) {
		return a > 0 && b > 0 && std::max(a, b) > ratio * std::min(a, b);
	};
	if (forceReset || changed(gain, impl_->lastGain, 1.35f) ||
	    changed(exposureLines, impl_->lastExp, 1.50f))
		impl_->ring.clear();
	impl_->lastExp = exposureLines;
	impl_->lastGain = gain;

	/* Keep the latest frames in order. The pool is the sole producer.
	 * Only unreferenced slots may be reused while the worker reads a burst. */
	if (impl_->ring.size() == impl_->targetFrames)
		impl_->ring.erase(impl_->ring.begin());
	auto &pool = impl_->framePool;
	auto slot = std::find_if(pool.begin(), pool.end(),
				 [](const auto &p) { return p.use_count() == 1; });
	if (slot == pool.end()) {
		pool.push_back(std::make_shared<Frame>(bytes));
		slot = std::prev(pool.end());
	}
	std::memcpy((*slot)->data(), pixels, bytes);
	impl_->ring.push_back(*slot);
	return true;
}

RubensPhoto::Burst RubensPhoto::snapshot() const
{
	return impl_->ring;
}

bool RubensPhoto::usedVulkan() const
{
	return impl_->usedVulkan;
}

bool RubensPhoto::fuseSnapshot(const Burst &frames,
			       const Size &size, unsigned int stride,
			       uint8_t *dstPixels, size_t totalBytes,
			       unsigned int dstStride)
{
	if (frames.empty() || !dstPixels || !size.width || !size.height ||
	    stride < size.width || dstStride < size.width ||
	    (size.width & 1u) || (size.height & 1u))
		return false;
	const size_t dstBytes = static_cast<size_t>(dstStride) * size.height +
				static_cast<size_t>(dstStride) * (size.height / 2);
	if (totalBytes < dstBytes)
		return false;
	for (const auto &frame : frames)
		if (!frame || frame->size() < size_t(stride) * size.height * 3 / 2)
			return false;

	impl_->fuseAndToneFrom(frames, static_cast<int>(frames.size()),
			       size, stride, dstPixels, dstStride);
	return true;
}

} /* namespace libcamera */
