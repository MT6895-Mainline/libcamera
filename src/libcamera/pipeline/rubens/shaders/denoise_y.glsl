/* SPDX-License-Identifier: LGPL-2.1-or-later */

struct Row {
    f16vec4 left;
    f16vec4 center;
    f16vec4 right;
};

Row loadRow(int x, int y) {
    int idx = (clamp(y, 0, pc.height - 1) * pc.stride + x) >> 2;
    f16vec4 c = unpackBytes(currWords[idx]);
    if (x + 4 > pc.width)
        c.zw = c.yy;
    float16_t l = x == 0 ? c.x :
        float16_t(currWords[idx - 1] >> 24);
    float16_t r = x + 4 >= pc.width ? c.w :
        float16_t(currWords[idx + 1] & 255u);
    return Row(f16vec4(l, c.xyz), c, f16vec4(c.yzw, r));
}

void tap(f16vec4 v, f16vec4 c, float16_t space, inout f16vec4 sum, inout f16vec4 weights) {
    f16vec4 d = v - c;
    f16vec4 w = float16_t(1.0) / (space + d * d * float16_t(pc.yRange));
    sum += v * w;
    weights += w;
}

f16vec4 bilateral(Row above, Row mid, Row below) {
    f16vec4 sum = mid.center, weights = f16vec4(1.0);
    float16_t nearWeight = float16_t(1.0 + pc.ySpace);
    float16_t farWeight = float16_t(1.0 + 2.0 * pc.ySpace);
    tap(above.left, mid.center, farWeight, sum, weights);
    tap(above.center, mid.center, nearWeight, sum, weights);
    tap(above.right, mid.center, farWeight, sum, weights);
    tap(mid.left, mid.center, nearWeight, sum, weights);
    tap(mid.right, mid.center, nearWeight, sum, weights);
    tap(below.left, mid.center, farWeight, sum, weights);
    tap(below.center, mid.center, nearWeight, sum, weights);
    tap(below.right, mid.center, farWeight, sum, weights);
    return mix(mid.center, sum / weights, float16_t(yStrength));
}

/* Return the unmodified reference samples for chroma guidance. */
f16vec4 denoiseRow(uint age, int x, int y, Row above, Row mid, Row below, out bool moving) {
    int hx = x + pc.dx;
    int hy = y + pc.dy;
    f16vec4 prev = reset ? mid.center : unpackBytes(historyWord(hy * pc.stride + hx));
    f16vec4 spatial;
    f16vec4 motion = f16vec4(0.0);

    if (age >= 2u) {
        f16vec4 avg = (above.center + below.center + mid.left + mid.right + mid.center) * float16_t(0.2);
        f16vec4 grad = max(abs(mid.left - mid.right), abs(above.center - below.center));
        f16vec4 edge = max(grad, float16_t(2.0) * abs(avg - mid.center));
        f16vec4 keep = smoothstep(float16_t(2.3 * yHi), float16_t(4.0 * yHi), edge);
        /* A five-tap cross can reverse the contrast of alternating pixels.
         * Protect coherent high frequencies across the packed word, but
         * keep suppressing isolated outliers. */
        f16vec4 detail = mid.center - avg;
        float16_t pattern = abs((detail.x - detail.y) + (detail.z - detail.w))
                          - abs(detail.x - detail.z) - abs(detail.y - detail.w);
        keep = max(keep, smoothstep(float16_t(2.0 * yHi), float16_t(4.0 * yHi), pattern));
        spatial = mix(mid.center, avg, float16_t(0.90 * yStrength) * (float16_t(1.0) - keep));
        /* An edge protected above must not vote against its own history. */
        f16vec4 guide = mix(avg, mid.center, keep);
        motion = max(abs(guide - prev), abs(mid.center - prev) * float16_t(0.5));
    } else {
        spatial = bilateral(above, mid, below);
        if (!reset) {
            /* Keep the stronger directional response at a moving edge. */
            float16_t l = historyByte(hy * pc.stride + max(hx - 1, 0));
            float16_t r = historyByte(hy * pc.stride + min(hx + 4, pc.width - 1));
            int up = max(hy - 1, 0) * pc.stride + hx;
            int down = min(hy + 1, pc.height - 1) * pc.stride + hx;
            f16vec4 dh = (mid.left - f16vec4(l, prev.xyz)) + (mid.center - prev)
                       + (mid.right - f16vec4(prev.yzw, r));
            f16vec4 dv = (above.center - unpackBytes(historyWord(up))) + (mid.center - prev)
                       + (below.center - unpackBytes(historyWord(down)));
            motion = max(abs(dh), abs(dv)) * float16_t(1.0 / 3.0);
        }
    }

    moving = motion.x > float16_t(0.75 * yHi);
    /* Bound old values by the variation along the flatter axis. */
    f16vec4 tolerance = min(abs(mid.left - mid.center) + abs(mid.right - mid.center),
                            abs(above.center - mid.center) + abs(below.center - mid.center));
    f16vec4 history = clamp(prev, spatial - tolerance, spatial + tolerance);
    vec4 blend = smoothstep(0.68 * yHi, yHi, vec4(motion));
    vec4 alpha = mix(vec4(pc.yAlpha), vec4(1.0), blend);
    vec4 result = reset ? vec4(spatial) : mix(vec4(history), vec4(spatial), alpha);
    outWords[(y * pc.stride + x) >> 2] = packUnorm4x8(result / 255.0);
    return prev;
}
