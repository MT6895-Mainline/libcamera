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

void tap(f16vec4 v, f16vec4 c, float16_t space, float16_t steep,
         inout f16vec4 sum, inout f16vec4 weights) {
    f16vec4 d = v - c;
    f16vec4 u = min((d * float16_t(pc.yRange)) * d, float16_t(16.0));
    f16vec4 w = exp(-(space + u * (float16_t(1.0) + steep * u)));
    sum += v * w;
    weights += w;
}

f16vec4 bilateral(Row above, Row mid, Row below) {
    f16vec4 sum = mid.center, weights = f16vec4(1.0);
    float16_t nearSpace = float16_t(pc.ySpace);
    float16_t farSpace = float16_t(2.0 * pc.ySpace);
    /* Use pure Gaussian falloff when history is cold so single-frame noise drops cleanly. */
    const float16_t steep = float16_t(0.0);
    tap(above.left, mid.center, farSpace, steep, sum, weights);
    tap(above.center, mid.center, nearSpace, steep, sum, weights);
    tap(above.right, mid.center, farSpace, steep, sum, weights);
    tap(mid.left, mid.center, nearSpace, steep, sum, weights);
    tap(mid.right, mid.center, nearSpace, steep, sum, weights);
    tap(below.left, mid.center, farSpace, steep, sum, weights);
    tap(below.center, mid.center, nearSpace, steep, sum, weights);
    tap(below.right, mid.center, farSpace, steep, sum, weights);
    return mix(mid.center, sum / weights, float16_t(yStrength));
}

f16vec4 crossFilter(Row above, Row mid, Row below) {
    f16vec4 sum = mid.center, weights = f16vec4(1.0);
    const float16_t steep = float16_t(0.8);
    tap(above.center, mid.center, float16_t(0.0), steep, sum, weights);
    tap(mid.left, mid.center, float16_t(0.0), steep, sum, weights);
    tap(mid.right, mid.center, float16_t(0.0), steep, sum, weights);
    tap(below.center, mid.center, float16_t(0.0), steep, sum, weights);
    /* Suppress spatial blending across real edges on static tiles and let
     * temporal EMA carry noise reduction without softening sharpness. */
    f16vec4 grad = max(abs(mid.left - mid.right), abs(above.center - below.center));
    f16vec4 gu = min((grad * float16_t(pc.yRange)) * grad, float16_t(16.0));
    f16vec4 edgeKeep = smoothstep(float16_t(0.5), float16_t(3.5), gu);
    f16vec4 eff = float16_t(yStrength) * (float16_t(1.0) - float16_t(0.85) * edgeKeep);
    return mix(mid.center, sum / weights, eff);
}

/* Return the unmodified reference samples for chroma guidance. */
f16vec4 denoiseRow(uint age, int x, int y, Row above, Row mid, Row below, out bool moving) {
    int hx = x + pc.dx;
    int hy = y + pc.dy;
    f16vec4 prev = reset ? mid.center : unpackBytes(historyWord(hy * pc.stride + hx));
    f16vec4 spatial;
    f16vec4 motion = f16vec4(0.0);

    if (age >= 2u) {
        /* Keep range-weighted edge preservation on the fast path so
         * low-contrast textures and shadows are not flattened by a box blur. */
        spatial = crossFilter(above, mid, below);
        motion = max(abs(spatial - prev), abs(mid.center - prev) * float16_t(0.5));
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
