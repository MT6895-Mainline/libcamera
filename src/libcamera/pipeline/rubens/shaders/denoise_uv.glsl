/* SPDX-License-Identifier: LGPL-2.1-or-later */

shared f16vec3 sCurr[20][20]; /* U, V and mean luma in each 2x2 cell */

uint pairAt(int index) {
    return (currWords[index >> 2] >> ((index & 3) * 8)) & 65535u;
}

/* Load the two-sample border of the 16x16 chroma tile. First the four
 * full rows, then two columns at either side of the remaining 16 rows. */
void loadBorder() {
    ivec2 base = ivec2(gl_WorkGroupID.xy) * 16 - 2;
    for (int i = int(gl_LocalInvocationIndex); i < 144; i += 128) {
        int x, y;
        if (i < 80) {
            x = i % 20;
            y = i / 20 + (i >= 40 ? 16 : 0);
        } else {
            x = i % 4 + (i % 4 >= 2 ? 16 : 0);
            y = (i - 80) / 4 + 2;
        }
        int ux = clamp(base.x + x, 0, pc.width / 2 - 1);
        int uy = clamp(base.y + y, 0, pc.height / 2 - 1);
        uint uv = pairAt(pc.uvOffset + uy * pc.stride + 2 * ux);
        int pos = 2 * (uy * pc.stride + ux);
        uint top = pairAt(pos);
        uint bottom = pairAt(pos + pc.stride);
        uint sum = (top & 255u) + (top >> 8) + (bottom & 255u) + (bottom >> 8);
        sCurr[y][x] = f16vec3(uv & 255u, uv >> 8, float(sum) * 0.25);
    }
}

vec2 bilateral(int cx, int cy, f16vec3 c) {
    f16vec2 sum = c.xy;
    float16_t wsum = float16_t(1.0);
    float16_t ks = float16_t(pc.uvSpace);
    float16_t ky = float16_t(pc.uvLuma);
    float16_t kc = float16_t(pc.uvRange);

    for (int dy = -2; dy <= 2; ++dy) {
        float16_t ds2 = float16_t(dy * dy) * ks;
        for (int dx = -2; dx <= 2; ++dx) {
            if (dx == 0 && dy == 0)
                continue;
            f16vec3 s = sCurr[cy + dy][cx + dx];
            float16_t dyL = s.z - c.z;
            f16vec2 dC = s.xy - c.xy;
            float16_t w = float16_t(1.0) /
                (float16_t(1.0) + ds2 + float16_t(dx * dx) * ks + dyL * dyL * ky + dot(dC * kc, dC));
            sum += s.xy * w;
            wsum += w;
        }
    }

    return mix(vec2(c.xy), vec2(sum / wsum), uvStrength);
}

uint filterUV(int cx, int cy, uint age, vec3 prev) {
    f16vec3 c = sCurr[cy][cx];
    vec3 l = vec3(sCurr[cy][cx - 1]);
    vec3 r = vec3(sCurr[cy][cx + 1]);
    vec3 u = vec3(sCurr[cy - 1][cx]);
    vec3 d = vec3(sCurr[cy + 1][cx]);
    vec3 avg = (l + r + u + d + vec3(c)) * 0.2;
    vec3 diff = abs(avg - prev);
    float motion = max(max(diff.x, diff.y), diff.z);

    vec2 spatial;
    if (age >= 2u) {
        vec3 grad = max(max(abs(l - r), abs(u - d)), 2.0 * abs(avg - vec3(c)));
        float edge = max(max(grad.x, grad.y), 1.5 * grad.z);
        float keep = smoothstep(2.3 * uvHi, 4.0 * uvHi, edge);
        spatial = mix(vec2(c.xy), avg.xy, uvStrength * (1.0 - keep));
    } else {
        spatial = bilateral(cx, cy, c);
    }

    vec2 center = vec2(c.xy);
    vec2 tolerance = min(abs(l.xy - center) + abs(r.xy - center),
                         abs(u.xy - center) + abs(d.xy - center));
    vec2 history = clamp(prev.xy, spatial - tolerance, spatial + tolerance);
    float blend = smoothstep(0.75 * uvHi, uvHi, motion);
    float alpha = mix(pc.uvAlpha, 1.0, blend);
    vec2 outUV = reset ? spatial : mix(history, spatial, alpha);

    return uint(clamp(outUV.x + 0.5, 0.0, 255.0))
           | (uint(clamp(outUV.y + 0.5, 0.0, 255.0)) << 8);
}
