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

float16_t uvWeight(f16vec3 s, f16vec3 c, float16_t space, float16_t ky, float16_t kc) {
    float16_t dyL = s.z - c.z;
    f16vec2 dC = s.xy - c.xy;
    float16_t u = min((dyL * ky) * dyL + dot(dC * kc, dC), float16_t(16.0));
    return exp(-(space + u * (float16_t(1.0) + float16_t(0.6) * u)));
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
            float16_t w = uvWeight(s, c, ds2 + float16_t(dx * dx) * ks, ky, kc);
            sum += s.xy * w;
            wsum += w;
        }
    }

    return mix(vec2(c.xy), vec2(sum / wsum), uvStrength);
}

vec2 crossFilterUV(f16vec3 c, f16vec3 l, f16vec3 r, f16vec3 u, f16vec3 d) {
    float16_t ky = float16_t(pc.uvLuma);
    float16_t kc = float16_t(pc.uvRange);
    float16_t wl = uvWeight(l, c, float16_t(0.0), ky, kc);
    float16_t wr = uvWeight(r, c, float16_t(0.0), ky, kc);
    float16_t wu = uvWeight(u, c, float16_t(0.0), ky, kc);
    float16_t wd = uvWeight(d, c, float16_t(0.0), ky, kc);
    f16vec2 sum = c.xy + l.xy * wl + r.xy * wr + u.xy * wu + d.xy * wd;
    float16_t wsum = float16_t(1.0) + wl + wr + wu + wd;
    return mix(vec2(c.xy), vec2(sum / wsum), uvStrength);
}

uint filterUV(int cx, int cy, uint age, vec3 prev) {
    f16vec3 c = sCurr[cy][cx];
    f16vec3 lf = sCurr[cy][cx - 1];
    f16vec3 rf = sCurr[cy][cx + 1];
    f16vec3 uf = sCurr[cy - 1][cx];
    f16vec3 df = sCurr[cy + 1][cx];
    vec3 l = vec3(lf);
    vec3 r = vec3(rf);
    vec3 u = vec3(uf);
    vec3 d = vec3(df);

    vec2 spatial = (age >= 2u) ? crossFilterUV(c, lf, rf, uf, df) : bilateral(cx, cy, c);
    vec3 diff = abs(vec3(spatial, float(c.z)) - prev);
    float motion = max(max(diff.x, diff.y), diff.z);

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
