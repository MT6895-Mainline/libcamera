/* SPDX-License-Identifier: LGPL-2.1-or-later */

/* Private tile state follows the image in the ping-pong buffers. */
shared uint stats;
bool reset;
vec2 sigma;
float yHi, uvHi, yStrength, uvStrength;

uint historyIndex() {
    return pc.historyOffset + gl_WorkGroupID.y * gl_NumWorkGroups.x + gl_WorkGroupID.x;
}

uint beginHistory() {
    /* Use one decision per workgroup. Discard history on newly exposed
     * borders instead of clamping motion vectors to unrelated pixels. */
    ivec2 size = ivec2(pc.width, pc.height);
    ivec2 pos = ivec2(gl_WorkGroupID.xy) * 32;
    ivec2 shift = ivec2(pc.dx, pc.dy);
    reset = pc.resetHistory != 0 || any(lessThan(pos + shift, ivec2(0))) ||
            any(greaterThan(min(pos + 32, size) + shift, size));

    if (gl_LocalInvocationIndex == 0u)
        stats = 0u;
    uint state = reset ? 0u : prevWords[historyIndex()];
    sigma = reset ? vec2(8.0) : vec2((state >> 2) & 4095u, state >> 14) / 16.0;

    /* Keep the gain curve as the prior. Wider thresholds stop high noise
     * from repeatedly kicking a static tile back to the expensive path. */
    vec2 scale = clamp(1.0 + (sigma - 8.0) * 0.086, 0.85, 2.0);
    yHi = pc.yMotion * scale.x;
    uvHi = pc.uvMotion * scale.y;
    yStrength = clamp(pc.yStrength + (sigma.x - 8.0) * 0.025, 0.18, 1.0);
    uvStrength = clamp(pc.uvStrength + (sigma.y - 8.0) * 0.01, 0.55, 1.0);
    return state & 3u;
}

/* One sample per 4x4 luma area. The mixed derivative cancels ramps and
 * axis-aligned edges. Cap it using both diagonals to reject checkerboards. */
void sampleNoise(bool moving, f16vec4 top, f16vec4 bottom,
                 f16vec2 a, f16vec2 b, f16vec2 c, f16vec2 d) {
    vec3 tl = vec3(top.x, a);
    vec3 tr = vec3(top.y, b);
    vec3 bl = vec3(bottom.x, c);
    vec3 br = vec3(bottom.y, d);
    vec3 diff = abs((tl - tr) - (bl - br));
    diff = min(diff, 2.0 * max(abs(tl - br), abs(tr - bl)));
    uvec2 noise = uvec2(min(vec2(diff.x, (diff.y + diff.z) * 0.5) + 0.5, vec2(63.0)));

    /* At most 64 votes, and each noise sum fits in 12 bits (64 * 63). */
    atomicAdd(stats, uint(moving) | (noise.x << 7) | (noise.y << 19));
}

void finishHistory(uint age) {
    if (gl_LocalInvocationIndex != 0u)
        return;

    uvec2 extent = min(uvec2(32), uvec2(pc.width, pc.height) - gl_WorkGroupID.xy * 32u);
    uvec2 samples = (extent + 3u) / 4u;
    uint count = samples.x * samples.y;
    bool stable = !reset && (stats & 127u) * 4u <= count;
    uint nextAge = uint(clamp(int(age) + (stable ? 1 : -1), 0, 3));

    /* For unit Gaussian noise the clipped derivative averages about 1.35.
     * Smooth across frames and store two Q4 estimates beside the 2-bit age. */
    vec2 estimate = vec2((stats >> 7) & 4095u, (stats >> 19) & 4095u) * (0.741 / float(count));
    if (!reset)
        estimate = mix(sigma, estimate, mix(vec2(0.20), vec2(0.65),
                                           lessThan(1.5 * estimate, sigma)));
    uvec2 fixedNoise = uvec2(estimate * 16.0 + 0.5);
    outWords[historyIndex()] = nextAge | (fixedNoise.x << 2) | (fixedNoise.y << 14);
}

/* An integer global translation can put history reads between two words. */
uint historyWord(int index) {
    uint shift = uint(index & 3) * 8u;
    uint lo = prevWords[index >> 2];
    if (shift == 0u)
        return lo;
    return (lo >> shift) | (prevWords[(index >> 2) + 1] << (32u - shift));
}

float16_t historyByte(int index) {
    return float16_t((prevWords[index >> 2] >> ((index & 3) * 8)) & 255u);
}

f16vec4 unpackBytes(uint word) {
    return f16vec4(unpackUnorm4x8(word) * 255.0);
}
