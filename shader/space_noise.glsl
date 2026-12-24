// Noise in space: no projection, so a pattern made of it runs round a corner
// or down a slope unbroken and unstretched.

#ifndef SPACE_NOISE_GLSL
#define SPACE_NOISE_GLSL

/// Turns the world so that no wall or floor lies along the noise's cells,
/// where they would show as rows.
const mat3 SPACE_TURN = mat3(
     0.00,  0.80,  0.60,
    -0.80,  0.36, -0.48,
    -0.60, -0.48,  0.64);

vec3 spaceHash3(vec3 p) {
    vec3 q = fract(p * vec3(0.1031, 0.1030, 0.0973));
    q += dot(q, q.yxz + 33.33);
    return fract((q.xxy + q.yxx) * q.zyx);
}

/// Value noise in space: w its value, 0 to 1, and xyz how that climbs, per
/// unit of `p`.
vec4 spaceNoiseSloped(vec3 p) {
    vec3 cell = floor(p);
    vec3 f = fract(p);
    vec3 u = f * f * (3.0 - 2.0 * f);
    vec3 du = 6.0 * f * (1.0 - f);
    vec4 sloped = vec4(0.0);
    for (int i = 0; i < 8; i++) {
        vec3 corner = vec3(i & 1, (i >> 1) & 1, i >> 2);
        vec3 w = mix(1.0 - u, u, corner);
        vec3 dw = (corner * 2.0 - 1.0) * du;
        float value = spaceHash3(cell + corner).x;
        sloped += value * vec4(dw.x * w.y * w.z, w.x * dw.y * w.z, w.x * w.y * dw.z, w.x * w.y * w.z);
    }
    return sloped;
}

/// Value noise in space, 0 to 1.
float spaceNoise(vec3 p) {
    vec3 cell = floor(p);
    vec3 f = fract(p);
    vec3 u = f * f * (3.0 - 2.0 * f);
    float value = 0.0;
    for (int i = 0; i < 8; i++) {
        vec3 corner = vec3(i & 1, (i >> 1) & 1, i >> 2);
        vec3 w = mix(1.0 - u, u, corner);
        value += w.x * w.y * w.z * spaceHash3(cell + corner).x;
    }
    return value;
}

#endif // SPACE_NOISE_GLSL
