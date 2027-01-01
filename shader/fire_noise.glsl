// Noise for flames and for what they char.

#ifndef FIRE_NOISE_GLSL
#define FIRE_NOISE_GLSL

float fireHash(vec2 p) {
    vec3 q = fract(vec3(p.xyx) * 0.1031);
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}

float fireHash3(vec3 p) {
    p = fract(p * 0.1031);
    p += dot(p, p.zyx + 31.32);
    return fract((p.x + p.y) * p.z);
}

// Value noise in the plane, 0..1.
float valueNoise(vec2 p) {
    vec2 cell = floor(p);
    vec2 f = fract(p);
    vec2 w = f * f * (3.0 - 2.0 * f);
    return mix(
        mix(fireHash(cell), fireHash(cell + vec2(1.0, 0.0)), w.x),
        mix(fireHash(cell + vec2(0.0, 1.0)), fireHash(cell + vec2(1.0, 1.0)), w.x),
        w.y);
}

// Two octaves of it.
float flameNoise(vec2 p) {
    return 0.65 * valueNoise(p * 1.6) + 0.35 * valueNoise(p * 3.7 + 11.3);
}

// Value noise in space, 0..1.
float valueNoise3(vec3 p) {
    vec3 cell = floor(p);
    vec3 f = fract(p);
    vec3 w = f * f * (3.0 - 2.0 * f);
    vec2 o = vec2(0.0, 1.0);
    vec4 low = vec4(
        fireHash3(cell + o.xxx), fireHash3(cell + o.yxx),
        fireHash3(cell + o.xyx), fireHash3(cell + o.yyx));
    vec4 high = vec4(
        fireHash3(cell + o.xxy), fireHash3(cell + o.yxy),
        fireHash3(cell + o.xyy), fireHash3(cell + o.yyy));
    vec4 c = mix(low, high, w.z);
    vec2 r = mix(c.xy, c.zw, w.y);
    return mix(r.x, r.y, w.x);
}

vec3 fireHash33(vec3 p) {
    p = fract(p * vec3(0.1031, 0.1030, 0.0973));
    p += dot(p, p.yxz + 33.33);
    return fract((p.xxy + p.yxx) * p.zyx);
}

// Three value noises in space at once, each 0..1, for little more than one.
vec3 valueNoise33(vec3 p) {
    vec3 cell = floor(p);
    vec3 f = fract(p);
    vec3 w = f * f * (3.0 - 2.0 * f);
    vec2 o = vec2(0.0, 1.0);
    vec3 near = mix(
        mix(fireHash33(cell), fireHash33(cell + o.yxx), w.x),
        mix(fireHash33(cell + o.xyx), fireHash33(cell + o.yyx), w.x), w.y);
    vec3 far = mix(
        mix(fireHash33(cell + o.xxy), fireHash33(cell + o.yxy), w.x),
        mix(fireHash33(cell + o.xyy), fireHash33(cell + o.yyy), w.x), w.y);
    return mix(near, far, w.z);
}

#endif // FIRE_NOISE_GLSL
