// What the water's fragment shaders share: the scene beyond the water, the
// frame they are drawn for, and the noise their foam and froth are made of.

#ifndef WATER_SCENE_GLSL
#define WATER_SCENE_GLSL

// The scene beyond the water, resolved before the water is drawn (sampled at
// offset UVs for refraction)
layout(set = 0, binding = 0) uniform sampler2D colorSampler;

// Its depth, the farthest of each pixel's samples (sampled at both current and refracted UVs)
layout(set = 0, binding = 1) uniform sampler2D depthSampler;

layout(push_constant) uniform FragPushConstants {
    layout(offset = 160) vec4 cameraPos;     // xyz, w = aerial visibility
    layout(offset = 176) vec4 sunDir;
    layout(offset = 192) vec4 projParams;    // (near, far, time, unused)
    layout(offset = 208) vec4 screenParams;  // (width, height, unused, unused)
} fpc;

// Linearize a [0,1] depth buffer value to a view-space distance.
float linearizeDepth(float d, float near, float far) {
    return near * far / (far - d * (far - near));
}

// Hash-based pseudo-random for procedural noise (no texture needed).
vec2 hash2(vec2 p) {
    p = vec2(dot(p, vec2(127.1, 311.7)),
             dot(p, vec2(269.5, 183.3)));
    return fract(sin(p) * 43758.5453);
}

// Value noise with smooth interpolation.
float valueNoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);

    float a = dot(hash2(i + vec2(0.0, 0.0)), vec2(1.0));
    float b = dot(hash2(i + vec2(1.0, 0.0)), vec2(1.0));
    float c = dot(hash2(i + vec2(0.0, 1.0)), vec2(1.0));
    float d = dot(hash2(i + vec2(1.0, 1.0)), vec2(1.0));

    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

// Two-octave FBM for richer detail.
float fbm(vec2 p) {
    float v = 0.0;
    v += 0.5 * valueNoise(p);
    v += 0.25 * valueNoise(p * 2.0 + vec2(1.7, 9.2));
    return v;
}

#endif
