// Noise for flames and for what they char: value noise in space, its lattice
// ready made in a texture (`rendering::fire_noise`). A flame reads several at
// every pixel, and flames lie many deep.

#ifndef FIRE_NOISE_GLSL
#define FIRE_NOISE_GLSL

// Matches `SIDE` in src/rendering/fire_noise.rs, whose test reads it here.
const float FIRE_NOISE_SIDE = 256.0;
// How far aside the next layer is read.
const vec2 FIRE_NOISE_LAYER = vec2(37.0, 17.0);

layout(set = 0, binding = 8) uniform sampler2D fireNoiseSampler;

// Four value noises at once, each 0..1. The texture is one layer of the
// lattice, and the layer above it is the same one read a step aside. The
// sampler mixes the four corners in a layer, and this the two layers.
vec4 fireNoise(vec3 p) {
    vec3 cell = floor(p);
    vec3 f = p - cell;
    vec3 w = f * f * (3.0 - 2.0 * f);
    vec2 at = cell.xz + w.xz + 0.5 + FIRE_NOISE_LAYER * cell.y;
    vec4 below = textureLod(fireNoiseSampler, at / FIRE_NOISE_SIDE, 0.0);
    vec4 above = textureLod(fireNoiseSampler, (at + FIRE_NOISE_LAYER) / FIRE_NOISE_SIDE, 0.0);
    return mix(below, above, w.y);
}

#endif // FIRE_NOISE_GLSL
