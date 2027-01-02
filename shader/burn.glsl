// How a surface that burns or has burnt looks: read at each fragment from
// its body's burn map, a coarse grid of how far through its burning each
// part of it is (`fire::burn_map`), with noise to tear the front's edge.
//
//   leaves   green ─▶ scorched ─▶ black ─▶ eaten away behind a glowing edge
//   wood     pale ─▶ a glowing front ─▶ black, its cracks glowing ─▶ ash-grey
//            ─▶ crumbled away, as leaves are

#ifndef BURN_GLSL
#define BURN_GLSL

#include "fire_noise.glsl"

// These match src/fire/burn_map.rs, whose tests read them here; the struct
// below is `GpuBurnMap` in src/rendering/burn_buffer.rs.
const int BURN_SIDE = 12;
// The span of ages a cell holds.
const float AGE_FROM = -0.5;
const float AGE_SPAN = 2.0;
const int BURN_CELLS = BURN_SIDE * BURN_SIDE * BURN_SIDE;

struct BurnMapGpu {
    // The rows of the world-to-grid matrix.
    vec4 to_grid[3];
    // x: a number in 0..1 of the body's own.
    vec4 seed;
    uint cells[BURN_CELLS];
};

layout(std430, set = 0, binding = 7) readonly buffer BurnTable {
    BurnMapGpu burn_maps[];
};

struct Burnt {
    // How much of its own colour is gone to `char_colour`.
    float charred;
    vec3 char_colour;
    // What it gives off.
    vec3 glow;
    // Whether there is nothing left of it.
    bool gone;
};

const vec3 CHAR = vec3(0.030, 0.026, 0.024);
const vec3 ASH = vec3(0.12, 0.113, 0.106);
const vec3 SCORCH = vec3(0.16, 0.085, 0.025);
const vec3 EMBER_DULL = vec3(0.75, 0.055, 0.004);
const vec3 EMBER = vec3(1.9, 0.27, 0.014);
const vec3 EMBER_HOT = vec3(4.4, 1.7, 0.30);

// The age at which leaves are gone.
const float LEAVES_GONE = 0.52;
// The age at which wood has all crumbled away, from 1 when it has burnt out:
// the oldest there is.
const float WOOD_CRUMBLED = AGE_FROM + AGE_SPAN;

// Age, as a fraction of its span, heat, and how live it is.
vec3 burnCell(uint map, ivec3 cell) {
    cell = clamp(cell, ivec3(0), ivec3(BURN_SIDE - 1));
    uint packed = burn_maps[map].cells[cell.x + BURN_SIDE * (cell.y + BURN_SIDE * cell.z)];
    return vec3(unpackUnorm2x16(packed).x, unpackUnorm4x8(packed).zw);
}

// How burning stands at one place.
struct BurnState {
    float age;
    float heat;
    // Whether what is charred glows as its age has it, 1, or is dark and cold.
    float live;
};

// That at a place in the world, between the cells' middles.
BurnState burnState(uint map, vec3 world_pos) {
    vec4 p = vec4(world_pos, 1.0);
    vec3 at = vec3(
        dot(burn_maps[map].to_grid[0], p),
        dot(burn_maps[map].to_grid[1], p),
        dot(burn_maps[map].to_grid[2], p));
    ivec3 cell = ivec3(floor(at));
    vec3 f = at - vec3(cell);
    ivec2 o = ivec2(0, 1);
    vec3 near = mix(
        mix(burnCell(map, cell), burnCell(map, cell + o.yxx), f.x),
        mix(burnCell(map, cell + o.xyx), burnCell(map, cell + o.yyx), f.x), f.y);
    vec3 far = mix(
        mix(burnCell(map, cell + o.xxy), burnCell(map, cell + o.yxy), f.x),
        mix(burnCell(map, cell + o.xyy), burnCell(map, cell + o.yyy), f.x), f.y);
    vec3 state = mix(near, far, f.z);
    return BurnState(AGE_FROM + state.x * AGE_SPAN, state.y, state.z);
}

// How big charcoal's checks are, per metre.
const float CHECKS = 5.5;

vec3 checkHash(vec3 p) {
    p = fract(p * vec3(0.1031, 0.1030, 0.0973));
    p += dot(p, p.yxz + 33.33);
    return fract((p.xxy + p.yxx) * p.zyx);
}

// Charcoal splits into blocks: how near a crack between two a place is, 0 in
// it and growing into the block.
float checkDepth(vec3 p) {
    p *= CHECKS;
    vec3 cell = floor(p);
    float nearest = 8.0;
    float second = 8.0;
    for (int i = 0; i < 27; ++i) {
        vec3 at = cell + vec3(i % 3, (i / 3) % 3, i / 9) - 1.0;
        vec3 middle = at + 0.5 + 0.8 * (checkHash(at) - 0.5);
        float off = distance(p, middle);
        if (off < nearest) {
            second = nearest;
            nearest = off;
        } else {
            second = min(second, off);
        }
    }
    return second - nearest;
}

// Where a place on a body is in the noise its charring is read by: of blocks
// alike and burning side by side, no two char alike.
vec3 burnPlace(uint map, vec3 model_pos) {
    return model_pos + burn_maps[map].seed.x * vec3(61.0, 23.0, 47.0);
}

Burnt burntLeaves(BurnState at, vec3 place) {
    float age = at.age;
    float torn = fireNoise(place * 2.9).x * 0.75 + fireNoise(place * 9.5).x * 0.25;
    float a = age + (torn - 0.5) * 0.34 * smoothstep(0.0, 0.15, age);
    Burnt burnt;
    burnt.charred = smoothstep(-0.10, 0.10, a);
    burnt.char_colour = mix(SCORCH, CHAR, smoothstep(0.08, 0.30, a));
    float edge = smoothstep(LEAVES_GONE - 0.10, LEAVES_GONE, a);
    burnt.glow = mix(EMBER, EMBER_HOT, edge) * edge * smoothstep(0.0, 0.1, at.heat);
    burnt.gone = a > LEAVES_GONE;
    return burnt;
}

Burnt burntWood(BurnState at, vec3 place) {
    float age = at.age;
    float torn = fireNoise(place * 2.6).x * 0.75 + fireNoise(place * 9.0).x * 0.25;
    float a = age + (torn - 0.5) * 0.10;
    Burnt burnt;
    burnt.charred = smoothstep(-0.035, 0.012, a);
    burnt.char_colour = mix(SCORCH, CHAR, smoothstep(-0.01, 0.035, a));
    // The front: a line of gold, and behind it the red of what has just
    // caught, both uneven.
    float line = smoothstep(-0.004, 0.003, a) * (1.0 - smoothstep(0.003, 0.016, a));
    float behind = smoothstep(0.0, 0.010, a) * (1.0 - smoothstep(0.010, 0.060, a));
    burnt.glow = EMBER_HOT * line * (0.3 + 1.2 * torn * torn) + EMBER * behind * torn * torn * 0.8;
    // Then coals: patches of it glow dull and deep, with the cracks in the
    // hottest of them bright, and less and less does.
    float depth = checkDepth(place + 0.05 * (torn - 0.5));
    float live = smoothstep(0.015, 0.08, a) * (1.0 - smoothstep(0.45, 1.0, a));
    float patchy = 0.75 * fireNoise(place * 1.7 + 7.7).x + 0.25 * fireNoise(place * 5.0 + 2.1).x;
    live *= smoothstep(0.38 + 0.25 * smoothstep(0.1, 0.8, a), 0.85, patchy + 0.12);
    float crack = 1.0 - smoothstep(0.0, 0.035 + 0.13 * live * torn, depth);
    burnt.glow += EMBER_DULL * live * (0.25 + 0.75 * torn) + EMBER * crack * live * live * 1.3;
    burnt.glow *= at.live;
    // The cracks stay as dark lines once it is out, and the blocks' faces
    // whiten with ash.
    float face = smoothstep(0.05, 0.35, depth);
    burnt.char_colour *= mix(0.35, 1.0, smoothstep(0.0, 0.12, depth));
    burnt.char_colour = mix(burnt.char_colour, ASH, 0.7 * face * torn * smoothstep(0.70, 1.05, a));
    // At the last it falls away from its thinnest places out, glowing where it
    // goes.
    float crumbled = (age - 1.0) / (WOOD_CRUMBLED - 1.0);
    float holds = mix(0.06, 0.94, torn) - crumbled;
    burnt.gone = crumbled > 0.0 && holds < 0.0;
    burnt.glow += EMBER_HOT * smoothstep(0.0, 0.08, crumbled) * (1.0 - smoothstep(0.0, 0.10, holds));
    return burnt;
}

#endif // BURN_GLSL
