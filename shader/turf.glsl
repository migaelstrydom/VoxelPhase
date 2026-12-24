// Turf: how a lawn is painted.
//
// A lawn meshed from voxels is one colour from edge to edge, and fades into
// the ground beside it across a whole voxel, because a vertex carries one
// material's colour and the triangle blends them. Painted here instead:
//
//   pile at the vertex ──▶ cover: where the turf ends, a ragged line drawn
//                          through the blend at fragment scale
//   colour at the vertex ─▶ the bare ground beside the turf, unmixed from it
//   world position ──────▶ drift: broad patches of warmer and cooler green
//                          nap: how the grass lies (`nap.glsl`)
//                          lip: turf in its own shade just inside its edge,
//                          and the ground in the turf's shade just outside
//
// What the ground *is* stays the voxel material. This changes only how grass
// is drawn (docs/VISUAL_DIRECTION.md §2).

#ifndef TURF_GLSL
#define TURF_GLSL

#include "nap.glsl"

/// Grass's own colour: `VoxelMaterial::Grass.color()`, held to it by a test
/// in `src/terrain/voxel.rs`. Needed to tell the turf from the ground it is
/// blended with.
const vec3 TURF_ALBEDO = vec3(0.19, 0.30, 0.07);

/// Grass's own hardness: `VoxelMaterial::Grass.hardness()`, held to it by the
/// same test.
const float TURF_HARDNESS = 0.20;

/// How far the turf's edge wanders either side of the blend's midpoint, in
/// pile, and how many wanderings to the metre.
const float TURF_EDGE_RAGGED = 0.7;
const float TURF_EDGE_FREQUENCY = 1.6;

/// How deep into the turf its lip's shade reaches and how far out over the
/// ground, in pile, and how dark each is.
const float TURF_LIP_INSIDE = 0.5;
const float TURF_LIP_OUTSIDE = 0.12;
const float TURF_LIP_SHADE = 0.6;
const float TURF_LIP_CAST = 0.3;

/// The tint a lawn drifts between: sun-dried, yellow and pale; and lush,
/// deeper and bluer. Their mean is near white, so a lawn keeps its level.
/// Close together: a lawn reads calm, its colour carried by the light on
/// its form; a wide drift makes it blotchy.
const vec3 TURF_DRY = vec3(1.18, 1.08, 0.90);
const vec3 TURF_LUSH = vec3(0.88, 0.96, 1.06);

/// Share of the terrain field's albedo wash a lawn leaves out.
const float TURF_WASH_IGNORED = 0.7;

/// Patches of drift to the metre, at its broadest.
const float TURF_DRIFT_FREQUENCY = 0.07;

float turfHash(vec2 p) {
    vec3 q = fract(vec3(p.xyx) * vec3(0.1031, 0.1030, 0.0973));
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}

/// Value noise, 0 to 1.
float turfNoise(vec2 p) {
    vec2 cell = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(
        mix(turfHash(cell), turfHash(cell + vec2(1.0, 0.0)), u.x),
        mix(turfHash(cell + vec2(0.0, 1.0)), turfHash(cell + vec2(1.0, 1.0)), u.x),
        u.y);
}

/// Where a lawn is dry and where lush, 0 to 1, in patches of several sizes.
float turfDrift(vec2 ground) {
    vec2 p = ground * TURF_DRIFT_FREQUENCY;
    float drift = turfNoise(p) * 0.5
                + turfNoise(p * 2.7 + 17.0) * 0.3
                + turfNoise(p * 7.1 + 41.0) * 0.2;
    return smoothstep(0.3, 0.7, drift);
}

/// Ground as it is drawn: its colour before the surface field's wash, and
/// how much of it is standing turf.
struct TurfGround {
    vec3 colour;
    float pile;
    /// The turf's normal, where there is any.
    vec3 normal;
};

/// Ground whose vertices blend `colour` and `pile` between turf and whatever
/// lies beside it, at `world_pos`, facing `normal`. `field` is
/// the terrain's surface field.
TurfGround turfGround(sampler2D field, vec3 colour, float pile, vec3 world_pos, vec3 normal) {
    vec2 at = world_pos.xz;

    // The edge: nowhere on a lawn, and a ragged line through the blend.
    float ragged = (turfNoise(at * TURF_EDGE_FREQUENCY) - 0.5)
                 + (turfNoise(at * TURF_EDGE_FREQUENCY * 4.3) - 0.5) * 0.4;
    // Most ragged midway through the blend, and none at either end of it,
    // so a lawn stays whole and bare ground bare.
    float edge = pile + TURF_EDGE_RAGGED * ragged * 4.0 * pile * (1.0 - pile);
    // Derivatives before any pixel leaves: a 2x2 quad takes them from all
    // four, and one that has returned leaves them undefined. Taken after the
    // return below, they painted a strip of half-turf along every triangle
    // edge where bare ground meets the blend.
    float soft = max(fwidth(edge), 0.02);
    // The side of a square as big as the pixel's patch of ground.
    float pixel = sqrt(length(cross(dFdx(world_pos), dFdy(world_pos))));

    TurfGround ground;
    ground.normal = normal;
    if (pile <= 0.0) {
        ground.colour = colour;
        ground.pile = 0.0;
        return ground;
    }
    float cover = smoothstep(0.5 - soft, 0.5 + soft, edge);

    // The ground beside the turf: what is left of the blend without it.
    vec3 bare = pile < 0.98
        ? clamp((colour - pile * TURF_ALBEDO) / (1.0 - pile), 0.0, 1.0)
        : TURF_ALBEDO;
    float shaded = smoothstep(0.5 - TURF_LIP_OUTSIDE, 0.5, edge);
    bare *= 1.0 - TURF_LIP_CAST * shaded;

    Nap nap = lawnNap(field, world_pos, normal, pixel);
    ground.normal = nap.normal;
    vec3 lawn = TURF_ALBEDO * mix(TURF_DRY, TURF_LUSH, turfDrift(at)) * nap.shade;
    float lip = 1.0 - smoothstep(0.5, 0.5 + TURF_LIP_INSIDE, edge);
    lip *= lip;
    lawn *= 1.0 - TURF_LIP_SHADE * lip;

    ground.colour = mix(bare, lawn, cover);
    ground.pile = cover;
    return ground;
}

#endif // TURF_GLSL
