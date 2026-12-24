// Nap: the lie of a lawn's grass, as of brushed velvet.
//
// Painted by the light, like moss: the surface is not moved. Everything is
// read in space along the ground's own surface, so a slope's nap is no longer
// than a flat's, and ground a blast has turned takes its nap with it.
//
//   a slow wander, and downhill ──▶ comb: which way the grass lies
//   noise half a metre across ────▶ tufts: they lean apart, and part the comb
//   surface field smeared along it ▶ strokes: long along the comb, thin across
//   strokes + tufts ──────────────▶ a bent normal, dark roots and pale tips
//
// Each size of detail fades to its mean as a pixel grows to its width, so
// near and far are one lawn with no border between.

#ifndef NAP_GLSL
#define NAP_GLSL

#include "triplanar.glsl"
#include "space_noise.glsl"

/// How strongly the nap shows: scales every lean and every shade.
const float NAP_STRENGTH = 1.0;

/// How fast the comb wanders, in radians to the metre, and how far downhill
/// outweighs it.
const float NAP_WANDER = 0.13;
const float NAP_DOWNHILL = 7.0;

/// Tufts to the metre, how far they lean the light, and how far they part
/// the comb.
const float NAP_TUFTS = 1.9;
const float NAP_TUFT_LEAN = 0.10;
const float NAP_TUFT_PART = 0.4;

/// Repeats of the terrain's surface field to the metre, for the coarse strokes
/// and the fine: no simple ratio, so that the two never repeat together. How
/// long each size is, in metres, and how far it leans the light.
const vec2 NAP_STROKES = vec2(0.73, 2.3);
const vec2 NAP_STROKE_LENGTH = vec2(0.14, 0.05);
const vec2 NAP_STROKE_LEAN = vec2(1.2, 0.9);

/// Points a stroke is smeared over.
const int NAP_SMEAR = 4;

/// Share of the ground's facing an axis must have for its plane to be read:
/// what is left out is too faint to see, and costs as much as the rest.
const float NAP_PLANE_LEAST = 0.06;

/// The height of the surface field at its middling, taken as no shade.
const float NAP_FIELD_MIDDLE = 0.5;

/// How far all the grass leans along its comb.
const float NAP_LEAN = 0.10;

/// How far strokes and tufts darken their roots and pale their tips.
const float NAP_STROKE_SHADE = 0.9;
const float NAP_TUFT_SHADE = 0.34;

struct Nap {
    /// The grass's normal.
    vec3 normal;
    /// What it makes of the lawn's colour: about 1.
    float shade;
};

/// The surface field smeared along `along`, a stroke's length in one of its
/// planes, at one level of its mips: xy how a stroke's sides lean, z its height
/// about 0.
vec3 napSmear(sampler2D field, vec2 uv, vec2 along, float level) {
    vec3 sum = vec3(0.0);
    for (int i = 0; i < NAP_SMEAR; i++) {
        float at = (float(i) + 0.5) / float(NAP_SMEAR) - 0.5;
        sum += textureLod(field, uv + along * at, level).gba;
    }
    sum /= float(NAP_SMEAR);
    return vec3(sum.xy * 2.0 - 1.0, sum.z - NAP_FIELD_MIDDLE);
}

/// Strokes along `comb`, `repeats` of the field to the metre: xyz how far their
/// sides lean the normal, w their height about 0.
vec4 napStrokes(sampler2D field, vec3 at, vec3 normal, vec3 comb, float repeats, float len, float pixel) {
    vec3 planes = max(triplanarWeights(normal, 4.0) - NAP_PLANE_LEAST, 0.0);
    planes /= planes.x + planes.y + planes.z;
    vec3 p = at * repeats;
    vec3 along = comb * len * repeats;
    float level = max(log2(pixel * repeats * float(textureSize(field, 0).x)), 0.0);
    vec4 strokes = vec4(0.0);
    if (planes.x > 0.0) {
        vec3 smear = napSmear(field, p.zy, along.zy, level);
        strokes += planes.x * vec4(0.0, smear.y, smear.x, smear.z);
    }
    if (planes.y > 0.0) {
        vec3 smear = napSmear(field, p.xz, along.xz, level);
        strokes += planes.y * vec4(smear.x, 0.0, smear.y, smear.z);
    }
    if (planes.z > 0.0) {
        vec3 smear = napSmear(field, p.xy, along.xy, level);
        strokes += planes.z * vec4(smear.x, smear.y, 0.0, smear.z);
    }
    return strokes;
}

/// The nap of a lawn at `at`, facing `normal`, where a pixel covers `pixel`
/// metres of it. Takes no derivatives.
Nap lawnNap(sampler2D field, vec3 at, vec3 normal, float pixel) {
    vec3 turned = SPACE_TURN * at;

    vec3 wander = turned * NAP_WANDER;
    float bearing = 2.0 * (sin(wander.x + 1.7 * sin(wander.y * 0.6)) + sin(wander.z * 1.3 + 1.3 * sin(wander.x * 0.7)));
    vec3 comb = vec3(cos(bearing), 0.0, sin(bearing));
    comb += vec3(normal.x, 0.0, normal.z) * NAP_DOWNHILL;

    vec4 tuft = spaceNoiseSloped(turned * NAP_TUFTS);
    vec3 tuft_slope = transpose(SPACE_TURN) * tuft.xyz;
    float tufts = 1.0 - smoothstep(0.3, 1.0, pixel * NAP_TUFTS);
    comb -= tuft_slope * NAP_TUFT_PART;
    comb = normalize(comb - normal * dot(comb, normal));

    vec3 slope = tuft_slope * NAP_TUFT_LEAN * tufts - comb * NAP_LEAN;
    float height = (tuft.w - 0.5) * NAP_TUFT_SHADE * tufts;

    vec3 side = cross(normal, comb);
    for (int size = 0; size < 2; size++) {
        // The field's mips fade the strokes as a pixel outgrows them.
        vec4 stroke = napStrokes(
            field, at, normal, comb, NAP_STROKES[size], NAP_STROKE_LENGTH[size], pixel);
        slope -= side * dot(stroke.xyz, side) * NAP_STROKE_LEAN[size];
        height += stroke.w * NAP_STROKE_SHADE;
    }

    slope -= normal * dot(slope, normal);
    Nap nap;
    nap.normal = normalize(normal - slope * NAP_STRENGTH);
    nap.shade = 1.0 + height * NAP_STRENGTH;
    return nap;
}

#endif // NAP_GLSL
