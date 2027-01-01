#version 450
#extension GL_ARB_separate_shader_objects : enable
#extension GL_ARB_shading_language_420pack : enable
#extension GL_GOOGLE_include_directive : require

// A tongue of flame, as burning gas: thin and soft, brightest where it is
// thickest, torn into sheets by turbulence rising through it. No flame is
// meant to be seen for itself: they lie over each other, torn by the same
// gusts, and what is seen is the fire. Written premultiplied into the HDR
// scene, far brighter than the day at its heart, so that it glows.

#include "fire_noise.glsl"

layout(location = 0) in vec2 inCorner;
layout(location = 1) flat in vec4 inState;
layout(location = 2) in float inFromAbove;
layout(location = 3) in vec3 inInAir;

layout(location = 0) out vec4 outColor;

// Radiance from the coolest gas to the hottest. The heart is the gold of a
// grenade's core (`projectile::model`), and as far over the bloom's
// threshold.
const vec3 COOL = vec3(0.62, 0.065, 0.005);
const vec3 WARM = vec3(2.1, 0.44, 0.022);
const vec3 HOT = vec3(5.2, 2.25, 0.24);
const vec3 HEART = vec3(8.6, 6.3, 2.5);
// How much of what is behind it a flame hides, cool and hot: cool gas is
// sooty, and would be pink against the sky if it hid nothing.
const float COOL_HIDES = 0.92;
const float HOT_HIDES = 0.66;

// The gas gathers speed as it rises, and is drawn out by it, longer and
// thinner the higher it is. Heights are in half widths of a flame, and time
// in what it takes to fall half of one, so that fires of any size are alike.
const float START_SPEED = 2.3;
// The height from which it gathers no more.
const float FULL_SPEED_AT = 7.0;
// Puffs for each unit of time.
const float PUFFS = 1.15;
// The swirl that folds the gas rises slower than it, and the finest shreds
// faster: one pattern sliding up would be seen for what it is, but of three at
// their own speeds no flame is made twice.
const float SWIRL_PACE = 0.55;
const float SHRED_PACE = 1.35;
// How fine the swirl, the gas and its shreds are, across and up, for a clump.
const float SWIRL_FINE = 0.9;
const float GAS_FINE = 1.85;
const float SHRED_FINE = 4.6;
const float SHRED_RISE_FINE = 2.1;
// How far the swirl folds the gas, sideways and up.
const float FOLDS = 1.25;
const float FOLDS_UP = 0.5;
// How much of the tearing is the gas, its shreds and the sheets between them,
// in a fine fire and in a coarse one; and the range of their sum that matters.
const vec3 FINE_SHARES = vec3(0.38, 0.26, 0.36);
const vec3 COARSE_SHARES = vec3(0.44, 0.18, 0.38);
const vec2 TORN = vec2(0.19, 0.87);

// How far a flame falls back between leaps, as a share of its height, how
// often it leaps, and how near each other flames leap apart, in a fine fire
// and in a coarse one.
const float FALLS_BACK_TO = 0.52;
const float LEAPS = 0.85;
const vec2 LEAPS_APART = vec2(3.0, 0.4);

// How wide a flame is, of its ribbon, when it is low and when it is high.
const vec2 WIDTH = vec2(0.40, 0.88);
// How much of the gas the turbulence eats, low down and above.
const vec2 EATEN = vec2(0.06, 0.30);
// How much one flame covers, low down, where many lie over each other, and at
// its tip, which stands alone.
const vec2 COVERS = vec2(0.25, 0.86);

// How long gas at `height` has been rising.
float risingFor(float height) {
    float gathering = clamp(height, 0.0, FULL_SPEED_AT);
    float speed = sqrt(START_SPEED * START_SPEED + 2.0 * gathering);
    return speed - START_SPEED + min(height, 0.0) / START_SPEED
        + max(height - FULL_SPEED_AT, 0.0) / speed;
}

// Where in its flame a fragment is.
struct Place {
    // Out from the flame's line: 0 on it, 1 at its edge.
    float off;
    // Up the flame as far as it reaches now: 0 at its root, 1 at its tip.
    float up;
    // How much of the flame is seen as a round blot, from above, and how thick
    // the blot is here.
    float from_above;
    float blot;
};

// How thick the gas is, 0..1, where the turbulence tears it by `torn`, 1 being
// whole, and lifts it by `lift`. Nothing at the root, where it is only starting
// to burn, thinning out to the sides and to the tip.
float thickness(Place at, float torn, float lift) {
    float off_2 = at.off * at.off;
    float across = (1.0 - off_2) * (1.0 - off_2);
    // It starts unevenly, and comes to a point: flames standing in a row
    // would otherwise begin and end along one line.
    float start = at.up - 0.10 * at.off - 0.16 * (1.0 - torn);
    float end = at.up + 0.55 * off_2 + 0.18 * (1.0 - torn) + 0.30 * lift;
    float stand = smoothstep(0.0, 0.38, start) * (1.0 - smoothstep(0.35, 1.0, end));
    float gas = mix(across * stand, at.blot, at.from_above);
    // The turbulence opens gaps in it low down, and tears it to shreds above.
    float eaten = mix(EATEN.x, EATEN.y, smoothstep(0.1, 0.9, at.up));
    return clamp((gas * (0.14 + 1.45 * torn) - eaten) * 2.2, 0.0, 1.0);
}

// The thinnest gas that can be seen.
const float THINNEST = 0.002;

void main() {
    float heat = inState.x;
    float clump = inState.y;
    float t = inState.z;
    float y = inCorner.y;

    // Where this is, and how long its gas has been rising, in clumps.
    vec2 level = inInAir.xz / clump;
    float risen = risingFor(inInAir.y) / sqrt(clump);
    float now = t / sqrt(clump);

    // The fire leaps and falls back: a fine one flame by flame, a coarse one a
    // clump of it at a time.
    float together = clamp(clump - 1.0, 0.0, 1.0);
    vec2 leaping = inInAir.xz * mix(LEAPS_APART.x, LEAPS_APART.y, together);
    float leap = mix(FALLS_BACK_TO, 1.0, fireNoise(vec3(leaping, now * LEAPS)).x);
    float reach = clamp(leap * (0.60 + 0.40 * heat), 0.06, 1.0);
    float up = y / reach;

    Place at;
    // A small flame is narrow too, or it would be a pancake.
    at.off = min(abs(inCorner.x) / mix(WIDTH.x, WIDTH.y, smoothstep(0.05, 0.7, reach)), 1.0);
    at.up = up;
    at.from_above = smoothstep(0.35, 0.9, inFromAbove);
    at.blot = 1.0 - smoothstep(0.0, 1.0, length(vec2(inCorner.x, y * 2.0 - 1.0)));
    // Much of a ribbon is empty however the turbulence falls, and the
    // turbulence is the dear part.
    if (thickness(at, 1.0, -0.5) <= THINNEST) {
        outColor = vec4(0.0);
        return;
    }

    // The swirl, and the gas folded by it.
    vec3 swirl = fireNoise(
        SWIRL_FINE * vec3(level.x, risen - now * SWIRL_PACE, level.y)).xyz - 0.5;
    vec2 folded = level + swirl.xz * FOLDS;
    float rising = risen + swirl.y * FOLDS_UP;
    vec2 gas_noise = fireNoise(
        vec3(folded.x * GAS_FINE, PUFFS * (rising - now), folded.y * GAS_FINE)).xy;
    float sheets = 1.0 - abs(2.0 * gas_noise.y - 1.0);
    vec3 shares = mix(FINE_SHARES, COARSE_SHARES, together);
    float most_torn = smoothstep(
        TORN.x, TORN.y, dot(shares, vec3(gas_noise.x, 1.0, sheets * sheets)));
    if (thickness(at, most_torn, swirl.y) <= THINNEST) {
        outColor = vec4(0.0);
        return;
    }
    // Shreds stay as fine in a coarse fire: they are the streaks in its clumps.
    float shred = SHRED_FINE * mix(1.0, clump, 0.6);
    float shreds = fireNoise(
        vec3(
            folded.x * shred,
            SHRED_RISE_FINE * PUFFS * (rising - now * SHRED_PACE) + 7.0,
            folded.y * shred)).z;
    float torn = smoothstep(
        TORN.x, TORN.y, dot(shares, vec3(gas_noise.x, shreds, sheets * sheets)));

    float thick = thickness(at, torn, swirl.y);
    if (thick <= THINNEST) {
        outColor = vec4(0.0);
        return;
    }

    // Hottest in the middle of a sheet of gas, and low down. The sheets are
    // the same for every flame here, so their hearts line up. Where the flames
    // of a coarse fire lie over each other no one of them has edges of its own,
    // or each would be outlined against the next.
    float among = together * (1.0 - smoothstep(0.35, 0.75, up));
    float edge = 0.35 + 0.65 * smoothstep(0.0, 0.5, thick);
    float sheet = torn * mix(edge, 0.92, among);
    float hot = sheet * mix(1.18 - 0.72 * up, 0.95, among) * (0.6 + 0.4 * heat);
    vec3 radiance = mix(COOL, WARM, smoothstep(0.03, 0.26, hot));
    radiance = mix(radiance, HOT, smoothstep(0.28, 0.64, hot));
    radiance = mix(radiance, HEART, smoothstep(0.60, 0.97, hot));

    // Low down many flames lie over each other, each of them thin; a tip
    // stands alone, and has to hold its own. A cool flame keeps its shape and
    // is faint: were it short instead, it would be a bright coin.
    float cover = thick * mix(COVERS.x, COVERS.y, smoothstep(0.30, 0.80, up))
        * smoothstep(0.0, 0.60, heat);
    outColor = vec4(radiance * cover, mix(COOL_HIDES, HOT_HIDES, hot) * cover);
}
