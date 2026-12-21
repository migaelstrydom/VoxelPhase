#version 450
#extension GL_ARB_separate_shader_objects : enable
#extension GL_ARB_shading_language_420pack : enable
#extension GL_GOOGLE_include_directive : require

#include "sky_model.glsl"
#include "aerial.glsl"

layout(location = 0) in vec2 fragClipPos;
layout(location = 0) out vec4 outColor;

layout(push_constant) uniform PushConstants {
    mat4 inv_view;      // Inverse view matrix (rotation part transforms view->world)
    vec4 sun_direction; // xyz = normalized sun direction, w = time
    vec4 tan_fov;       // x = tan(fov/2)*aspect, y = tan(fov/2), z = haze visibility (0: none)
    vec4 cloud_floor;   // x = deck height, y = coverage, z = land height, w = 1 for a deck
} pc;

// Noise functions for clouds
float hash(vec2 p) {
    return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
}

float noise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);

    float a = hash(i);
    float b = hash(i + vec2(1.0, 0.0));
    float c = hash(i + vec2(0.0, 1.0));
    float d = hash(i + vec2(1.0, 1.0));

    return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

float fbm(vec2 p, int octaves) {
    float value = 0.0;
    float amplitude = 0.5;
    float frequency = 1.0;

    for (int i = 0; i < octaves; i++) {
        value += amplitude * noise(p * frequency);
        amplitude *= 0.5;
        frequency *= 2.0;
    }

    return value;
}

// Compute world-space ray direction per-fragment
vec3 computeRayDir(vec2 clipPos) {
    // Construct view-space ray direction from clip position
    // clipPos is in NDC (-1 to 1)
    // tan_fov.x = tan(fov/2) * aspect
    // tan_fov.y = tan(fov/2)
    // Note: Negate Y to account for Vulkan's flipped Y-axis in clip space
    vec3 viewDir = normalize(vec3(
        clipPos.x * pc.tan_fov.x,
        -clipPos.y * pc.tan_fov.y,
        -1.0
    ));

    // Transform from view space to world space using inverse view matrix
    // We only need the rotation part (upper-left 3x3)
    vec3 worldDir = mat3(pc.inv_view) * viewDir;

    return normalize(worldDir);
}

// Cirrus: thin, high ice cloud, combed into strands by the wind.
//
// Drawn on a plane above the eye, so the layer converges toward the horizon.
// Large patches decide where cirrus is; inside them, noise stretched along the
// wind draws the strands, and a coarser stretched layer bends them into the
// hooks and tufts that make it read as cirrus rather than as smoke.

/// Height of the cloud plane, in the units the projection is measured in.
const float CIRRUS_HEIGHT = 0.15;

/// Noise features per unit of the plane. Sets how many patches the sky holds:
/// too low and the whole visible sky falls inside one noise cell, all clear
/// or all cloud.
const float CIRRUS_SCALE = 14.0;

/// Direction the strands are combed along, on the plane.
const vec2 CIRRUS_WIND = vec2(0.94, 0.34);

/// How far the patches drift per second, in plane units.
const float CIRRUS_DRIFT = 0.02;

/// Fraction of the sky the patches cover, roughly.
const float CIRRUS_COVERAGE = 0.45;

/// Opacity of the densest cirrus. Cirrus is thin: the sky shows through it.
const float CIRRUS_MAX_OPACITY = 0.85;

/// Brightness of sunlit cirrus against the sky's radiance scale. Ice cloud
/// is brighter than the blue behind it; this is what makes it visible.
const float CIRRUS_BRIGHTNESS = 1.6;

/// Cirrus opacity along a view ray, 0..CIRRUS_MAX_OPACITY.
float cloudDensity(vec3 rayDir, float time) {
    vec2 plane = rayDir.xz * (CIRRUS_HEIGHT / max(rayDir.y, 0.02)) * CIRRUS_SCALE;
    vec2 across = vec2(-CIRRUS_WIND.y, CIRRUS_WIND.x);
    vec2 wind_frame = vec2(dot(plane, CIRRUS_WIND), dot(plane, across));
    wind_frame.x += time * CIRRUS_DRIFT;

    // How much of the plane, across the wind, one pixel covers. Taken before
    // any early return: derivatives need every pixel of the quad.
    float pixel_across = fwidth(wind_frame.y);

    if (rayDir.y < 0.02) return 0.0;

    // Wide ramps throughout: cirrus has no surface, it thins out. A narrow
    // threshold turns every noise contour into a hard edge.
    float patches = fbm(wind_frame * vec2(0.25, 0.5), 4);
    patches = smoothstep(0.55 - CIRRUS_COVERAGE * 0.3, 0.75 - CIRRUS_COVERAGE * 0.3, patches);

    // Hooks bend the strands: a coarse field offsets where across the wind
    // each strand is drawn, so they curl instead of running ruler-straight.
    float hooks = fbm(wind_frame * vec2(0.6, 1.2) + vec2(31.7, 5.3), 3);
    vec2 strand_frame = wind_frame + vec2(0.0, hooks * 0.8);
    float strands = fbm(strand_frame * vec2(0.8, 7.0) + vec2(-12.1, 47.9), 4);
    strands = smoothstep(0.3, 0.85, strands);

    // Fibres: far finer and more stretched than the strands, so each strand
    // is a bundle of hairs rather than one smooth band.
    // Toward the horizon they shrink below a pixel and would only alias, so
    // they fade to their average there.
    float fibres = fbm(strand_frame * vec2(1.5, 28.0) + vec2(7.3, -21.4), 3);
    fibres = smoothstep(0.25, 0.75, fibres);
    fibres = mix(fibres, 0.5, smoothstep(0.15, 0.4, pixel_across * 28.0));

    float density = patches * strands * mix(0.35, 1.0, fibres);

    // Fray: where the cloud is thin, fine noise breaks it into threads; the
    // cores are left whole. The edges dissolve instead of being cut.
    float fray = fbm(strand_frame * vec2(3.0, 16.0) + vec2(-3.9, 13.1), 2);
    fray = mix(fray, 0.6, smoothstep(0.15, 0.4, pixel_across * 16.0));
    density *= mix(fray * fray * 1.6, 1.0, smoothstep(0.1, 0.5, density));

    // Far toward the horizon the plane is so foreshortened that the strands
    // only shimmer; fade them into the haze.
    density *= smoothstep(0.03, 0.22, rayDir.y);

    return density * CIRRUS_MAX_OPACITY;
}

/// Radiance of cirrus seen along a ray: white, brightened toward the sun,
/// where ice scatters light strongly forward, and warmed at a low sun.
vec3 cloudRadiance(vec3 rayDir, vec3 sunDir) {
    float sunHeight = max(0.0, sunDir.y);
    float sunDot = max(0.0, dot(rayDir, sunDir));

    vec3 colour = vec3(1.0) * CIRRUS_BRIGHTNESS;
    colour += vec3(1.0, 0.97, 0.9) * pow(sunDot, 8.0) * 1.5 * sunHeight;

    float sunsetFactor = smoothstep(0.0, 0.2, sunHeight) * (1.0 - smoothstep(0.2, 0.5, sunHeight));
    colour = mix(colour, colour * vec3(1.0, 0.75, 0.5), sunsetFactor * 0.4);
    colour = mix(colour, colour * vec3(1.0, 0.84, 0.68), lowSun(sunDir.y) * 0.6);

    // Scaled alongside the sky so cloud and sky brightness stay in proportion.
    return colour * SKY_RADIANCE_SCALE;
}

// The cloud floor: a deck of cloud under the level's islands, and land far
// below it through the gaps (`rendering::sky::CloudFloor`). Both are planes the
// view ray is met with here, not geometry, so they cost only the pixels where
// the void shows, and their noise is 2D: a handful of octaves a pixel.

/// Breadth of the deck's broadest billows, m.
const float DECK_BILLOW = 70.0;

/// How far the deck drifts per second, m.
const vec2 DECK_DRIFT = vec2(0.6, 0.25);

/// Width of the soft edge between cloud and gap, in noise units.
const float DECK_EDGE = 0.035;

/// How far toward the sun the deck's lit side is felt for, m: the shading
/// compares the deck's thickness here and there, so billows facing the sun
/// are bright and their lee is shadowed.
const float DECK_LIGHT_REACH = 6.0;

/// Breadth of the land's broadest patches of wood and field, m.
const float LAND_PATCH = 260.0;

/// How much farther than the haze's visibility the deck and the land show
/// through it. Seen from above, the air is thinner than along the ground, and
/// the land has to show at all through hundreds of metres of it.
const float BELOW_CLARITY = 3.5;

/// Radiance of the land far below, before the haze: green fields and darker
/// woods, a little ochre where it is dry.
vec3 landRadiance(vec2 at, vec3 sunDir) {
    float patches = fbm(at / LAND_PATCH, 2);
    float fields = noise(at / (LAND_PATCH * 0.18) + vec2(17.3, -4.1));
    vec3 meadow = vec3(0.18, 0.27, 0.08);
    vec3 wood = vec3(0.06, 0.12, 0.04);
    vec3 dry = vec3(0.30, 0.26, 0.12);
    vec3 albedo = mix(meadow, wood, smoothstep(0.45, 0.6, patches));
    albedo = mix(albedo, dry, smoothstep(0.62, 0.75, fields) * 0.6);
    return albedo * (0.25 + max(sunDir.y, 0.0)) * SKY_RADIANCE_SCALE;
}

/// How thick the deck is at `at`, 0 in a gap to 1 at its fullest, from
/// `octaves` of its noise: the lighting needs only the broad shapes.
float deckThickness(vec2 at, float threshold, int octaves) {
    float billows = fbm(at / DECK_BILLOW, octaves);
    return smoothstep(threshold - DECK_EDGE, threshold + DECK_EDGE * 4.0, billows);
}

/// What a ray below the horizon sees: the deck, the land through its gaps,
/// each faded by the air between.
vec3 belowRadiance(vec3 rayDir, vec3 sunDir, float time, vec3 haze) {
    vec3 eye = pc.inv_view[3].xyz;
    float deck = pc.cloud_floor.x;
    float down = -rayDir.y;
    if (eye.y <= deck || down <= 0.0) return haze;
    float visibility = pc.tan_fov.z > 0.0 ? pc.tan_fov.z * BELOW_CLARITY : 1e9;

    float to_deck = (eye.y - deck) / down;
    vec2 at = eye.xz + rayDir.xz * to_deck + DECK_DRIFT * time;
    // Coverage sets the threshold the noise must clear: more cover, lower bar.
    float threshold = mix(0.68, 0.36, pc.cloud_floor.y);
    float thickness = deckThickness(at, threshold, 3);

    // Each layer is shaded only where it shows: the land not under full
    // cloud, the cloud not in a gap. Most pixels need one of the two.
    vec3 land = haze;
    if (thickness < 0.999) {
        float to_land = (eye.y - pc.cloud_floor.z) / down;
        land = landRadiance(eye.xz + rayDir.xz * to_land, sunDir);
        land = mix(land, haze, aerialCoverage(to_land, visibility));
    }
    vec3 cloud = haze;
    if (thickness > 0.001) {
        vec2 sunward_at = at + normalize(sunDir.xz + 1e-4) * DECK_LIGHT_REACH;
        float sunward = deckThickness(sunward_at, threshold, 2);
        float lit = clamp(0.55 + (thickness - sunward) * 4.0, 0.0, 1.0);
        cloud = cloudRadiance(vec3(0.0, 1.0, 0.0), sunDir) * mix(0.42, 1.05, lit);
        cloud = mix(cloud, haze, aerialCoverage(to_deck, visibility));
    }
    return mix(land, cloud, thickness);
}

void main() {
    // Computed per fragment rather than interpolated, so the sun stays circular
    // at the edges of a wide field of view.
    vec3 rayDir = computeRayDir(fragClipPos);
    vec3 sunDir = normalize(pc.sun_direction.xyz);
    float time = pc.sun_direction.w;

    // Below the horizon the sky pass only shows where a ray runs past the far
    // plane, through more air than anything drawn: it is all haze.
    vec3 color = aerialRadiance(rayDir, sunDir) + sunDiscRadiance(rayDir, sunDir);
    if (pc.cloud_floor.w > 0.0 && rayDir.y < 0.0) {
        color = belowRadiance(rayDir, sunDir, time, color);
    }

    // Over the sun disc too: cirrus passing in front of the sun veils it.
    color = mix(color, cloudRadiance(rayDir, sunDir), cloudDensity(rayDir, time));

    // Written as linear radiance. The post chain owns exposure and tonemapping;
    // resolving here would both double-tonemap and clamp the sun below the
    // bloom threshold, which is what stops it reading as a light source.
    outColor = vec4(color, 1.0);
}
