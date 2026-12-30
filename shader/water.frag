#version 450
#extension GL_ARB_separate_shader_objects : enable
#extension GL_ARB_shading_language_420pack : enable
#extension GL_GOOGLE_include_directive : require

#include "ripple.glsl"
#include "swell.glsl"
#include "chop.glsl"
#include "aerial.glsl"
#include "water_scene.glsl"

// --- Tuning constants ---
const float REFRACTION_STRENGTH = 0.01;
const float SSS_INTENSITY = 1.9;
// Extinction of light along a ray through the water body, per metre and per
// channel. Red goes first, then green: what lies under the water turns from
// its own colour through turquoise and teal to the water's own blue as the
// ray through the water lengthens. Red goes at half the rate of real water's:
// an eye adapts to the light around it and does not see the full shift, and
// at the real rate a red fish a metre down reads green, a white floor reads as
// a swimming pool's and a blast's flash on it turns cyan.
const vec3  WATER_EXTINCTION = vec3(0.12, 0.06, 0.05);
// Light the water body scatters back towards the eye, where the ray through it
// is long enough that nothing behind shows: deep water's own colour.
const vec3  WATER_SCATTER = vec3(0.02, 0.08, 0.17);
const vec3  SSS_COLOR = vec3(0.15, 0.5, 0.4);
// How long the noise is carried by the flow before it starts over, s. Two
// phases half a period apart cross-fade, each faded out as it starts over,
// so the noise is never carried further than a period's flow: carried for
// ever, the small currents of still water would shear it into swirls.
const float FLOW_PERIOD = 2.0;
// Steepest a ripple may tilt the normal: past this the surface is noise.
const float MAX_RIPPLE_SLOPE = 1.0;
// Foam the water carries (`fragAir` on the surface): how far past covering
// the water it must lie to cover it whole, and over what share of the
// billows' range its patches' edges fade.
const float RIDING_FOAM_FULL = 1.2;
const float RIDING_FOAM_EDGE = 0.4;
// Depths of water over which it comes to carry its foam, m.
const vec2 RIDING_FOAM_DEPTH = vec2(0.03, 0.2);
// Water churned full of air under its foam: its colour, and how far the
// water under the thickest foam is turned to it.
const vec3 AERATED_COLOR = vec3(0.62, 0.86, 0.88);
const float AERATED_SHARE = 0.4;
// --- Soft edges ---
// Length of view ray through the water over which a surface fades in where
// it meets what is behind it, m: the waterline against a bank, a body, the
// thin film of an advancing front.
const float CONTACT_SOFTNESS = 0.04;
// Ground over which a surface fades in past its shore depth, m, and the
// least wet depth it fades over: a shoreline across a cell is a contour of
// depths interpolated over its triangles, so it would otherwise show their
// edges. Measured on the ground, it is as soft over deep water running into
// a bank as over a thin film. A film thinner than the least reads as wet
// ground rather than a surface: on a steep face its cells' quads would
// stand out from the slope as slivers.
const float SHORE_SOFTNESS = 0.12;
const float SHORE_SOFTNESS_DEPTH = 0.04;
// How far noise moves both, as a share of their width: enough to lose the
// triangles in a wandering, lapping edge.
const float EDGE_WANDER = 1.2;
// Ground over which the edge carries a frill of foam, m: where the water
// thins out over a beach or an advancing front, not up a wall.
const float EDGE_FOAM_REACH = 0.35;
// Slopes of the ground under the water, rise over run, over which its edge
// stops frothing: a beach froths, a wall does not.
const vec2 FROTHING_SLOPE = vec2(0.4, 1.0);
// Depths of water, as the field has them, over which a surface stops taking
// its depth from what is behind it, m.
const vec2 GROUND_TRUSTED_DEPTH = vec2(0.15, 0.3);
// How far the ground behind a surface the field has shallow may lie below
// the field's depth before the surface is taken to stand in the air, m,
// fading out over the second: a film on a bank steeper than its column can
// draw, seen against the slope below it.
const vec2 LIFTED_GAP = vec2(0.05, 0.12);
// Wet depth under which a surface is near enough an edge to wander and carry
// its foam, m: past it neither is ever seen however steep the shore, so
// neither is worked out.
const float FOAMY_DEPTH = 0.6;
// Speeds over which running water turns to lace of white water, m/s.
const vec2 WHITE_WATER_SPEED = vec2(1.2, 3.5);
// How far white water's lace is drawn out along the current.
const float LACE_STRETCH = 3.0;
// Fastest the flow carries the noise and foam, m/s. A pattern carried by a
// flow that differs from pixel to pixel is sheared by the difference times
// the period; past this speed water reads as fast by its streaks, and the
// shear would only tear them.
const float MAX_CARRY_SPEED = 1.5;

layout(location = 1) in vec3 fragWorldPos;
// The ripple tile under this fragment, or -1 where none is awake, and the
// tile's corner.
layout(location = 2) flat in int fragLayer;
layout(location = 3) flat in vec2 fragTileOrigin;
// A river surface's flow velocity, its depth of water here and the depths it
// is drawn over; zero flow and an unbounded range for still water.
layout(location = 4) in vec2 fragFlow;
layout(location = 5) in float fragWetDepth;
layout(location = 6) flat in vec2 fragWetRange;
// The swell under this fragment: (amplitude with its shore fade, phase,
// clock, the wind sea's peak wavelength from wind.glsl); zero amplitude where
// there is none.
layout(location = 7) in vec4 fragSwell;
// Whether this is a tile's own fine grid, which covers the whole tile and is
// masked to its body's columns.
layout(location = 8) flat in int fragMasked;
// How much foam the water carries, 0 to 1.
layout(location = 12) in float fragAir;

layout(location = 0) out vec4 outColor;

// Where the scene behind a water surface lies, seen through the point
// `surface` of it `surfaceDist` from the eye (view depth) at `uv`.
vec3 behindSurface(vec2 uv, vec3 surface, float surfaceDist, float near, float far) {
    float behindDist = linearizeDepth(texture(depthSampler, uv).r, near, far);
    return fpc.cameraPos.xyz + (surface - fpc.cameraPos.xyz) * (behindDist / surfaceDist);
}

// How steeply the ground behind a surface rises, rise over run, from the
// depth behind it one pixel either way along each screen axis. Each axis takes
// the side nearer in depth, so across the silhouette of a body or a bank in
// front of the water it reads the ground on its own side, never the jump.
// The surface itself is smooth, so its neighbours come from its derivatives.
float groundSlope(vec2 uv, vec3 surface, float surfaceDist, vec3 behind, float near, float far) {
    vec2 pixel = 1.0 / fpc.screenParams.xy;
    float steepest = 0.0;
    for (int axis = 0; axis < 2; axis++) {
        vec2 step = axis == 0 ? vec2(pixel.x, 0.0) : vec2(0.0, pixel.y);
        vec3 surfaceStep = axis == 0 ? dFdx(surface) : dFdy(surface);
        float distStep = axis == 0 ? dFdx(surfaceDist) : dFdy(surfaceDist);
        vec3 ahead = behindSurface(uv + step, surface + surfaceStep, surfaceDist + distStep, near, far);
        vec3 back = behindSurface(uv - step, surface - surfaceStep, surfaceDist - distStep, near, far);
        vec3 toward = distance(ahead, behind) < distance(back, behind) ? ahead - behind : behind - back;
        steepest = max(steepest, abs(toward.y) / max(length(toward.xz), 1.0e-4));
    }
    return steepest;
}

// Foam's lace: the borders between drifting cells, as bubbles crowd. One at
// the borders, falling to zero within `width` of them.
float foamLace(vec2 p, float time, float width) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    float nearest = 8.0;
    float second = 8.0;
    for (int y = -1; y <= 1; y++) {
        for (int x = -1; x <= 1; x++) {
            vec2 g = vec2(float(x), float(y));
            vec2 o = hash2(i + g);
            o = 0.5 + 0.45 * sin(time * 0.8 + 6.2831 * o);
            vec2 r = g + o - f;
            float d = dot(r, r);
            if (d < nearest) {
                second = nearest;
                nearest = d;
            } else if (d < second) {
                second = d;
            }
        }
    }
    return 1.0 - smoothstep(0.0, width, sqrt(second) - sqrt(nearest));
}

// Lace drawn out along the current. A frame turned to the flow at every
// pixel would carry the pattern round the world's origin wherever the flow
// turns, and stretch it from there wherever it speeds up: over a breach it
// drew a map's contours. So the streaks are laid in fixed frames an eighth
// of a turn apart, all at one stretch, and the two nearest the flow fade
// into each other.
float streakedLace(vec2 p, vec2 downstream, float time) {
    const float EIGHTH = 0.78539816;
    // The flow's bearing in eighths of a turn; a streak has no head or tail,
    // so half a turn on is the same frame.
    float bearing = mod(atan(downstream.y, downstream.x) / EIGHTH, 4.0);
    float first = floor(bearing);
    float blend = smoothstep(0.25, 0.75, bearing - first);
    float lace = 0.0;
    for (int k = 0; k < 2; k++) {
        float weight = k == 0 ? 1.0 - blend : blend;
        if (weight <= 0.0) {
            continue;
        }
        float frame = mod(first + float(k), 4.0);
        float angle = frame * EIGHTH;
        vec2 along = vec2(cos(angle), sin(angle));
        vec2 laid = vec2(dot(p, along) / LACE_STRETCH, dot(p, vec2(-along.y, along.x)));
        lace += weight * foamLace(laid + 5.7 * frame, time, 0.4);
    }
    return lace;
}

// Where the scene seen through the water at `screenUV` is looked up, for
// something `opticalDepth` metres of view ray beyond the surface. Nothing
// under 0.5 m shifts: at that depth the offset would be too small to clear
// an object's silhouette, and would only fringe it.
vec2 refractedLookup(vec2 screenUV, vec3 N, float opticalDepth) {
    float refractionDepth = smoothstep(0.5, 2.0, opticalDepth) * 3.0;
    vec2 offset = N.xz * REFRACTION_STRENGTH * refractionDepth;
    return clamp(screenUV + offset, vec2(0.001), vec2(0.999));
}

void main() {
    // How much ground a pixel covers, taken before any fragment is discarded.
    float footprint = max(length(dFdx(fragWorldPos.xz)), length(dFdy(fragWorldPos.xz)));

    // A tile's fine grid covers its whole 8 m square; only its body's
    // columns are this body's water.
    if (fragMasked != 0 && isnan(rippleFloorAt(fragLayer, fragWorldPos.xz - fragTileOrigin))) {
        discard;
    }

    float time = fpc.projParams.z;
    float near = fpc.projParams.x;
    float far = fpc.projParams.y;
    vec2 screenUV = gl_FragCoord.xy / fpc.screenParams.xy;

    // How far below the surface whatever is behind this pixel lies, m: the
    // ground's own depth, to the pixel, where the field's is a column's.
    float terrainDepthRaw = texture(depthSampler, screenUV).r;
    float waterDepthRaw = gl_FragCoord.z;
    float terrainDist = linearizeDepth(terrainDepthRaw, near, far);
    float waterDist = linearizeDepth(waterDepthRaw, near, far);
    vec3 behindPos = fpc.cameraPos.xyz + (fragWorldPos - fpc.cameraPos.xyz) * (terrainDist / waterDist);
    float groundDepth = fragWorldPos.y - behindPos.y;

    float fieldSlope = fwidth(fragWetDepth) / max(footprint, 1.0e-4);
    float slope = groundSlope(screenUV, fragWorldPos, waterDist, behindPos, near, far);

    // Where the field has the water shallow, it is as deep as what is behind
    // it, where that is shallower still: a beach's edge, to the pixel. Water
    // the field has deep is taken at its word: what stands shallow in it is
    // a body, not the ground, and stays under the water; and where deep water
    // meets a wall, the wall cuts it, softened only by the contact below. A
    // skirt reads the field's depth at its cell's edge.
    float trust = 1.0 - smoothstep(GROUND_TRUSTED_DEPTH.x, GROUND_TRUSTED_DEPTH.y, fragWetDepth);
    bool byGround = groundDepth < fragWetDepth && trust > 0.0;
    float wetDepth = byGround ? mix(fragWetDepth, groundDepth, trust) : fragWetDepth;
    // How fast the water thins across the ground, per metre of it.
    float thinning = byGround ? mix(fieldSlope, slope, trust) : fieldSlope;
    // Shallow water lies on the ground: where what is behind it lies well
    // below the field's depth, its quad stands in the air over a drop its
    // column cannot draw, and there is no water there.
    float lifted = trust * smoothstep(LIFTED_GAP.x, LIFTED_GAP.y, groundDepth - fragWetDepth);

    // A river surface is drawn only where its water is deep enough: past its
    // shore depth it fades in over a wandering edge, not a cut along its
    // triangles.
    // Only water near an edge wanders; deep water against a wall fades into
    // it straight.
    bool nearEdge = wetDepth - fragWetRange.x < FOAMY_DEPTH;
    float wander = nearEdge
        ? fbm(fragWorldPos.xz * 2.3 + vec2(time * 0.21, -time * 0.17)) / 1.5 - 0.5
        : 0.0;
    if (wetDepth > fragWetRange.y) {
        discard;
    }
    float shoreWidth = max(SHORE_SOFTNESS_DEPTH,
                           thinning * SHORE_SOFTNESS);
    float shore = smoothstep(0.0, shoreWidth,
                             wetDepth - fragWetRange.x + wander * EDGE_WANDER * shoreWidth)
        * (1.0 - lifted);
    if (shore <= 0.0) {
        discard;
    }

    // --- The chop ---
    // Running water carries its detail downstream: the chop and foam are
    // carried with the flow, in two phases that start over in turn.
    vec2 worldXZ = fragWorldPos.xz;
    vec2 flow = fragFlow;
    float speed = length(flow);
    float phases[2] = float[2](fract(time / FLOW_PERIOD), fract(time / FLOW_PERIOD + 0.5));
    float firstWeight = 1.0 - abs(1.0 - 2.0 * phases[0]);
    // Faster water runs rougher, and the wind gusts and lulls in patches.
    float gust = smoothstep(0.6, 1.4, valueNoise(worldXZ / CHOP_GUST_SIZE - CHOP_GUST_DRIFT * time));
    float roughness = (1.0 + 0.2 * min(speed, 2.0)) * mix(CHOP_GUST_RANGE.x, CHOP_GUST_RANGE.y, gust);
    bool flowing = speed > 1.0e-3;
    float peak = chopPeak(fragSwell.w, speed);
    vec2 chopSlope = !flowing ? chopSlopeAt(worldXZ, roughness, peak, footprint) : vec2(0.0);
    float whiteNoise = 0.0;
    float lace = 0.0;
    // Foam is drawn out along the current where it runs white, and lies as
    // it falls where the water is slow.
    vec2 downstream = speed > 1.0e-3 ? flow / speed : vec2(1.0, 0.0);
    float streaked = smoothstep(0.6 * WHITE_WATER_SPEED.x, WHITE_WATER_SPEED.x, speed);
    vec2 carrying = flow * min(1.0, MAX_CARRY_SPEED / max(speed, 1.0e-3));
    // Lace is dear and only shows where water runs fast or thins out to an
    // edge; open water goes without.
    // A film has no foam to carry: it is what is left when the foam's water
    // has run out from under it.
    float riding = clamp(fragAir, 0.0, 1.0)
        * smoothstep(RIDING_FOAM_DEPTH.x, RIDING_FOAM_DEPTH.y, wetDepth);
    bool foamy = speed > WHITE_WATER_SPEED.x || nearEdge || riding > 0.02;
    for (int p = 0; p < 2; p++) {
        // Each phase starts over at its own offset, so the restart is not
        // seen as the same pattern coming back.
        vec2 carried = -carrying * phases[p] * FLOW_PERIOD + vec2(0.5 * float(p), 0.37 * float(p));
        float weight = p == 0 ? firstWeight : 1.0 - firstWeight;
        if (flowing) {
            // No offset of its own: the waves already differ from one restart
            // to the next, and as the current dies away both phases must come
            // to the still water's chop, or a seam shows where it stops.
            vec2 drifted = worldXZ - carrying * phases[p] * FLOW_PERIOD;
            chopSlope += weight * chopSlopeAt(drifted, roughness, peak, footprint);
        }
        whiteNoise += weight * fbm(worldXZ * 2.0 + carried * 2.0);
        if (foamy) {
            vec2 laid = (worldXZ + carried) * 2.2;
            if (streaked < 1.0) {
                lace += weight * (1.0 - streaked) * foamLace(laid, time, 0.4);
            }
            if (streaked > 0.0) {
                lace += weight * streaked * streakedLace(laid, downstream, time);
            }
        }
    }

    // The ripples' normal is read per pixel where a tile is awake; the
    // swell's slope is added to it.
    vec3 rippleN = vec3(0.0, 1.0, 0.0);
    if (fragLayer >= 0) {
        float extent = float(RIPPLE_COLUMNS) * RIPPLE_COLUMN;
        vec2 local = clamp(worldXZ - fragTileOrigin, vec2(0.0), vec2(extent));
        vec2 slope = rippleGradientAt(fragLayer, local);
        float steepness = length(slope);
        slope *= steepness > MAX_RIPPLE_SLOPE ? MAX_RIPPLE_SLOPE / steepness : 1.0;
        rippleN = normalize(vec3(-slope.x, 1.0, -slope.y));
    }
    vec2 swellSlope = swellSlopeAt(worldXZ, fragSwell.z, fragSwell.x, fragSwell.y, footprint);
    vec3 vertexN = normalize(vec3(
        rippleN.x / rippleN.y - swellSlope.x,
        1.0,
        rippleN.z / rippleN.y - swellSlope.y
    ));

    // The chop's slope on top of the vertex normal's.
    vec3 N = normalize(vec3(
        vertexN.x / vertexN.y - chopSlope.x,
        1.0,
        vertexN.z / vertexN.y - chopSlope.y
    ));

    vec3 V = normalize(fpc.cameraPos.xyz - fragWorldPos);

    vec3 L = normalize(fpc.sunDir.xyz);


    // --- Volumetric depth from depth buffer ---
    float opticalDepth = max(terrainDist - waterDist, 0.0);

    float depthFactor = 1.0 - exp(-opticalDepth * 0.06);

    // --- Screen-space refraction ---

    // Offset UV by the water normal's XZ. How far something under the water
    // appears to shift depends on its own depth below the surface, not on the
    // depth behind this pixel: a shallow object over a deep floor barely
    // moves. A first lookup is offset by the depth behind this pixel; where it
    // lands on something shallower, the offset is cut down to that depth and
    // looked up again. Otherwise the floor around a shallow object reaches
    // across onto it, and the object shows twice: in place, and refracted
    // around itself.
    vec2 firstUV = refractedLookup(screenUV, N, opticalDepth);
    float firstDist = linearizeDepth(texture(depthSampler, firstUV).r, near, far);
    float firstOpticalDepth = max(firstDist - waterDist, 0.0);
    vec2 refractedUV = refractedLookup(screenUV, N, min(opticalDepth, firstOpticalDepth));

    // Reject refraction offsets that land on pixels above the water surface
    // (e.g. a character's head poking out). If the depth at the refracted UV
    // is closer than the water fragment, fall back to the undistorted UV.
    float refractedDepthRaw = texture(depthSampler, refractedUV).r;
    if (refractedDepthRaw < waterDepthRaw) {
        refractedUV = screenUV;
        refractedDepthRaw = terrainDepthRaw;
    }

    vec3 terrainColor = texture(colorSampler, refractedUV).rgb;

    float refractedTerrainDist = linearizeDepth(refractedDepthRaw, near, far);
    float refractedOpticalDepth = max(refractedTerrainDist - waterDist, 0.0);

    // What survives the water between the eye and what is behind it, per
    // channel, along the ray to the refracted point (the one shown).
    vec3 transmittance = exp(-WATER_EXTINCTION * refractedOpticalDepth);

    // --- Fresnel reflectance (Schlick approximation) ---
    float F0 = 0.02;
    float NdotV = max(dot(N, V), 0.0);
    float fresnel = F0 + (1.0 - F0) * pow(1.0 - NdotV, 5.0);

    // The sky the surface mirrors, from the sky model the sky pass draws. A
    // reflected ray that dips below the horizon on a wave's back sees the
    // horizon, as `aerialRadiance` does, not the ground tone under it.
    vec3 R = reflect(-V, N);
    vec3 reflectionColor = aerialRadiance(R, L);

    // The water's own light (only this gets diffuse lighting): what the body
    // scatters back, taking each channel's place as that channel is absorbed.
    float NdotL = max(dot(N, L), 0.0);
    vec3 scattered = WATER_SCATTER * (0.5 + 0.5 * NdotL);
    vec3 waterBody = terrainColor * transmittance + scattered * (1.0 - transmittance);

    // Blend water body with reflection via Fresnel.
    vec3 color = mix(waterBody, reflectionColor, fresnel);

    // --- Specular highlight (Blinn-Phong) ---
    vec3 H = normalize(L + V);
    float NdotH = max(dot(N, H), 0.0);
    float spec = pow(NdotH, 256.0);
    vec3 sunColor = vec3(1.0, 0.95, 0.8);
    color += sunColor * spec * 0.8;

    // --- Subsurface scattering approximation ---
    float sss = pow(max(dot(V, -L), 0.0), 4.0) * (1.0 - depthFactor) * SSS_INTENSITY;
    color += SSS_COLOR * sss;

    // --- Foam: a frill along the edge, lace where a river runs fast ---
    // Both are lace broken into patches, so neither reads as a net.
    float patches = smoothstep(0.3, 0.8, whiteNoise / 1.5);
    // Patches of froth, laced inside: never the lace's net on its own.
    float froth = patches * (0.45 + 0.55 * lace);
    float foamDepth = shoreWidth / SHORE_SOFTNESS * EDGE_FOAM_REACH;
    float edge = 1.0 - smoothstep(0.0, foamDepth,
                                  wetDepth - fragWetRange.x + wander * foamDepth);
    // Water thinning up a wall is no beach: only a gentle shore froths.
    float edgeFoam = edge * mix(0.15, 0.5, froth) * (1.0 - smoothstep(FROTHING_SLOPE.x, FROTHING_SLOPE.y, thinning));
    float whiteWater = smoothstep(WHITE_WATER_SPEED.x, WHITE_WATER_SPEED.y, speed) * froth * 0.6;
    // Foam the water carries from where it was made lies in billows that
    // close up where it is thick and break into flecks as it thins, over
    // water turned pale by the air churned into it.
    float billows = smoothstep(0.25, 0.75, whiteNoise / 1.5);
    float cover = smoothstep(0.0, RIDING_FOAM_EDGE, riding * RIDING_FOAM_FULL - (1.0 - billows));
    // Laced inside where it is thin, never the lace's net on its own, and
    // closing up where it lies thick.
    float thick = smoothstep(0.5, 1.0, riding);
    float ridingFoam = cover * mix(0.3 + 0.7 * lace, 0.5 + 0.4 * lace, thick);
    vec3 foamColor = vec3(0.9, 0.95, 1.0) * (0.8 + 0.2 * NdotL);
    // The pale water follows the billows too: by the foam's amount alone
    // its edge is the straight edge of the cells that hold it.
    float churned = smoothstep(0.1, 1.0, riding * (0.5 + billows));
    color = mix(color, AERATED_COLOR * (0.55 + 0.45 * NdotL), AERATED_SHARE * churned);
    float foamFactor = max(max(edgeFoam, whiteWater), ridingFoam);
    color = mix(color, foamColor, foamFactor);

    // --- Soft edges: fade into what is behind where the water thins ---
    // Against a bank or a body, and across a thin film, the view ray
    // crosses little water.
    float contact = smoothstep(0.0, CONTACT_SOFTNESS,
                               opticalDepth + wander * EDGE_WANDER * CONTACT_SOFTNESS);
    float coverage = shore * contact;
    if (coverage < 0.004) {
        discard;
    }
    vec3 behind = texture(colorSampler, screenUV).rgb;
    // Only the water's own colour: what is behind it was hazed when it was drawn.
    color = applyAerialPerspective(color, fragWorldPos, fpc.cameraPos, L);

    // Scene radiance, like `colorSampler`: the water is drawn into the HDR
    // scene target and resolved with everything around it.
    outColor = vec4(mix(behind, color, coverage), 1.0);
}
