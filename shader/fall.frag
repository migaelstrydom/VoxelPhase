#version 450
#extension GL_ARB_separate_shader_objects : enable
#extension GL_ARB_shading_language_420pack : enable
#extension GL_GOOGLE_include_directive : require

#include "aerial.glsl"
#include "water_scene.glsl"

// Falling water, and the foam where it lands: blended over the water's
// surfaces, by alpha.

// --- Tuning constants ---
// How fast falling water's two layers of streaks run down it, m/s.
const float SHEET_FALL_SPEED = 4.0;
const float SHEET_FALL_SPEED_FINE = 6.5;
// How far water falls clear and glassy before it is white water, m.
const float SHEET_GLASS_DROP = 0.8;
// How far above its foot falling water breaks up into the spray it lands in,
// m.
const float SHEET_FOOT_FADE = 0.7;
// How far falling water drops before it breaks up in the air, m: its ropes
// part from the first, and by the second it is all spray and gone. Only
// water falling into the void goes so far, and is followed that far
// (`VOID_DROP` in `src/water/falling/lip.rs`; a test holds them together).
const vec2 SHEET_BREAKUP = vec2(14.0, 30.0);
// How thick falling glass is when it is two-thirds opaque, m.
const float SHEET_GLASS_THICKNESS = 0.15;
// How far light wraps round a falling curtain past its terminator: white
// water scatters it, so its shadowed side is only dimmer.
const float SHEET_WRAP = 0.4;
// How much of the light falling on the far side of a curtain comes through
// it: seen from under, white water is lit from above.
const float SHEET_THROUGH = 0.8;
// Most of the sky a falling sheet mirrors where it is seen edge on. Its face
// is ruffled; mirrored whole, the line along which it turns away from the eye
// is drawn across the fall as a bright wire.
const float SHEET_MAX_MIRROR = 0.25;
// How far the ropes of white water stand out of a curtain, as the slope
// their streaks tilt its face by.
const float SHEET_RELIEF = 0.9;
// Most a patch of foam where falling water lands covers what is under it.
const float PLUNGE_OPACITY = 0.8;
// Pour depth at which falling water is a full curtain, not a few strands, m.
const float SHEET_FULL_POUR = 0.12;
// Share of the way from a fall's middle out to its frayed end past which it
// frays away.
const float FRAY_SHARE = 0.5;
// Gravity, m/s²: how long falling water has taken to drop as far as it has.
const float FALL_GRAVITY = 9.81;
// How far the head and the tail of a fall's water are torn up and down it, s
// of falling, and over how long of it each fades in.
const float FLYING_RAGGED = 0.16;
const float FLYING_EDGE = 0.03;
// How long behind its head a new fall's water is still broken white, s.
const float FLYING_HEAD = 0.3;

// Water thinner than this pours nothing that is seen, m.
const float LEAST_POUR = 0.005;

layout(location = 0) in vec3 fragNormal;
layout(location = 1) in vec3 fragWorldPos;
// Where its water left its lip.
layout(location = 4) in vec2 fragLip;
// How deep it pours over its lip, m.
layout(location = 5) in float fragPour;
// How far below its lip and its whole fall, m; which side of its curtain's
// middle, -1 to 1 between the ends of a fall's lip; and how thick the water
// is, m. On the foam where it lands the first is its fall and 1 more and
// where across the foam, -1 behind its foot to 1 at its outer edge.
layout(location = 9) in vec4 fragSheet;
// How far an end of the fall frays out.
layout(location = 10) in float fragFray;
// The way it flies, level.
layout(location = 11) in vec2 fragFace;
// How much air it had taken in as it left its lip.
layout(location = 12) in float fragAir;
// How long ago its fall began and how long ago it stopped pouring, s
// (negative while it pours): only the stretch of it its water has reached,
// and has not yet left, is drawn.
layout(location = 13) in vec2 fragLife;

layout(location = 0) out vec4 outColor;

// Sample a normal perturbation from procedural noise at a given position.
// Uses central differences on the noise heightfield.
vec3 proceduralNormal(vec2 pos, float scale, float strength) {
    float eps = 0.1;
    float h  = fbm(pos * scale);
    float hx = fbm((pos + vec2(eps, 0.0)) * scale);
    float hz = fbm((pos + vec2(0.0, eps)) * scale);
    float dx = (hx - h) / eps * strength;
    float dz = (hz - h) / eps * strength;
    return normalize(vec3(-dx, 1.0, -dz));
}

// The streaks of falling water whose water left its lip at `lip`, flying the
// way `facing` does, at height `y`: a coarse layer and a fine one, each
// falling at its own speed. They hang from the lip, so they run straight down
// a curtain however it is thrown, and are laid along whichever of the world's
// axes the curtain runs along (both, faded into each other, for one running
// between them), so they run on from each fall to the next round any lip.
vec2 sheetStreaks(vec2 lip, vec2 facing, float y, float time) {
    vec2 weight = facing * facing;
    weight /= max(weight.x + weight.y, 1.0e-4);
    // How far along the lip one pixel covers: seen edge on, a curtain's
    // streaks are finer than its pixels, and are left out before they alias.
    vec2 grain = fwidth(lip);
    vec2 streaks = vec2(0.0);
    for (int axis = 0; axis < 2; axis++) {
        // A curtain facing along x runs along z, and the other way about.
        float share = axis == 0 ? weight.x : weight.y;
        if (share < 0.03) {
            continue;
        }
        float along = axis == 0 ? lip.y : lip.x + 31.7;
        float pixel = axis == 0 ? grain.y : grain.x;
        vec2 laid = vec2(
            fbm(vec2(along * 6.0, (y + time * SHEET_FALL_SPEED) * 0.35)),
            fbm(vec2(along * 14.0 + 3.1, (y + time * SHEET_FALL_SPEED_FINE) * 0.7))) / 1.5;
        vec2 blurred = smoothstep(vec2(0.25), vec2(0.6), pixel * vec2(6.0, 14.0));
        streaks += share * mix(laid, vec2(0.5), blurred);
    }
    return streaks;
}

// The face normal `N` tilted by the slope of a height `h` laid over the
// surface, from its screen-space derivatives (Mikkelsen 2010): relief with
// no second look at the height.
vec3 embossed(vec3 N, float h, float scale) {
    vec3 across = dFdx(fragWorldPos);
    vec3 down = dFdy(fragWorldPos);
    vec3 r1 = cross(down, N);
    vec3 r2 = cross(N, across);
    float area = dot(across, r1);
    vec3 slope = sign(area) * (dFdx(h) * r1 + dFdy(h) * r2);
    return normalize(abs(area) * N - scale * slope);
}

// How much of a fall's water is there `seconds` into its fall, 0 to 1: none
// ahead of its first water, which has fallen only as long as the fall has
// run, and none behind its last, which left the lip when it stopped. Each
// end is `ragged` (-0.5 to 0.5) by a share of a second, so the water's head
// and tail are torn, not cut.
float flying(float seconds, float ragged) {
    float torn = ragged * FLYING_RAGGED;
    float head = fragLife.x - seconds + torn;
    float tail = seconds - fragLife.y + torn;
    return smoothstep(0.0, FLYING_EDGE, head) * smoothstep(0.0, FLYING_EDGE, tail);
}

// Falling water at a fragment.
struct Sheet {
    // How far it has fallen from its lip, and how far its foot lies below
    // it, m.
    float drop;
    float fall;
    // Where across its lip it lies, 0 in the middle to 1 at an end.
    float across;
    // The face seen: the pipeline culls the one turned away.
    vec3 face;
    // Its streaks: the coarse layer, and both layers blended into ropes.
    float coarse;
    float strands;
    // How long its water has been falling, s.
    float seconds;
    // How white it is, 0 for glass to 1 for white water.
    float aerated;
    // How full a curtain it pours, and how much of its glass's depth it
    // has, 0 to 1.
    float pour;
    float body;
};

Sheet sheetHere(float time) {
    Sheet s;
    s.drop = max(fragSheet.x, 0.0);
    s.fall = max(fragSheet.y, 1.0e-3);
    s.across = abs(fragSheet.z);
    s.face = normalize(fragNormal);
    vec2 facing = dot(fragFace, fragFace) > 1.0e-6 ? normalize(fragFace) : vec2(1.0, 0.0);
    vec2 streaks = sheetStreaks(fragLip, facing, fragWorldPos.y, time);
    s.coarse = streaks.x;
    s.strands = 0.6 * streaks.x + 0.4 * streaks.y;

    // It takes in air as it falls; a jet bursts out white already, and so
    // does the head of water that has only just begun to fall.
    s.seconds = sqrt(2.0 * s.drop / FALL_GRAVITY);
    float head = 1.0 - smoothstep(0.0, FLYING_HEAD, fragLife.x - s.seconds);
    float air = max(clamp(fragAir, 0.0, 1.0), head);
    // Its under face springs clear of the ledge torn and white: only its
    // top slides over the lip as glass.
    bool under = s.face.y < -1.0e-3;
    air = under ? 1.0 : air;
    s.aerated = 1.0 - (1.0 - air) * (1.0 - smoothstep(0.0, SHEET_GLASS_DROP, s.drop));
    s.pour = smoothstep(0.0, SHEET_FULL_POUR, fragPour);
    // Thick glass is deep green and hides what is behind it.
    float thickness = max(fragSheet.w, 0.0);
    s.body = 1.0 - exp(-thickness / SHEET_GLASS_THICKNESS);
    return s;
}

// How much of what is behind falling water it hides, 0 to 1: its alpha,
// with `fresnel` of the sky mirrored in its glass, `behindDepth` m in front
// of what is behind it.
float sheetCover(Sheet s, float fresnel, float behindDepth) {
    // Glass is clear where it is thin and deep where it is thick; white
    // water is ropes with air between them, closing up where much pours and
    // where the body is thick.
    float glassAlpha = min(mix(0.25, 0.96, s.body) + 0.25 * fresnel, 1.0) * mix(0.4, 1.0, s.pour);
    float full = max(s.pour, s.body);
    float strandAlpha = smoothstep(0.62 - 0.4 * full, 0.82 - 0.35 * full, s.strands + 0.12 * s.aerated);
    float alpha = mix(glassAlpha, mix(0.92, 0.98, s.body) * strandAlpha, s.aerated);
    // It breaks up over the white water at its foot.
    alpha *= smoothstep(0.0, SHEET_FOOT_FADE * (0.5 + s.coarse), s.fall - s.drop);
    // Falling far, it breaks up in the air: its ropes part, thinnest first,
    // and the last of them go to spray.
    float broken = smoothstep(SHEET_BREAKUP.x, SHEET_BREAKUP.y, s.drop);
    alpha *= smoothstep(1.15 * broken - 0.15, 1.15 * broken, s.strands);
    // A frayed end thins out into strands and is gone.
    float frayed = s.across + (s.coarse - 0.5) * FRAY_SHARE;
    alpha *= 1.0 - fragFray * smoothstep(1.0 - FRAY_SHARE, 1.0, frayed);
    // Where it runs against rock, it fades into it rather than cutting it.
    alpha *= smoothstep(0.0, 0.12, behindDepth);
    alpha *= flying(s.seconds, s.strands - 0.5);
    return alpha;
}

// Water falling over an edge, a body with a top face and an under face:
// clear glass where it leaves the lip, as deep as it is thick; white water in
// ropes as it falls and takes in air; breaking up over the pool at its foot.
// Blended over what is drawn, by alpha.
vec4 shadeFall(vec3 V, vec3 L, float behindDepth, float time) {
    Sheet s = sheetHere(time);

    // Lit by its own shape, so the curl over the lip and the round of the
    // curtain show; its ropes stand out of it as it turns white (the coarse
    // ones: the fine layer's would comb its highlights into hairs), and the
    // noise ruffles it.
    vec3 sheetN = embossed(s.face, s.coarse, SHEET_RELIEF * s.aerated);
    vec3 noiseN = proceduralNormal(fragWorldPos.xz + vec2(0.3, 0.2) * time, 0.5, 0.07);
    sheetN = normalize(sheetN + 0.35 * vec3(noiseN.x, 0.0, noiseN.z));
    float lit = dot(sheetN, L);
    float wrapped = clamp((max(lit, -SHEET_THROUGH * lit) + SHEET_WRAP) / (1.0 + SHEET_WRAP), 0.0, 1.0);
    float skyward = 0.5 + 0.5 * abs(sheetN.y);
    vec3 H = normalize(L + V);
    float NdotH = max(dot(sheetN, H), 0.0);
    float fresnel = min(0.02 + 0.98 * pow(1.0 - max(dot(sheetN, V), 0.0), 5.0), SHEET_MAX_MIRROR);
    vec3 sky = mix(vec3(0.6, 0.7, 0.8), vec3(0.25, 0.4, 0.7), max(reflect(-V, sheetN).y, 0.0));
    vec3 tint = mix(vec3(0.10, 0.30, 0.32), vec3(0.03, 0.15, 0.17), s.body);
    vec3 glass = mix(tint, sky, 0.1 + 0.6 * fresnel)
        + vec3(1.0, 0.95, 0.8) * pow(NdotH, 96.0) * 0.6;
    // White water is brightest on its ropes and bluer in the hollows between.
    vec3 white = mix(vec3(0.62, 0.78, 0.9), vec3(0.94, 0.97, 1.0), smoothstep(0.25, 0.7, s.strands))
        * (0.5 + 0.42 * wrapped + 0.15 * skyward)
        + vec3(1.0, 0.95, 0.8) * pow(NdotH, 24.0) * 0.15;
    vec3 color = mix(glass, white, s.aerated * (0.6 + 0.4 * s.strands));
    return vec4(color, sheetCover(s, fresnel, behindDepth));
}

// Foam churned up where falling water lands, lying on the water round its
// foot: `fragSheet.x` past the fall by 1 and where across the patch it lies,
// from -1 behind the foot, under the fall, to 1 at its outer edge. White and
// boiling at the foot, breaking into patches and thinning out to nothing at
// its edges.
vec4 shadePlunge(vec3 L, float time) {
    float outward = abs(fragSheet.x - fragSheet.y - 1.0);
    vec2 xz = fragWorldPos.xz;
    // The foam is carried out from the foot as it breaks up.
    vec2 drift = fragFace * (0.6 * time) + vec2(0.31, -0.27) * time;
    float billows = fbm(xz * 1.7 - drift) / 1.5;
    float froth = fbm(xz * 5.5 - drift * 1.8 + 3.7) / 1.5;
    // Solid at the foot, in billows further out, gone before its edge, which
    // the billows carry in and out.
    float churn = 1.0 - outward;
    float cover = smoothstep(0.0, 0.6, 0.9 * churn + 1.3 * (billows - 0.5) - 0.05);
    cover *= 1.0 - smoothstep(0.45, 0.95, outward + 0.5 * (billows - 0.5));
    float pour = smoothstep(0.0, SHEET_FULL_POUR, fragPour);
    float alpha = cover * pour * mix(0.55, 1.0, froth) * PLUNGE_OPACITY;
    // The ends of a fall's foam thin out too.
    float frayed = abs(fragSheet.z) + (billows - 0.5) * FRAY_SHARE;
    alpha *= 1.0 - fragFray * smoothstep(1.0 - FRAY_SHARE, 1.0, frayed);
    // There is foam only while water is landing.
    alpha *= flying(sqrt(2.0 * fragSheet.y / FALL_GRAVITY), billows - 0.5);
    vec3 color = vec3(0.92, 0.96, 1.0) * (0.74 + 0.2 * max(L.y, 0.0) + 0.16 * froth);
    return vec4(color, alpha);
}

void main() {
    if (fragPour < LEAST_POUR) {
        discard;
    }
    float time = fpc.projParams.z;
    float near = fpc.projParams.x;
    float far = fpc.projParams.y;
    vec3 L = normalize(fpc.sunDir.xyz);
    vec4 fall;
    // Past its foot, falling water is the foam where it lands.
    if (fragSheet.x > fragSheet.y) {
        fall = shadePlunge(L, time);
    } else {
        vec2 screenUV = gl_FragCoord.xy / fpc.screenParams.xy;
        float behind = linearizeDepth(texture(depthSampler, screenUV).r, near, far);
        float behindDepth = max(behind - linearizeDepth(gl_FragCoord.z, near, far), 0.0);
        vec3 V = normalize(fpc.cameraPos.xyz - fragWorldPos);
        fall = shadeFall(V, L, behindDepth, time);
    }
    outColor = vec4(applyAerialPerspective(fall.rgb, fragWorldPos, fpc.cameraPos, L), fall.a);
}
