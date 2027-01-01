#version 450
#extension GL_ARB_separate_shader_objects : enable
#extension GL_ARB_shading_language_420pack : enable
#extension GL_GOOGLE_include_directive : require

// A tongue of flame: a ribbon up the middle of the flame, turned to the
// camera about its own line. What the channels hold is in `fire::tongues`.

#include "scene.glsl"

layout(location = 0) in vec3 inOnLine;
layout(location = 1) in vec4 inState;
layout(location = 2) in vec2 inCorner;
layout(location = 3) in vec3 inWay;
layout(location = 4) in float inHalfWidth;

layout(location = 0) out vec2 outCorner;
layout(location = 1) flat out vec4 outState;
// How much of its height is lost to the eye: 0 seen from the side, 1 from
// straight above.
layout(location = 2) out float outFromAbove;
// Where it is about its body, in the air, in half widths of a flame: what the
// turbulence is read by, so that flames side by side are torn alike, and a
// gust stays where it is when the camera goes round it. Up is over the lowest
// of what burns.
layout(location = 3) out vec3 outInAir;

// The geometry pipelines' push block; only the vertex stage's members.
layout(push_constant) uniform PushConstants {
    mat4 model;
    layout(offset = 96) vec4 clipPlane;
} push;

// How far the ribbon reaches below the root, as a share of the half width, so
// a flame's foot is round.
const float FOOT = 0.45;
// How far a flame is drawn towards the eye from its root, in half widths: it
// stands on the surface, and would be cut by it.
const float STAND_OFF = 0.4;
// How far the fire sways, for each metre up a flame, and how fast the sway
// travels up it, m/s.
const float SWAY = 0.34;
const float SWAY_RISE = 0.75;
// How quickly the sway changes up the fire, and across it, a metre.
const float SWAY_UP = 1.1;
const vec2 SWAY_ACROSS = vec2(0.45, 0.31);
// How fast hot gas gathers speed as it rises, m/s^2. It sets the pace of the
// whole fire: a small one flickers faster than a big one, as the root of its
// size. A quarter of what real gas does, as the true pace looks frantic.
const float BUOYANCY = 1.125;

float hash(vec2 p) {
    vec3 q = fract(vec3(p.xyx) * 0.1031);
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}

// Value noise in the plane, 0..1.
float valueNoise(vec2 p) {
    vec2 cell = floor(p);
    vec2 f = fract(p);
    vec2 w = f * f * (3.0 - 2.0 * f);
    return mix(
        mix(hash(cell), hash(cell + vec2(1.0, 0.0)), w.x),
        mix(hash(cell + vec2(0.0, 1.0)), hash(cell + vec2(1.0, 1.0)), w.x),
        w.y);
}

void main() {
    vec3 about_body = mat3(push.model) * inOnLine;
    vec3 origin = push.model[3].xyz;
    vec3 way = normalize(mat3(push.model) * inWay);
    float time = inState.z;
    float height = inState.w;

    // The whole fire sways together, more the higher up.
    vec2 gust = vec2(about_body.y * SWAY_UP - time * SWAY_RISE, dot(about_body.xz, SWAY_ACROSS));
    vec2 sway = vec2(valueNoise(gust), valueNoise(gust + 37.7)) - 0.5;
    about_body.xz += sway * SWAY * inCorner.y * height;
    vec3 on_line = origin + about_body;

    vec3 to_eye = normalize(scene.camera_pos.xyz - on_line);
    // What the eye sees of the way it runs. Looked down on, there is none,
    // and the flame is a round blot instead.
    vec3 seen = way - to_eye * dot(way, to_eye);
    float seen_length = length(seen);
    vec3 screen_up = vec3(scene.view[0][1], scene.view[1][1], scene.view[2][1]);
    vec3 along = seen_length > 0.02 ? seen / seen_length : screen_up;
    vec3 across = normalize(cross(along, to_eye));
    float from_above = 1.0 - clamp(seen_length, 0.0, 1.0);

    float below = inHalfWidth * mix(FOOT, 1.0, from_above);
    float above = inHalfWidth * from_above;
    vec3 from_line = across * inCorner.x * inHalfWidth + along * mix(-below, above, inCorner.y);
    vec3 world = on_line + from_line + to_eye * inHalfWidth * STAND_OFF;

    gl_Position = scene.proj * scene.view * vec4(world, 1.0);
    gl_ClipDistance[0] = dot(push.clipPlane, vec4(world, 1.0));
    outCorner = inCorner;
    outState = inState;
    outState.z = time * sqrt(BUOYANCY / inHalfWidth);
    outFromAbove = from_above;
    outInAir = (about_body + from_line) / inHalfWidth;
}
