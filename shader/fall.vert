#version 450
#extension GL_ARB_separate_shader_objects : enable
#extension GL_ARB_shading_language_420pack : enable
#extension GL_GOOGLE_include_directive : require

#include "river_lift.glsl"

// Falling water: a body with a top face and an under face, and the foam where it
// lands. Its top moves with the waves on the surface it hangs from, at the point
// it hangs from, and its foot with those on the water it lands in.
layout(location = 0) in vec3 inPosition;
layout(location = 1) in vec4 inHung;    // where it hangs from the surface (x, height, z) and the depth of water there, or 0
layout(location = 2) in vec2 inLip;     // where the water left its lip, x and z
layout(location = 3) in vec2 inFace;    // the way it flies, level
layout(location = 4) in vec4 inSheet;   // (drop below its lip, whole fall, side, thickness)
layout(location = 5) in vec3 inNormal;
layout(location = 6) in vec3 inWater;   // (how deep it pours, how far its end frays out, the air in it)
layout(location = 7) in vec2 inLife;    // when it began and when it stopped pouring, on the water's clock

layout(location = 0) out vec3 fragNormal;
layout(location = 1) out vec3 fragWorldPos;
layout(location = 2) out vec2 fragLip;
layout(location = 3) out vec3 fragWater;
layout(location = 4) out vec4 fragSheet;
layout(location = 5) out vec2 fragFace;
layout(location = 6) out vec2 fragLife;

// How far a fall's frayed end reaches out past the end of its lip, m, for the
// fragment shader to fray away to nothing.
const float FRAY_REACH = 0.25;

void main() {
    vec2 square = vec2(-inFace.y, inFace.x);
    vec3 position = inPosition;
    position.xz += square * inSheet.z * inWater.y * FRAY_REACH;
    float top = inHung.w > 0.0 ? riverLift(inHung.xz, inHung.y, inHung.w) : 0.0;
    float foot = swellAt(inPosition.xz, pc.body.w, riverSwell(inPosition.y), pc.body.z, inWater.x).x;
    float fallen = clamp(inSheet.x / max(inSheet.y, 1.0e-3), 0.0, 1.0);
    position.y += mix(top, foot, fallen);
    gl_Position = pc.proj * pc.view * vec4(position, 1.0);
    fragNormal = inNormal;
    fragWorldPos = position;
    fragLip = inLip;
    fragWater = inWater;
    fragSheet = inSheet;
    fragFace = inFace;
    fragLife = vec2(pc.body.w) - inLife;
}
