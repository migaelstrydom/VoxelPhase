#version 450
#extension GL_ARB_separate_shader_objects : enable
#extension GL_ARB_shading_language_420pack : enable
#extension GL_GOOGLE_include_directive : require

#include "river_lift.glsl"
#include "wind.glsl"

// A river surface: each vertex at the water's own height, carrying its depth
// and its flow, and lifted by the waves where it stands. `water.frag` cuts the
// surface where the depth falls below the shore depth, so a shoreline is a
// contour, and takes the ripples' normal per pixel.
layout(location = 0) in vec2 inXz;
layout(location = 1) in vec2 inWater;  // (surface, depth)
layout(location = 2) in vec2 inFlow;   // depth-averaged velocity, m/s
layout(location = 3) in float inFoam;  // the foam riding it

layout(location = 1) out vec3 fragWorldPos;
layout(location = 2) flat out int fragLayer;
layout(location = 3) flat out vec2 fragTileOrigin;
layout(location = 4) out vec2 fragFlow;
layout(location = 5) out float fragWetDepth;
layout(location = 6) flat out vec2 fragWetRange;
layout(location = 7) out vec4 fragSwell;
layout(location = 8) flat out int fragMasked;
layout(location = 12) out float fragAir;

// Depth at which the surface is cut, m: the shoreline's contour. Thinner
// water would lie on its floor and fight it for depth.
const float SHORE_DEPTH = 0.005;

void main() {
    float surface = inWater.x;
    float depth = inWater.y;
    vec3 position = vec3(inXz.x, surface + riverLift(inXz, surface, depth), inXz.y);
    gl_Position = pc.proj * pc.view * vec4(position, 1.0);
    fragSwell = vec4(riverSwell(surface) * swellShoreFade(depth), pc.body.z, pc.body.w,
                     windPeakAt(inXz));
    fragWorldPos = position;
    fragLayer = int(pc.body.x);
    fragTileOrigin = pc.tile.zw;
    fragMasked = 0;
    fragAir = inFoam;
    fragFlow = inFlow;
    fragWetDepth = depth;
    fragWetRange = vec2(SHORE_DEPTH, 1.0e9);
}
