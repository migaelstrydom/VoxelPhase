// How far the waves lift the field's surface: the sea's swell near sea level,
// and the ripples of its chunk's tile, where that is awake. `river.vert` lifts
// the surface by it and `fall.vert` the tops of the falls that hang from it, so
// that the two move as one.

#ifndef RIVER_LIFT_GLSL
#define RIVER_LIFT_GLSL

#include "swell.glsl"
#include "ripple.glsl"

layout(push_constant) uniform PushConstants {
    mat4 view;
    mat4 proj;
    vec4 body;   // (ripple layer or -1, sea swell amplitude, swell phase, clock)
    vec4 tile;   // (sea level, band, ripple tile origin x, z)
} pc;

// How much of the sea's swell water standing at `surface` takes up, m: all of
// it at sea level and none `band` above or below it. Mirrors `swell_share` and
// the query's surface (src/water/waves.rs, src/water/query.rs).
float riverSwell(float surface) {
    float band = pc.tile.y;
    float share = band > 0.0 ? clamp(1.0 - abs(surface - pc.tile.x) / band, 0.0, 1.0) : 0.0;
    return pc.body.y * share;
}

// How far waves lift water `depth` deep standing at `surface`, at `xz`, m.
float riverLift(vec2 xz, float surface, float depth) {
    float swell = swellAt(xz, pc.body.w, riverSwell(surface), pc.body.z, depth).x;
    int layer = int(pc.body.x);
    if (layer < 0) {
        return swell;
    }
    // A lip reaches past its chunk's tile: it takes the ripples at the tile's
    // edge, where they come to rest or meet the next tile's.
    float extent = float(RIPPLE_COLUMNS) * RIPPLE_COLUMN;
    return swell + rippleHeightAt(layer, clamp(xz - pc.tile.zw, vec2(0.0), vec2(extent)));
}

#endif
