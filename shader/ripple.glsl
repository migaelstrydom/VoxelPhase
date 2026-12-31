// Ripple tiles on the GPU: one block per awake tile in a storage buffer,
// written by the CPU each frame. Mirrors src/water/surface/ripple_tiles.rs:
// 32 x 32 cells of 0.25 m per 8 m tile, heights at cell centres with a
// two-cell apron (36 x 36), as far as rippleGradientAt reaches past an edge.

const int RIPPLE_CELLS = 32;
const int RIPPLE_APRON = 2;
const int RIPPLE_PADDED = RIPPLE_CELLS + 2 * RIPPLE_APRON;
const float RIPPLE_CELL = 0.25;
const int RIPPLE_COLUMNS = 16;
const float RIPPLE_COLUMN = 0.5;
const int RIPPLE_TILE_STRIDE = RIPPLE_PADDED * RIPPLE_PADDED;

layout(std430, set = 1, binding = 0) readonly buffer RippleTiles {
    float rippleData[];
};

// A cell's height; below 0 and from RIPPLE_CELLS reach into the apron.
float rippleCell(int layer, int i, int k) {
    i = clamp(i, -RIPPLE_APRON, RIPPLE_CELLS + RIPPLE_APRON - 1);
    k = clamp(k, -RIPPLE_APRON, RIPPLE_CELLS + RIPPLE_APRON - 1);
    return rippleData[layer * RIPPLE_TILE_STRIDE + (k + RIPPLE_APRON) * RIPPLE_PADDED
        + i + RIPPLE_APRON];
}

// Displacement at a tile-local position, bilinear between cell centres.
float rippleHeightAt(int layer, vec2 local) {
    vec2 f = local / RIPPLE_CELL - 0.5;
    ivec2 c = ivec2(floor(f));
    vec2 t = f - vec2(c);
    float a = mix(rippleCell(layer, c.x, c.y), rippleCell(layer, c.x + 1, c.y), t.x);
    float b = mix(rippleCell(layer, c.x, c.y + 1), rippleCell(layer, c.x + 1, c.y + 1), t.x);
    return mix(a, b, t.y);
}

vec2 rippleGradientAt(int layer, vec2 local) {
    float e = RIPPLE_CELL;
    return vec2(
        rippleHeightAt(layer, local + vec2(e, 0.0)) - rippleHeightAt(layer, local - vec2(e, 0.0)),
        rippleHeightAt(layer, local + vec2(0.0, e)) - rippleHeightAt(layer, local - vec2(0.0, e))
    ) / (2.0 * e);
}
