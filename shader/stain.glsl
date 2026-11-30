// Stains on the terrain: strokes of juice and pulp laid over its albedo
// and finish (src/stains/, src/rendering/stain_buffer.rs).
//
// A fragment finds the strokes near it through a hashed grid of cells the
// CPU sorted them into (`stains::bins`), and tests only those. Each stroke
// is a tapered capsule lying in a plane; around it the edge is ragged,
// droplets lie past it, pulp sits at its head with specks in it, and its
// rim is darker where the pigment collected as it dried.

#ifndef STAIN_GLSL
#define STAIN_GLSL

#include "turf.glsl"

// Mirrors of src/stains/bins.rs and src/rendering/stain_buffer.rs.
const uint STAIN_BUCKETS = 4096u;
const float STAIN_CELL = 2.0;
const uint STAIN_KIND_ROWS = 8u;
const uint STAIN_CAPACITY = 2048u;
const uint STAIN_BUCKET_CAPACITY = 32u;

struct StainKindGpu {
    vec4 film_wet;   // rgb wet film, a its opacity
    vec4 film_dry;   // rgb dry film, a its opacity
    vec4 dye;        // rgb dye, a rim width (of the radius)
    vec4 rim;        // rgb rim, a pulp extent (of the head radius)
    vec4 pulp;       // rgb pulp, a pulp roughness
    vec4 shape;      // edge amplitude, edge frequency, droplet density, droplet reach
    vec4 speck;      // rgb speck, a speck radius (m)
    vec4 finish;     // speck density, wet roughness, soak, unused
    vec4 spikes;     // spike amplitude, spike frequency, unused, unused
};

struct StainStrokeGpu {
    vec4 start;      // xyz head, w radius
    vec4 end;        // xyz tail, w radius
    vec4 normal;     // xyz ground normal, w kind row
    vec4 state;      // seed, strength, wetness, pulp
    vec4 extra;      // violence, age (s), pressed (1) or thrown (0), unused
};

layout(std430, set = 0, binding = 6) readonly buffer StainBlock {
    uvec4 header;    // x stroke count
    uvec2 buckets[STAIN_BUCKETS];
    StainKindGpu kinds[STAIN_KIND_ROWS];
    StainStrokeGpu strokes[STAIN_CAPACITY];
    uint indices[];
} stain_table;

/// What the stains make of a piece of ground: its colour, the finish they
/// pull its roughness towards by `roughness_weight`, and how far a pool of
/// juice lying on it flattens its bumps (`flatten`, towards the ground's
/// own shape), so a wet film shows one sheen rather than the grain's.
struct StainedGround {
    vec3 albedo;
    float roughness;
    float roughness_weight;
    float flatten;
    /// What the pulp's lumps add to the shading normal.
    vec3 bump;
};

/// Seconds a splat takes to spread most of the way to its edge.
const float STAIN_SPREAD_TIME = 0.07;

/// Sectors round a stroke that droplets are thrown along.
const float STAIN_DROPLET_SECTORS = 24.0;

uint stainBucket(vec3 pos) {
    ivec2 cell = ivec2(floor(pos.xz / STAIN_CELL));
    uint h = (uint(cell.x) * 73856093u) ^ (uint(cell.y) * 19349663u);
    return h & (STAIN_BUCKETS - 1u);
}

/// A point in the stroke's plane against the stroke's outline, a round
/// cone (two circles joined by their common tangents): x is the signed
/// distance to the outline plus the radius at that point of the axis, so
/// `x - y` is the signed distance and `x < y` is inside; y is that radius.
/// `along` is the head-to-tail length.
vec2 stainCapsule(vec2 local, float along, float head_radius, float tail_radius) {
    float t = along > 1e-4 ? clamp(local.x / along, 0.0, 1.0) : 0.0;
    float radius = mix(head_radius, tail_radius, t);
    float taper = head_radius - tail_radius;
    if (along <= abs(taper) + 1e-4) {
        return vec2(length(local) - max(head_radius, tail_radius) + radius, radius);
    }
    vec2 p = vec2(abs(local.y), local.x);
    float b = taper / along;
    float a = sqrt(1.0 - b * b);
    float k = dot(p, vec2(-b, a));
    float sd;
    if (k < 0.0) {
        sd = length(p) - head_radius;
    } else if (k > a * along) {
        sd = length(p - vec2(0.0, along)) - tail_radius;
    } else {
        sd = dot(p, vec2(a, b)) - head_radius;
    }
    return vec2(sd + radius, radius);
}

/// A direction in the plane of `n`, turned by `turn` of a revolution: how
/// a round stroke orients its edge and droplets.
vec3 stainTangent(vec3 n, float turn) {
    vec3 t0 = normalize(cross(n, abs(n.y) < 0.9 ? vec3(0.0, 1.0, 0.0) : vec3(1.0, 0.0, 0.0)));
    float a = turn * 6.2831853;
    return t0 * cos(a) + cross(n, t0) * sin(a);
}

/// Lay every stroke near `pos` over the ground. `hardness` is the
/// ground's (surface_character.glsl): soft ground drinks a film's gloss.
StainedGround applyStains(vec3 pos, vec3 geometric_normal, float hardness, vec3 albedo) {
    StainedGround ground;
    ground.albedo = albedo;
    ground.roughness = 1.0;
    ground.roughness_weight = 0.0;
    ground.flatten = 0.0;
    ground.bump = vec3(0.0);
    // How much of this ground each kind already covers: juice on juice of
    // the same kind merges into one pool, and only what a stroke adds past
    // it is laid.
    float covered[STAIN_KIND_ROWS];
    for (uint row = 0u; row < STAIN_KIND_ROWS; ++row) {
        covered[row] = 0.0;
    }

    // A pixel's width on the ground, m: what edges are softened over, so
    // a droplet far off fades rather than sparkles. Taken here, outside
    // the loop, where control flow is still uniform.
    float pixel = length(fwidth(pos));

    if (stain_table.header.x == 0u) {
        return ground;
    }

    uvec2 bucket = stain_table.buckets[stainBucket(pos)];
    uint count = min(bucket.y, STAIN_BUCKET_CAPACITY);
    for (uint i = 0u; i < count; ++i) {
        uint index = stain_table.indices[bucket.x + i];
        if (index >= min(stain_table.header.x, STAIN_CAPACITY)) {
            continue;
        }
        StainStrokeGpu s = stain_table.strokes[index];
        vec3 n = s.normal.xyz;

        // Only ground facing the way the stroke was laid takes it: a splat
        // on a floor does not climb the wall beside it.
        float facing = smoothstep(0.15, 0.55, dot(geometric_normal, n));
        if (facing <= 0.0) {
            continue;
        }

        vec3 q = pos - s.start.xyz;
        float head = s.start.w;
        float widest = max(head, s.end.w);
        // How far off its plane the ground may lie and still take it: rough
        // ground rises and falls under a splat that wets it all.
        float lift = abs(dot(q, n));
        float plane = 1.0 - smoothstep(0.6 * widest + 0.2, widest + 0.4, lift);
        if (plane <= 0.0) {
            continue;
        }

        uint row = min(uint(s.normal.w + 0.5), STAIN_KIND_ROWS - 1u);
        StainKindGpu k = stain_table.kinds[row];
        float seed = s.state.x;
        float strength = s.state.y;
        float wet = s.state.z;
        float violence = s.extra.x;
        // A splat spreads from where it struck over its first moments.
        float spread = mix(0.35, 1.0, 1.0 - exp(-s.extra.y / STAIN_SPREAD_TIME));
        vec3 axis = s.end.xyz - s.start.xyz;
        float along = length(axis);
        vec3 u = along > 1e-4 ? axis / along : stainTangent(n, seed);
        vec3 v = cross(n, u);
        vec2 local = vec2(dot(q, u), dot(q, v));

        vec2 capsule = stainCapsule(local, along, head, s.end.w);
        float reach = k.shape.w * widest * mix(0.6, 1.6, violence);
        // Past the furthest its edge, spines and droplets can reach (the
        // bound `Stroke::reach` bins it by).
        float furthest = capsule.y * (1.0 + k.shape.x) * (1.0 + 3.0 * k.spikes.x);
        if (capsule.x > furthest + reach + pixel) {
            continue;
        }

        vec2 seed_shift = seed * vec2(37.1, 17.3);
        // From the nearest point of the axis: which way out, and how far
        // along the axis that point lies.
        float on_axis = clamp(local.x, 0.0, along);
        vec2 off = local - vec2(on_axis, 0.0);
        vec2 out_dir = off / max(capsule.x, 1e-5);
        // A drawn-out splat was going somewhere: its leading edge is
        // spiky and throws droplets, its trailing edge stays clean.
        float elongation = along / (along + head);
        float ahead = mix(1.0, smoothstep(-0.3, 1.0, out_dir.x) * 2.0, elongation);

        // Pressed or wiped on, it has no spines or droplets, and its edge
        // is streaked the way it was drawn.
        float pressed = s.extra.z;
        // The edge: a slow wobble, and spines thrown out round it.
        vec2 streak = mix(vec2(1.0), vec2(0.25, 3.0), pressed);
        vec2 edge_at = local * streak / widest * k.shape.y + seed_shift;
        float edge = (turfNoise(edge_at) + 0.5 * turfNoise(edge_at * 2.3 + 11.0)) / 1.5 - 0.5;
        vec2 spine_at = out_dir * k.spikes.y + vec2(on_axis / head * k.spikes.y * 0.5, 0.0) + seed_shift;
        float spine = pow(turfNoise(spine_at), 4.0);
        float spikes = k.spikes.x * mix(0.5, 1.5, violence) * ahead * (1.0 - pressed);
        float radius = capsule.y * spread * (1.0 + 2.0 * k.shape.x * edge) * (1.0 + spikes * spine);
        float soft = max(0.03 * capsule.y, pixel);
        float body = 1.0 - smoothstep(radius - soft, radius, capsule.x);

        // How thick the juice lies: pooled in the middle, thin at the edge,
        // and thinner for a violent splat, which spread it further.
        float inner = clamp((radius - capsule.x) / max(radius, 1e-4), 0.0, 1.0);
        float thick = smoothstep(0.0, 0.5, inner) * mix(1.0, 0.6, violence);

        // The rim forms only as the edge dries.
        float rim_width = k.dye.a * capsule.y;
        float rim = body * (1.0 - wet)
            * smoothstep(radius - rim_width - soft, radius - 0.5 * soft, capsule.x);

        // Droplets: thrown out along sectors round the stroke, fewer and
        // smaller the further out, likelier ahead of a drawn-out splat,
        // and stretched along the way they flew.
        float drop = 0.0;
        if (reach > 0.0 && spread > 0.8 && pressed < 0.5) {
            float cell = widest * 0.3;
            float turn = atan(off.y, off.x) / 6.2831853;
            vec2 grid = vec2(turn * STAIN_DROPLET_SECTORS + on_axis / cell,
                             (capsule.x - capsule.y) / cell);
            vec2 id = floor(grid);
            id.x = mod(id.x, STAIN_DROPLET_SECTORS);
            vec2 within = fract(grid);
            vec2 salt = id + seed_shift;
            vec2 centre = 0.3 + 0.4 * vec2(turfHash(salt), turfHash(salt + 19.19));
            float out_by = (id.y + centre.y) * cell / reach;
            float chance = k.shape.z * mix(0.6, 1.6, violence)
                * (1.0 - out_by) * (1.0 - out_by) * ahead;
            if (out_by > 0.05 && out_by < 1.0 && turfHash(salt + 77.3) < chance) {
                // The sector's width here, in cells, so a droplet is round
                // before it is stretched.
                float sector = 6.2831853 * max(capsule.x, 1e-3) / STAIN_DROPLET_SECTORS / cell;
                // Mostly small, a few two or three times the rest.
                float size = mix(0.1, 0.8, pow(turfHash(salt + 41.7), 4.0))
                    * (1.0 - 0.5 * out_by) * min(1.0, sector);
                vec2 apart = (within - centre) * vec2(sector, 1.0);
                apart.y /= 1.0 + 2.0 * out_by;
                float blur = pixel / cell;
                drop = 1.0 - smoothstep(size - blur, size + blur, length(apart));
                drop *= min(1.0, size * cell / max(pixel, 1e-5));
            }
        }

        // Pulp lies in lumps about the head.
        float pulp = 0.0;
        vec2 lumps_at = local / head * 3.0 + seed_shift * 1.7;
        float lumps = turfNoise(lumps_at);
        if (s.state.w > 0.0) {
            float from_head = length(local) / max(k.rim.a * head, 1e-4);
            float mass = clamp(1.15 - from_head + (lumps - 0.5) * 0.9, 0.0, 1.0);
            pulp = smoothstep(0.2, 0.5, mass) * s.state.w * body;
        }
        // The pulp is heaped: its lumps tilt the normal so it catches the
        // light, more while it is wet.
        if (pulp > 0.0) {
            float nudge = 0.05;
            vec2 slope = vec2(turfNoise(lumps_at + vec2(nudge, 0.0)) - lumps,
                              turfNoise(lumps_at + vec2(0.0, nudge)) - lumps) / nudge;
            ground.bump -= (u * slope.x + v * slope.y) * 0.4 * pulp * mix(0.4, 1.0, wet);
        }

        // Seeds stay in the flesh.
        float speck = 0.0;
        if (pulp > 0.0 && k.finish.x > 0.0 && k.speck.a > 0.0) {
            float speck_cell = k.speck.a * 5.0;
            vec2 grid = local / speck_cell + seed_shift * 3.0;
            vec2 id = floor(grid);
            vec2 centre = 0.1 + 0.8 * vec2(turfHash(id + 3.3), turfHash(id + 8.8));
            // Seeds clump where the flesh is heaped.
            if (turfHash(id + 5.5) < k.finish.x * 2.0 * lumps) {
                float size = k.speck.a * mix(0.5, 1.2, turfHash(id + 6.6));
                float d = length(grid - id - centre) * speck_cell;
                speck = (1.0 - smoothstep(0.6 * size, size, d)) * pulp;
            }
        }

        // Water fades a stain's dye over its whole footprint, and takes its
        // film and pulp from the thin edges inwards, in patches, a few of
        // which hold on until it is nearly gone.
        float washed = (1.0 - strength) * 0.85;
        float holding = 0.55 * turfNoise(local / widest * 3.0 + seed_shift) + 0.45 * thick;
        float erosion = smoothstep(washed * 1.2 - 0.12, washed * 1.2, holding);
        float laid = facing * plane;
        float whole = max(body, drop) * laid;
        float cover = max(whole - covered[row], 0.0);
        covered[row] = max(covered[row], whole);
        float dye_left = strength * strength;
        float film_left = dye_left * erosion;

        vec3 film = mix(k.film_dry.rgb, k.film_wet.rgb, wet) * mix(1.3, 0.75, thick);
        float film_opacity = mix(k.film_dry.a, k.film_wet.a, wet) * mix(0.4, 1.0, thick) * film_left;
        vec3 dyed = mix(ground.albedo, ground.albedo * k.dye.rgb, dye_left);
        vec3 stained = mix(dyed, film, film_opacity);
        stained *= mix(vec3(1.0), k.rim.rgb, rim * dye_left);
        ground.albedo = mix(ground.albedo, stained, cover);

        float flesh = pulp * film_left * laid;
        vec3 pulp_colour = k.pulp.rgb * mix(0.5, 1.4, lumps) * mix(0.45, 1.0, wet);
        ground.albedo = mix(ground.albedo, pulp_colour, flesh);
        ground.albedo = mix(ground.albedo, k.speck.rgb, speck * film_left * laid);

        // Gloss: a wet film shines, less where soft ground drinks it; pulp
        // keeps its own until it dries.
        float gloss = cover * wet * film_left * mix(1.0 - k.finish.z, 1.0, clamp(hardness, 0.0, 1.0));
        float weight = max(gloss, flesh);
        if (weight > ground.roughness_weight) {
            float pulp_roughness = mix(0.75, k.pulp.a, wet);
            ground.roughness = mix(k.finish.y, pulp_roughness, flesh / max(weight, 1e-4));
            ground.roughness_weight = weight;
        }
        ground.flatten = max(ground.flatten, thick * wet * cover * film_left);
    }
    return ground;
}

#endif // STAIN_GLSL
