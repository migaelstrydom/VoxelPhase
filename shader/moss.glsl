// Moss: soft cushions lying on bare ground.
//
// A look only: what the ground *is* stays the voxel material, and no physics
// knows of it. The surface itself is not moved, so a rock keeps its outline;
// the thickness is painted, by the light:
//
//   where it grows ───▶ weight: out of the sun, in crevices and at a rock's
//                       foot, gathered into broad patches
//   world position ───▶ cushions: domes packed in space, so they need no
//                       projection and run round a corner unbroken
//   weight + domes ───▶ thickness: above 0 is moss, so a patch ends round
//                       its outermost cushions
//   thickness ────────▶ a bent normal, dark creases between cushions, and
//                       their shade on the rock beside them
//   pile ─────────────▶ velvet: the sheen of `pile.glsl`
//
// Which places bear it, and how densely, comes with the vertices
// (`src/terrain/moss.rs`).

#ifndef MOSS_GLSL
#define MOSS_GLSL

/// Colour down between the fronds, and at their tips.
const vec3 MOSS_DEEP = vec3(0.17, 0.23, 0.035);
const vec3 MOSS_TIP = vec3(0.50, 0.56, 0.10);

/// Cushions to the metre: the big ones that shape a patch, and the small ones
/// that lump them.
const float MOSS_CUSHIONS = 1.5;
const float MOSS_LUMPS = 5.3;

/// Tufts to the metre: the nap, finest of all.
const float MOSS_NAP = 38.0;

/// Broad patches to the metre.
const float MOSS_PATCHES = 0.3;

/// What the patches' noise must pass for moss to take, at no density and at
/// full.
const vec2 MOSS_LEAST = vec2(0.62, 0.12);

/// How far the packing of the cushions is pushed about, in metres, and how
/// many pushes to the metre: enough that no two are the same shape.
const float MOSS_WARP = 0.35;
const float MOSS_WARPS = 0.9;

/// How sharply cushions meet: higher for a crease, lower for a dip.
const float MOSS_CREASE = 5.0;

/// Turns the world so that no wall or floor lies along the noise's cells,
/// where they would show as rows.
const mat3 MOSS_TURN = mat3(
     0.00,  0.80,  0.60,
    -0.80,  0.36, -0.48,
    -0.60, -0.48,  0.64);

/// How thick it lies: scales the lean of its sides, and the shade in its
/// creases and round its edge.
const float MOSS_THICKNESS = 1.4;

/// How steeply a cushion's painted sides lean, as a share of a dome's.
const float MOSS_RELIEF = 0.45;

/// How far a dome's centre strays from its cell's, and its radius, in cells.
/// Together no more than 1, so that the 8 cells nearest a point hold every
/// dome that reaches it.
const float MOSS_JITTER = 0.28;
const float MOSS_DOME = 0.72;

/// Brightness of the pale glow of a cushion seen edge-on.
const float MOSS_VELVET = 1.6;

vec3 mossHash3(vec3 p) {
    vec3 q = fract(p * vec3(0.1031, 0.1030, 0.0973));
    q += dot(q, q.yxz + 33.33);
    return fract((q.xxy + q.yxx) * q.zyx);
}

/// Value noise in space, 0 to 1.
float mossNoise(vec3 p) {
    vec3 cell = floor(p);
    vec3 f = fract(p);
    vec3 u = f * f * (3.0 - 2.0 * f);
    float value = 0.0;
    for (int i = 0; i < 8; i++) {
        vec3 corner = vec3(i & 1, (i >> 1) & 1, i >> 2);
        vec3 w = mix(1.0 - u, u, corner);
        value += w.x * w.y * w.z * mossHash3(cell + corner).x;
    }
    return value;
}

/// The domes over a point, run together: xyz their slope, w their height.
vec4 mossDomes(vec3 p) {
    vec3 base = floor(p - 0.5);
    vec3 slope = vec3(0.0);
    float total = 1.0;
    for (int i = 0; i < 8; i++) {
        vec3 cell = base + vec3(i & 1, (i >> 1) & 1, i >> 2);
        vec3 centre = cell + 0.5 + (mossHash3(cell) - 0.5) * 2.0 * MOSS_JITTER;
        vec3 away = (p - centre) / MOSS_DOME;
        float inside = max(1.0 - dot(away, away), 0.0);
        // A soft maximum, to which a dome out of reach adds nothing.
        float part = exp(MOSS_CREASE * inside * inside);
        total += part - 1.0;
        slope -= part * 4.0 * inside * away / MOSS_DOME;
    }
    return vec4(slope / total, log(total) / MOSS_CREASE);
}

/// What moss makes of the ground at a point.
struct MossGround {
    /// How much of the pixel is moss.
    float cover;
    vec3 colour;
    /// The cushions' normal.
    vec3 normal;
    /// Share of the sky a crease leaves.
    float occlusion;
    /// What is left of the bare ground's light in the cushions' shade.
    float shade;
};

/// How well moss grows here, 0 to 1, before its cushions break it up.
float mossWeight(vec3 at, vec3 normal, vec3 sun, float ao, float density) {
    if (density <= 0.0) {
        return 0.0;
    }
    float shaded = 1.0 - smoothstep(-0.15, 0.85, dot(normal, sun));
    float crevice = 1.0 - smoothstep(0.45, 0.9, ao);
    vec3 turned = MOSS_TURN * at;
    float patches = mossNoise(turned * MOSS_PATCHES) * 0.5
                  + mossNoise(turned.yzx * MOSS_PATCHES * 2.9 + 5.1) * 0.32
                  + mossNoise(turned.zxy * MOSS_PATCHES * 7.3 + 11.9) * 0.18;
    // The sparser, the higher the noise must stand to bear any.
    float least = mix(MOSS_LEAST.x, MOSS_LEAST.y, density);
    return max(shaded, crevice) * smoothstep(least, least + 0.37, patches)
         * smoothstep(0.0, 0.1, density);
}

/// Moss on ground at `at`, facing `normal`. `density` is how much of the
/// ground that suits it moss covers, `pixel` how many metres of it a pixel covers. Takes no
/// derivatives, so it may leave early.
MossGround mossGround(vec3 at, vec3 normal, vec3 sun, float ao, float density, float pixel) {
    MossGround moss;
    moss.cover = 0.0;
    moss.colour = vec3(0.0);
    moss.normal = normal;
    moss.occlusion = 1.0;
    moss.shade = 1.0;

    float weight = mossWeight(at, normal, sun, ao, density);
    if (weight <= 0.02) {
        return moss;
    }

    vec3 turned = MOSS_TURN * at;
    vec3 warp = vec3(mossNoise(turned * MOSS_WARPS), mossNoise(turned * MOSS_WARPS + 31.7), 0.5) - 0.5;
    vec3 packed_at = turned + warp * 2.0 * MOSS_WARP;
    vec4 cushion = mossDomes(packed_at * MOSS_CUSHIONS);
    vec4 lump = mossDomes(packed_at * MOSS_LUMPS + 7.3);
    float lumps = 1.0 - smoothstep(0.25, 0.8, pixel * MOSS_LUMPS);
    float nap = 1.0 - smoothstep(0.3, 1.0, pixel * MOSS_NAP);
    float tuft = 0.0;
    if (nap > 0.0) {
        tuft = (mossNoise(turned * MOSS_NAP) + mossNoise(turned.zxy * MOSS_NAP * 2.3) - 1.0) * nap;
    }

    // Lumps count for most at the edge, which they fray.
    float height = cushion.w * 0.65 + mix(0.45, lump.w, lumps) * 0.35;
    float thickness = weight * 1.9 - 1.0 + height * 0.6 + tuft * 0.15;
    float soft = max(pixel * 2.0, 0.04);
    moss.cover = smoothstep(-soft, soft, thickness);
    moss.shade = 1.0 - 0.5 * min(MOSS_THICKNESS, 1.4) * smoothstep(-0.18, 0.0, thickness);

    // The domes' slope along the ground bends the normal down their sides;
    // so does the edge, where the whole carpet comes down to the rock.
    vec3 slope = transpose(MOSS_TURN) * (cushion.xyz * 0.65 + lump.xyz * 0.35 * lumps);
    slope -= normal * dot(slope, normal);
    moss.normal = normalize(normal - slope * MOSS_RELIEF * MOSS_THICKNESS * 0.5);

    float raised = smoothstep(0.1, 0.8, height);
    float edge = smoothstep(0.0, 0.25, thickness);
    moss.occlusion = 1.0 - 0.25 * MOSS_THICKNESS * (1.0 - raised * edge);
    moss.colour = mix(MOSS_DEEP, MOSS_TIP, clamp(raised * edge * 0.75 + tuft * 0.45, 0.0, 1.0));
    return moss;
}

#endif // MOSS_GLSL
