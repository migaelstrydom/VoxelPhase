//! Combining signed distances: the operations solids are modelled with.
//!
//! Every function takes and returns signed distances, negative inside. The
//! smooth ones blend over `blend` metres and leave the surfaces they join
//! untouched farther than that from the seam.

/// Union of two solids, filleted where they meet: the seam is filled over
/// `blend`, so the two read as one mass. Zero is a plain union.
pub fn smooth_min(a: f32, b: f32, blend: f32) -> f32 {
    if blend <= 0.0 {
        return a.min(b);
    }
    let h = (blend - (a - b).abs()).max(0.0) / blend;
    a.min(b) - h * h * blend * 0.25
}

/// Intersection of two solids, the edge where they meet rounded over
/// `blend`. Zero is a plain intersection.
pub fn smooth_max(a: f32, b: f32, blend: f32) -> f32 {
    -smooth_min(-a, -b, blend)
}

/// `solid` with `cut` taken out of it, the cut's rim rounded over `blend`.
pub fn smooth_subtract(solid: f32, cut: f32, blend: f32) -> f32 {
    smooth_max(solid, -cut, blend)
}

/// Intersection of two solids whose surfaces meet square, the edge between
/// them rounded to a quarter circle of `radius`: exact where the two are
/// half-spaces at right angles, as a slab's top and its side are.
pub fn round_intersection(a: f32, b: f32, radius: f32) -> f32 {
    if radius <= 0.0 {
        return a.max(b);
    }
    let (qa, qb) = (a + radius, b + radius);
    qa.max(0.0).hypot(qb.max(0.0)) + qa.max(qb).min(0.0) - radius
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_smooth_union_leaves_surfaces_away_from_the_seam_alone() {
        assert_eq!(smooth_min(-1.0, 2.0, 1.0), -1.0);
        assert!(smooth_min(0.0, 0.0, 1.0) < 0.0, "the seam is filled");
    }

    #[test]
    fn a_rounded_edge_is_a_quarter_circle() {
        // Top face y < 0 and side x < 0, as distances a = y, b = x.
        let r = 0.5;
        assert_eq!(round_intersection(-2.0, -1.0, r), -1.0, "deep inside");
        assert_eq!(
            round_intersection(0.0, -2.0, r),
            0.0,
            "on the top, away from the edge"
        );
        // On the diagonal through the corner the surface is pulled in to the arc.
        let corner = (r - r * std::f32::consts::FRAC_1_SQRT_2) * -1.0;
        assert!(round_intersection(corner, corner, r).abs() < 1e-5);
    }
}
