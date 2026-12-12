//! `MassProfile`: a body of ground with a level top, a soft shoulder, a
//! swelling side and a belly underneath.

use std::f32::consts::FRAC_PI_2;

use crate::utils::sdf::round_intersection;

use super::profile::Profile;

/// Rounding of the rim, where the side turns under into the belly, m.
const RIM_ROUNDING: f32 = 1.0;

/// The cross-section of a mass of ground.
///
/// ```text
///   top ─────────────╮           ← level inland, exactly at `top`
///                     ╰╮         ← shoulder: a quarter round of `shoulder`
///                        ╲       ← side, leaning out as it falls
///   rim ─────────────────╯       ← widest, `swell` past the outline
///                     _╱         ← belly: steepest under the rim,
///   bottom ──────────╱              level `taper` inland of it
///          inland ◂── 0 (outline)
/// ```
///
/// The top is level wherever it is farther than `shoulder` inland, so an
/// authored height holds wherever a player stands. Below the rim the land
/// hangs on its belly; a mass meant to stand on other ground sets its rim and
/// bottom below that ground's surface.
pub struct MassProfile {
    /// Height of the level top, m.
    top: f32,
    /// Radius of the rounded edge between the top and the side, m. Zero is a
    /// crisp lip, which a player can catch.
    shoulder: f32,
    /// How far the side leans out past the outline by the rim, where it is
    /// widest, m.
    swell: f32,
    /// Height at which the side meets the belly, m.
    rim: f32,
    /// Height of the belly at its lowest, m.
    bottom: f32,
    /// Distance inland over which the belly falls from `rim` to `bottom`, m.
    taper: f32,
}

impl MassProfile {
    /// A mass, its heights put in order: the rim no higher than the top and
    /// the bottom no higher than the rim.
    pub fn new(top: f32, shoulder: f32, swell: f32, rim: f32, bottom: f32, taper: f32) -> Self {
        let rim = rim.min(top);
        Self {
            top,
            shoulder: shoulder.clamp(0.0, (top - rim).max(0.0)),
            swell: swell.max(0.0),
            rim,
            bottom: bottom.min(rim),
            taper: taper.max(0.0),
        }
    }

    /// Distance to the side, negative inland: the outline pushed out by the
    /// swell along a quarter sine, leaning out fastest under the shoulder and
    /// plumb by the rim, so the belly turns under it without a crease.
    fn side(&self, out: f32, y: f32) -> f32 {
        let span = self.top - self.rim;
        if self.swell <= 0.0 || span <= 0.0 {
            return out;
        }
        let depth = (self.top - y) / span;
        let t = depth.clamp(0.0, 1.0);
        let bulge = self.swell * (FRAC_PI_2 * t).sin();
        let lean = if depth == t {
            self.swell * FRAC_PI_2 * (FRAC_PI_2 * t).cos() / span
        } else {
            0.0
        };
        (out - bulge) / lean.hypot(1.0)
    }

    /// Distance to the belly, negative above it: the underside falls along
    /// a parabola of the distance inland from the rim's edge, steepest under
    /// it.
    fn belly(&self, out: f32, y: f32) -> f32 {
        let out = out - self.swell;
        if self.taper <= 0.0 {
            return if out < 0.0 {
                self.bottom - y
            } else {
                self.rim - y
            };
        }
        let along = (-out / self.taper).clamp(0.0, 1.0);
        let fall = self.rim - self.bottom;
        let underside = self.rim - fall * (1.0 - (1.0 - along) * (1.0 - along));
        let slope = if (0.0..1.0).contains(&along) {
            2.0 * fall * (1.0 - along) / self.taper
        } else {
            0.0
        };
        (underside - y) / slope.hypot(1.0)
    }
}

impl Profile for MassProfile {
    fn distance(&self, out: f32, y: f32) -> f32 {
        let upper = round_intersection(y - self.top, self.side(out, y), self.shoulder);
        round_intersection(upper, self.belly(out, y), RIM_ROUNDING)
    }

    fn heights(&self) -> (f32, f32) {
        (self.bottom, self.top)
    }

    fn reach(&self) -> f32 {
        self.swell
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mass() -> MassProfile {
        MassProfile::new(10.0, 1.0, 0.8, 6.0, 2.0, 4.0)
    }

    #[test]
    fn the_top_is_level_at_its_height_inland_of_the_shoulder() {
        let m = mass();
        for out in [-1.5, -3.0, -10.0] {
            assert!(m.distance(out, 10.0).abs() < 1e-4, "at {out}");
        }
    }

    #[test]
    fn the_side_leans_out_to_its_widest_at_the_rim() {
        let m = mass();
        assert!(m.distance(0.4, 8.0) < 0.0, "inside the swell half way down");
        assert!(m.distance(0.7, 8.0) > 0.0, "past it");
        assert!(m.distance(0.5, 7.0) < 0.0, "inside it nearer the rim");
    }

    #[test]
    fn the_belly_hangs_to_its_bottom_inland_of_the_taper() {
        let m = mass();
        assert!(m.distance(-10.0, 2.0).abs() < 1e-4);
        assert!(m.distance(-10.0, 1.5) > 0.0);
        // Under the rim the belly is still high.
        assert!(m.distance(0.0, 4.0) > 0.0);
    }
}
