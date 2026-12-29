//! The body of a mountain, which its spires rise out of and hang from.

use std::f32::consts::FRAC_PI_2;

use nalgebra::Vector3;

use super::config::DistantMountain;
use super::round::{gullied, heading};

/// How high the body's crown rises over its widest part, of the mountain's
/// height.
const CROWN: f32 = 0.25;
/// How far down a floating mountain's body goes, of its radius.
const KEEL: f32 = 0.6;
/// How the body rises and falls inland of its widest part: 0.5 is a dome's
/// round, 1 a cone's straight slope.
const SLOPE: f32 = 0.52;
/// How far under the sea a standing one's foot goes, m, and how much wider it
/// is there.
pub const FOOT: f32 = 12.0;
const FOOT_SPREAD: f32 = 0.2;

/// How deep gullies cut into the body, of its radius.
const BODY_GULLIES: f32 = 0.26;

/// What a mountain stands on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Footing {
    /// Nothing: it floats, roots hanging from it.
    Air,
    /// The bed of a sea, out of sight.
    Sea,
}

/// How wide the body is at some height.
struct Width {
    /// Out from its middle, m.
    out: f32,
    /// How fast that grows with height.
    widening: f32,
}

/// The body the spires stand on.
#[derive(Clone, Copy, Debug)]
pub struct Body {
    radius: f32,
    /// Height of its crown over its widest part, m.
    crown: f32,
    footing: Footing,
    seed: u32,
}

impl Body {
    pub fn of(asked: &DistantMountain, footing: Footing) -> Self {
        Self {
            radius: asked.radius,
            crown: asked.height * CROWN,
            footing,
            seed: asked.seed,
        }
    }

    /// Where its surface is, `turn` of the way round and `up` of the way from
    /// its foot to the middle of its crown.
    pub fn point(&self, turn: f32, up: f32) -> Vector3<f32> {
        let below = 1.0 - 2.0 * up;
        let height = match self.footing {
            Footing::Sea if below > 0.0 => -FOOT * below,
            _ => {
                let drawn_in = 1.0 - (below * FRAC_PI_2).cos();
                -below.signum() * self.reach(below > 0.0) * drawn_in.powf(SLOPE)
            }
        };
        let around = heading(turn);
        around * self.width(height).out * self.gullied(around, height) + Vector3::y() * height
    }

    /// About how far `point` is from its surface, m: below zero inside it.
    pub fn distance(&self, point: Vector3<f32>) -> f32 {
        let level = Vector3::new(point.x, 0.0, point.z);
        let out = level.norm();
        let around = level.try_normalize(1e-6).unwrap_or_else(Vector3::x);
        let gullied = self.gullied(around, point.y);
        let Width {
            out: width,
            widening,
        } = self.width(point.y);
        // The gullies are taken off how far out it is: across the axis, where
        // they change at once from one side's to the other's, that is nothing.
        (out / gullied - width) / widening.hypot(1.0)
    }

    /// How wide it is `height` over its widest part, gullies aside: below zero
    /// beyond its ends.
    fn width(&self, height: f32) -> Width {
        let (share, slope) = match self.footing {
            Footing::Sea if height < 0.0 => {
                (1.0 - FOOT_SPREAD * height / FOOT, -FOOT_SPREAD / FOOT)
            }
            _ => {
                let reach = self.reach(height < 0.0);
                let along = height.abs() / reach;
                let power = 1.0 / SLOPE;
                (
                    1.0 - along.powf(power),
                    -height.signum() * power * along.powf(power - 1.0) / reach,
                )
            }
        };
        Width {
            out: self.radius * share,
            widening: self.radius * slope,
        }
    }

    /// How far it goes up from its widest part, or down from it, m.
    fn reach(&self, down: bool) -> f32 {
        if down {
            self.radius * KEEL
        } else {
            self.crown
        }
    }

    /// What gullies leave of its width towards `around`.
    fn gullied(&self, around: Vector3<f32>, height: f32) -> f32 {
        gullied(around, height / self.radius, BODY_GULLIES, self.seed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn its_distance_is_none_on_its_surface_and_grows_outwards() {
        for footing in [Footing::Air, Footing::Sea] {
            let body = Body {
                radius: 30.0,
                crown: 20.0,
                footing,
                seed: 3,
            };
            for nth in 0..200 {
                let nth = nth as f32;
                let on = body.point(nth * 0.37, 0.05 + 0.9 * nth / 200.0);
                let distance = body.distance(on);
                assert!(distance.abs() < 0.01, "{footing:?} {on}: {distance}");
                let out = Vector3::new(on.x, 0.0, on.z).normalize();
                assert!(body.distance(on + out) > 0.0, "{footing:?} {on}");
                assert!(body.distance(on - out) < 0.0, "{footing:?} {on}");
            }
        }
    }
}
