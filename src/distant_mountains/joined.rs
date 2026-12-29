//! A mountain's body and spires as one solid, with no seam where they meet.
//!
//! ```text
//!    spire │                    spire │
//!          │        settled           │      both surfaces moved on to one
//!   ───────┼──      ───────▶    ───__╱       that rounds the corner, and lit
//!   body   │                    body         and coloured as it is there
//! ```
//!
//! Each surface keeps its own mesh, whose triangles lie along its own outline,
//! and only its vertices near a corner move. Farther inside the others than a
//! corner reaches they stay where they are, out of sight.

use nalgebra::Vector3;
use rand::rngs::StdRng;

use super::body::{Body, Footing};
use super::brink::Brink;
use super::character::Character;
use super::config::DistantMountain;
use super::spire::{Nearness, Spire};
use crate::utils::sdf::smooth_min;

/// How far from a corner between the body and a spire the stone rounds it, of
/// the mountain's radius, and from one between two spires.
const BODY_BLEND: f32 = 0.36;
const SPIRE_BLEND: f32 = 0.1;
/// How deep inside the joined surface a point of one of the others still moves
/// on to it, of the body's blend, and how deep it stays where it is. At a
/// corner with the body it is a quarter of the blend inside: each surface goes
/// on along the joined one a little past there, then dives under.
const ALONG: f32 = 0.45;
const UNDER: f32 = 0.9;
/// Steps a vertex takes to the joined surface.
const STEPS: usize = 6;
/// Near enough to it, of the mountain's radius.
const SETTLED: f32 = 0.0006;
/// Step the way out is read over, of the mountain's radius.
const SLOPE_STEP: f32 = 0.03;
/// The least steep the distance is taken to be, squared, so that no step
/// shoots off from where it hardly changes.
const LEAST_SLOPE_SQUARED: f32 = 0.25;
/// How deep inside the joined surface, of the body's blend, a point is lit as
/// that is: before it comes to a corner, where the other one meets it.
const LIT: f32 = 0.125;

/// How light a mountain's stone is on the body, and at a spire's foot and tip.
/// The haze leaves little else to tell what stands before what: a pale tip
/// shows against the dark foot behind it.
const BODY_TONE: f32 = 0.8;
const FOOT_TONE: f32 = 0.45;
pub const TIP_TONE: f32 = 1.9;

/// A body and its spires, bent with its brink.
pub struct Joined {
    pub body: Body,
    pub spires: Vec<Spire>,
    pub brink: Brink,
    /// Radius of the mountain, m.
    pub radius: f32,
}

/// The joined surface at a point.
struct Reading {
    /// How far off it is, m: below zero inside.
    distance: f32,
    tone: f32,
}

/// A vertex of the joined surface.
pub struct Settled {
    pub point: Vector3<f32>,
    pub normal: Vector3<f32>,
    /// How light the stone is there.
    pub tone: f32,
}

impl Joined {
    /// The mountain `asked` for, its character and spires drawn from `rng`.
    pub fn of(asked: &DistantMountain, footing: Footing, rng: &mut StdRng) -> Self {
        let character = Character::drawn(rng);
        let mut spires = character.peaks(asked.peaks, asked.height, asked.radius, rng);
        if footing == Footing::Air {
            spires.extend(Character::roots(asked.radius, rng));
        }
        Self {
            body: Body::of(asked, footing),
            spires,
            brink: Brink::of(asked, footing),
            radius: asked.radius,
        }
    }

    /// A `point` of the body's surface or a spire's, whose way out is
    /// `normal`, moved on to the joined one.
    pub fn settle(&self, point: Vector3<f32>, normal: Vector3<f32>) -> Settled {
        let blend = BODY_BLEND * self.radius;
        let read = self.read(point);
        let depth = -read.distance / blend;
        let moved = ((UNDER - depth) / (UNDER - ALONG)).clamp(0.0, 1.0);
        let settled = SETTLED * self.radius;
        if read.distance.abs() < settled || moved == 0.0 {
            return Settled {
                point,
                normal,
                tone: read.tone,
            };
        }
        let mut on = point;
        let mut here = read;
        let mut slope = self.slope(on, here.distance);
        for _ in 0..STEPS {
            on -= slope * (here.distance / slope.norm_squared().max(LEAST_SLOPE_SQUARED));
            here = self.read(on);
            slope = self.slope(on, here.distance);
            if here.distance.abs() < settled {
                break;
            }
        }
        let rounded = (depth / LIT).clamp(0.0, 1.0);
        let out = slope.try_normalize(1e-6).unwrap_or(normal);
        Settled {
            point: point.lerp(&on, moved),
            normal: normal
                .lerp(&out, rounded)
                .try_normalize(1e-6)
                .unwrap_or(out),
            tone: here.tone,
        }
    }

    /// About how far `point` is from the stone, m: below zero inside it.
    pub fn distance(&self, point: Vector3<f32>) -> f32 {
        self.read(point).distance
    }

    /// How light the stone is about `point`.
    pub fn tone(&self, point: Vector3<f32>) -> f32 {
        self.read(point).tone
    }

    /// How fast the distance, which is `here` at `point`, grows each way.
    fn slope(&self, point: Vector3<f32>, here: f32) -> Vector3<f32> {
        let step = SLOPE_STEP * self.radius;
        let along = |way: Vector3<f32>| self.read(point + way * step).distance - here;
        Vector3::new(
            along(Vector3::x()),
            along(Vector3::y()),
            along(Vector3::z()),
        ) / step
    }

    fn read(&self, point: Vector3<f32>) -> Reading {
        let point = self.brink.unbent(point);
        let blend = BODY_BLEND * self.radius;
        let body = self.body.distance(point);
        let (mut spires, mut nearest, mut along) = (f32::MAX, f32::MAX, 0.0);
        for spire in &self.spires {
            let Nearness {
                distance,
                along: there,
            } = spire.distance(point, blend);
            if distance < nearest {
                (nearest, along) = (distance, there);
            }
            spires = smooth_min(spires, distance, SPIRE_BLEND * self.radius);
        }
        let on_spire = (0.5 + 0.5 * (body - spires) / blend).clamp(0.0, 1.0);
        let spire_tone = FOOT_TONE + (TIP_TONE - FOOT_TONE) * along;
        Reading {
            distance: smooth_min(body, spires, blend),
            tone: BODY_TONE + (spire_tone - BODY_TONE) * on_spire,
        }
    }
}

#[cfg(test)]
mod tests {
    use rand::SeedableRng;

    use super::*;

    /// Whichever surface it was on, a point near a corner ends up on the one
    /// they share.
    #[test]
    fn points_near_a_corner_settle_on_one_surface() {
        let asked = DistantMountain {
            at: (0.0, 0.0, 0.0),
            radius: 30.0,
            height: 80.0,
            peaks: 5,
            seed: 2,
        };
        let joined = Joined::of(&asked, Footing::Air, &mut StdRng::seed_from_u64(2));
        let on_body = |turn, up| joined.body.point(turn, up);
        let on_spire = |turn, up| joined.spires[0].point(turn, up);
        let surfaces: [&dyn Fn(f32, f32) -> Vector3<f32>; 2] = [&on_body, &on_spire];
        for surface in surfaces {
            let mut moved = 0;
            for nth in 0..2000 {
                let nth = nth as f32;
                let point = joined.brink.bend(surface(nth * 0.37, nth / 2000.0));
                let depth = -joined.distance(point) / (BODY_BLEND * joined.radius);
                if !(0.1..ALONG).contains(&depth) {
                    continue;
                }
                let settled = joined.settle(point, Vector3::y()).point;
                let off = joined.distance(settled);
                assert!(off.abs() < 0.5, "{point} settled {off} m off");
                moved += 1;
            }
            assert!(moved > 50, "only {moved} points were near a corner");
        }
    }
}
