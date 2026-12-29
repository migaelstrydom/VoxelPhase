//! A spire: one surface round an axis that bends over to one side.
//!
//! ```text
//!   upright      hunched       curled
//!      │            ╭─          ╭─╮
//!      │           ╱           │  ╵     its axis: a straight `stem`, then an
//!      │          │            │        arc that turns over by `bend`
//!
//!   broad the way it bends, and `thin` across it: a blade
//! ```

use std::f32::consts::{FRAC_PI_2, TAU};

use nalgebra::Vector3;

use super::round::gullied;

/// How deep gullies cut into a spire, of its radius there.
const GULLIES: f32 = 0.3;

/// How its rows crowd up to its tip, so that a blunt one is round: 1 spaces
/// them evenly.
const CROWDING: f32 = 1.7;

/// The way a spire is cut.
#[derive(Clone, Copy, Debug)]
pub struct Cut {
    /// How thick it is across the way it bends, of its breadth that way: 1 is
    /// round.
    pub thin: f32,
    /// How much of its axis is straight, from the foot, 0 to 1.
    pub stem: f32,
    /// How far the rest of its axis turns over from upright by the tip, radians.
    pub bend: f32,
    /// How it narrows to its tip: 0.5 is a blunt, round end, 1 a point.
    pub taper: f32,
    /// How much its foot spreads, 0 to 1.
    pub spread: f32,
}

/// How far up its foot is rounded in to its axis, so that no spire is open
/// below, or flat where its foot stands out of the body.
const CLOSED: f32 = 0.21;

/// A peak, or turned down, a root.
#[derive(Clone, Copy, Debug)]
pub struct Spire {
    /// Middle of its foot.
    pub foot: Vector3<f32>,
    /// Half its breadth at the foot, m.
    pub radius: f32,
    /// How high its axis reaches over its foot, m: below zero for a root.
    pub height: f32,
    /// The level direction it bends over to.
    pub toward: Vector3<f32>,
    pub cut: Cut,
    pub seed: u32,
}

impl Spire {
    /// Where its surface is, `turn` of the way round and `up` of the way from
    /// its lower end to its upper.
    pub fn point(&self, turn: f32, up: f32) -> Vector3<f32> {
        let from_foot = if self.height < 0.0 { 1.0 - up } else { up };
        let along = 1.0 - (1.0 - from_foot).powf(CROWDING);
        let Axis { stem, arc, length } = self.axis();
        let (sin, cos) = ((along * length - stem).max(0.0) / arc).sin_cos();
        let rising = self.rising();
        let axis =
            rising * ((along * length).min(stem) + arc * sin) + self.toward * arc * (1.0 - cos);

        // Its section there, square to the axis.
        let broad = self.toward * cos - rising * sin;
        let (round_sin, round_cos) = (turn * TAU).sin_cos();
        let out = self.breadth(along) * self.gullied(along, round_cos, round_sin, length);
        // Handed as `heading` is, whichever way the spire is bent.
        self.foot + axis + (broad * round_cos - self.across() * round_sin * self.cut.thin) * out
    }

    /// About how far `point` is from its surface, m, below zero inside it, and
    /// how far along the spire that is, from 0 at the foot to 1 at the tip. A
    /// point farther off than `within` may be told that it is nearer than it
    /// is, but not nearer than `within`.
    pub fn distance(&self, point: Vector3<f32>, within: f32) -> (f32, f32) {
        let Axis { stem, arc, length } = self.axis();
        let from_foot = point - self.foot;
        let (over, up) = (from_foot.dot(&self.toward), from_foot.dot(&self.rising()));
        let aside = -from_foot.dot(&self.across());

        // The place on the axis it is beside, how far off it is there the way
        // the spire is broad, and how far past the axis's end.
        let turned = (up - stem).atan2(arc - over);
        let (reached, off, past) = if (-FRAC_PI_2..0.0).contains(&turned) {
            (up.max(0.0), over, (-up).max(0.0))
        } else {
            let turned = if turned < 0.0 { turned + TAU } else { turned };
            let bent = turned.min(self.cut.bend);
            let (sin, cos) = bent.sin_cos();
            let (over, up) = (over - arc * (1.0 - cos), up - stem - arc * sin);
            // Beside the arc itself this is nothing but for rounding, which
            // must not count.
            let past = if turned > bent {
                over * sin + up * cos
            } else {
                0.0
            };
            (stem + arc * bent, over * cos - up * sin, past.max(0.0))
        };
        let along = (reached / length).min(1.0);

        let thinned = aside / self.cut.thin;
        let out = off.hypot(thinned).max(1e-4);
        // How fast `out` grows straight away from the axis: at the axis itself,
        // the way it is thin.
        let steepest = 1.0 / self.cut.thin;
        let steepness = (off / out).hypot(thinned / out * steepest).max(1.0);
        let steepness = steepest + (steepness - steepest) * (out / self.radius).min(1.0);
        let clear = (out - self.radius) / steepness;
        if clear > within {
            return (clear, along);
        }
        // Gullies taken off `out`, as the body's are.
        let gullied = self.gullied(along, off / out, thinned / out, length);
        let beside = (out / gullied - self.breadth(along)) / steepness;
        let distance = if past > 0.0 {
            beside.max(0.0).hypot(past)
        } else {
            beside
        };
        (distance, along)
    }

    /// Half its breadth `along` of the way up its axis, gullies aside, m.
    fn breadth(&self, along: f32) -> f32 {
        let Cut { taper, spread, .. } = self.cut;
        let left = 1.0 - along;
        let narrowed = (1.0 - spread) * left.powf(taper) + spread * left.powi(3);
        self.radius * narrowed * (along / CLOSED).min(1.0).sqrt()
    }

    /// What gullies leave of its breadth there, on the side the level
    /// direction (`cos`, `sin`) stands for.
    fn gullied(&self, along: f32, cos: f32, sin: f32, length: f32) -> f32 {
        let around = Vector3::new(cos, 0.0, sin);
        gullied(around, length * along / self.radius, GULLIES, self.seed)
    }

    /// Its axis, as long as takes its highest point to the height.
    fn axis(&self) -> Axis {
        let Cut { stem, bend, .. } = self.cut;
        let arc = (1.0 - stem) / bend;
        let length = self.height.abs() / (stem + arc * bend.min(FRAC_PI_2).sin());
        Axis {
            stem: stem * length,
            arc: arc * length,
            length,
        }
    }

    /// The way it goes from its foot.
    fn rising(&self) -> Vector3<f32> {
        Vector3::y() * self.height.signum()
    }

    /// The level direction across the way it bends.
    fn across(&self) -> Vector3<f32> {
        Vector3::y().cross(&self.toward)
    }
}

/// The line a spire goes round, m.
struct Axis {
    /// Length of its straight part, from the foot.
    stem: f32,
    /// Radius of the arc it then bends over in.
    arc: f32,
    /// Length of both.
    length: f32,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::distant_mountains::round::heading;

    /// Upright, hunched and curled, as a peak and as a root.
    #[test]
    fn its_distance_is_none_on_its_surface() {
        for (bend, height) in [(0.3, 60.0), (1.0, 60.0), (2.8, 60.0), (0.5, -40.0)] {
            let spire = Spire {
                foot: Vector3::new(5.0, 1.0, -3.0),
                radius: 9.0,
                height,
                toward: heading(0.15),
                cut: Cut {
                    thin: 0.6,
                    stem: 0.3,
                    bend,
                    taper: 0.7,
                    spread: 0.2,
                },
                seed: 7,
            };
            for nth in 0..200 {
                let nth = nth as f32;
                let on = spire.point(nth * 0.37, 0.05 + 0.9 * nth / 200.0);
                let (distance, _) = spire.distance(on, 10.0);
                assert!(distance.abs() < 0.05, "bent {bend}, {on}: {distance}");
            }
        }
    }
}
