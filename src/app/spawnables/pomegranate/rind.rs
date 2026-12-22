//! The skin of a pomegranate, and pieces of it cut along jagged cracks.
//!
//! ```text
//!        crown          polar 0
//!       ╱─\/─╲          the crown's crack
//!      ╱ │  │ ╲         shoulders, the cracks between them gaping when ripe
//!     │─/\─\/──│        the waist's crack
//!      ╲  │ │ ╱         the bowl, its cracks between those above
//!       ╲────╱          polar π
//! ```

use std::f32::consts::{PI, TAU};

use nalgebra::{Vector2, Vector3};

use super::form::{PITH, SKIN};
use crate::rendering::colour::Colour;
use crate::sculpture::Part;
use crate::shape::Sheet;
use crate::utils::noise::scatter;

/// Pieces round the shoulders, and round the bowl.
pub const ROUND: u32 = 4;

/// Where the crown's crack and the waist's run, radians down from the top.
pub const CROWN_CRACK: f32 = 0.42;
pub const WAIST_CRACK: f32 = 1.7;

/// How thick the rind is, as a share of the radius.
const THICKNESS: f32 = 0.07;

/// The rind is a little six-sided: how far its flats lie in from the ball,
/// and how far it rises under the crown, as shares of the radius.
const SIDES: f32 = 6.0;
const FLATS: f32 = 0.018;
const NECK: f32 = 0.05;
const NECK_WIDTH: f32 = 0.2;

/// How far a crack strays: up and down in radians, and round in turns.
const STRAY_DOWN: f32 = 0.06;
const STRAY_ROUND: f32 = 0.012;

/// Kinks in a crack all the way round, and in one from crown to waist.
const RING_KINKS: u32 = 20;
const FALL_KINKS: u32 = 7;

/// How finely it is meshed, round the whole and from top to bottom.
const COLUMNS: u32 = 72;
const ROWS: u32 = 36;

/// The inside of the rind, linear.
const CREAM: Colour = Colour::new(0.86, 0.66, 0.36, 1.0);

/// How far each of the shoulders' cracks gapes when it splits, in turns
/// either way at its widest: one gash, two lesser ones and a hairline.
const GAPES: [f32; ROUND as usize] = [0.042, 0.012, 0.026, 0.003];

/// The skin of a whole pomegranate of `radius`, about its centre.
#[derive(Debug, Clone, Copy)]
pub struct Rind {
    pub radius: f32,
}

/// Where a piece ends, up or down.
#[derive(Debug, Clone, Copy, PartialEq)]
enum End {
    Top,
    Crown,
    Waist,
    Bottom,
}

/// A crack down the shoulders or the bowl.
#[derive(Debug, Clone, Copy)]
struct Fall {
    turn: f32,
    salt: u32,
    /// How far it gapes at its widest, turns, signed the way this edge of
    /// it draws back.
    gape: f32,
}

/// A piece of the rind: what it runs between, round and down.
#[derive(Debug, Clone, Copy)]
pub struct Patch {
    rind: Rind,
    /// The cracks down its two sides, or `None` if it goes all the way
    /// round.
    sides: Option<[Fall; 2]>,
    above: End,
    below: End,
}

/// The way out from the middle, `turn` of the way round and `polar` radians
/// down from the top.
pub fn direction(turn: f32, polar: f32) -> Vector3<f32> {
    let (sin, cos) = (turn * TAU).sin_cos();
    Vector3::new(polar.sin() * sin, polar.cos(), polar.sin() * cos)
}

/// How far a gaping crack is open at `polar`, against its widest: shut at
/// the crown and at the waist, widest nearer the crown.
fn openness(polar: f32) -> f32 {
    let down = ((polar - CROWN_CRACK) / (WAIST_CRACK - CROWN_CRACK)).clamp(0.0, 1.0);
    down.sqrt() * (1.0 - down) / 0.385
}

/// How far, in turns, the point `turn` round and `polar` down lies from the
/// open part of the nearest gaping crack; negative inside it.
pub fn beyond_gape(turn: f32, polar: f32) -> f32 {
    (0..ROUND)
        .map(|index| {
            let crack = Fall::shoulder(index, 0.0).turn_at(polar);
            let apart = (turn - crack + 0.5).rem_euclid(1.0) - 0.5;
            apart.abs() - GAPES[index as usize] * openness(polar)
        })
        .fold(f32::MAX, f32::min)
}

/// The way out to the middle of the widest gash.
pub fn gash() -> Vector3<f32> {
    direction(0.0, CROWN_CRACK + (WAIST_CRACK - CROWN_CRACK) / 3.0)
}

/// A jagged line at `x` kinks along it, -1 to 1, the same again after
/// `period` kinks.
fn jagged(salt: u32, x: f32, period: u32) -> f32 {
    let kink = |i: u32| scatter(i % period, salt);
    let from = x.floor();
    let share = x - from;
    kink(from as u32) * (1.0 - share) + kink(from as u32 + 1) * share
}

impl Fall {
    /// The `index`th crack down the shoulders, this edge of it drawn back
    /// `side` (-1, 0 or 1) of its gape.
    fn shoulder(index: u32, side: f32) -> Self {
        let round = index % ROUND;
        Self {
            turn: index as f32 / ROUND as f32,
            salt: 300 + round,
            gape: side * GAPES[round as usize],
        }
    }

    /// The `index`th crack down the bowl.
    fn bowl(index: u32) -> Self {
        Self {
            turn: (index as f32 + 0.5) / ROUND as f32,
            salt: 320 + index % ROUND,
            gape: 0.0,
        }
    }

    /// Where round it is, `polar` down.
    fn turn_at(self, polar: f32) -> f32 {
        let kinks = polar / PI * 2.0 * FALL_KINKS as f32;
        self.turn
            + STRAY_ROUND * jagged(self.salt, kinks, 2 * FALL_KINKS + 1)
            + self.gape * openness(polar)
    }
}

impl End {
    /// How far down it is, `turn` of the way round.
    fn polar(self, turn: f32) -> f32 {
        let crack = |at: f32, salt: u32| {
            let kinks = turn.rem_euclid(1.0) * RING_KINKS as f32;
            at + STRAY_DOWN * jagged(salt, kinks, RING_KINKS)
        };
        match self {
            End::Top => 0.0,
            End::Crown => crack(CROWN_CRACK, 340),
            End::Waist => crack(WAIST_CRACK, 341),
            End::Bottom => PI,
        }
    }
}

impl Rind {
    /// The point of the skin out along `out`, a unit vector.
    fn point(&self, out: Vector3<f32>) -> Vector3<f32> {
        let across = out.xz().norm_squared();
        let flat = 0.5 * (1.0 - (SIDES * out.x.atan2(out.z)).cos());
        let polar = out.y.clamp(-1.0, 1.0).acos();
        let neck = (-(polar / NECK_WIDTH).powi(2)).exp();
        out * self.radius * (1.0 - FLATS * flat * across + NECK * neck)
    }

    /// The point of the skin out along `out`, and the way it faces there.
    pub fn surface(&self, out: Vector3<f32>) -> (Vector3<f32>, Vector3<f32>) {
        const STEP: f32 = 0.01;
        let aside = if out.y.abs() < 0.9 {
            Vector3::y()
        } else {
            Vector3::x()
        };
        let one = out.cross(&aside).normalize();
        let other = out.cross(&one);
        let slope = |way: Vector3<f32>| {
            self.point((out + way * STEP).normalize()) - self.point((out - way * STEP).normalize())
        };
        let facing = slope(one).cross(&slope(other)).normalize();
        let facing = if facing.dot(&out) < 0.0 {
            -facing
        } else {
            facing
        };
        (self.point(out), facing)
    }

    /// How thick it is, m.
    pub fn thickness(&self) -> f32 {
        THICKNESS * self.radius
    }

    fn patch(&self, sides: Option<[Fall; 2]>, above: End, below: End) -> Patch {
        Patch {
            rind: *self,
            sides,
            above,
            below,
        }
    }

    /// All of it in one.
    pub fn whole(&self) -> Patch {
        self.patch(None, End::Top, End::Bottom)
    }

    /// The cap the crown stands on.
    pub fn cap(&self) -> Patch {
        self.patch(None, End::Top, End::Crown)
    }

    /// All of it split down the shoulders' cracks, which gape between the
    /// crown and the waist and are shut above and below: each piece runs from
    /// top to bottom, so neighbours meet corner to corner where they are shut.
    pub fn split(self) -> impl Iterator<Item = Patch> {
        self.round(1.0, End::Top, End::Bottom)
    }

    /// The pieces between the crown and the waist.
    pub fn shoulders(self) -> impl Iterator<Item = Patch> {
        self.round(0.0, End::Crown, End::Waist)
    }

    /// The pieces between the shoulders' cracks, from `above` to `below`, the
    /// cracks open `open` of their gape.
    fn round(self, open: f32, above: End, below: End) -> impl Iterator<Item = Patch> {
        (0..ROUND).map(move |index| {
            let sides = [
                Fall::shoulder(index, open),
                Fall::shoulder(index + 1, -open),
            ];
            self.patch(Some(sides), above, below)
        })
    }

    /// The pieces below the waist.
    pub fn bowl_pieces(self) -> impl Iterator<Item = Patch> {
        (0..ROUND).map(move |index| {
            let sides = [Fall::bowl(index), Fall::bowl(index + 1)];
            self.patch(Some(sides), End::Waist, End::Bottom)
        })
    }
}

impl Patch {
    /// How far round and how far down the patch's square is at `at`.
    fn place(&self, at: Vector2<f32>) -> (f32, f32) {
        let Some([left, right]) = self.sides else {
            let (from, to) = (self.above.polar(at.x), self.below.polar(at.x));
            return (at.x, from + (to - from) * at.y);
        };
        // Down first, at the turn it would be with straight sides, then
        // round between the cracks as they are that far down.
        let turn = left.turn + (right.turn - left.turn) * at.x;
        let (from, to) = (self.above.polar(turn), self.below.polar(turn));
        let polar = from + (to - from) * at.y;
        let (from, to) = (left.turn_at(polar), right.turn_at(polar));
        (from + (to - from) * at.x, polar)
    }

    /// The point at `at` in the patch's square, `depth` of the way through
    /// the rind, and the way out there.
    pub fn surface(&self, at: Vector2<f32>, depth: f32) -> (Vector3<f32>, Vector3<f32>) {
        let (turn, polar) = self.place(at);
        let (point, facing) = self.rind.surface(direction(turn, polar));
        (point - facing * depth * self.rind.thickness(), facing)
    }

    fn columns(&self) -> u32 {
        self.sides.map_or(COLUMNS, |_| COLUMNS / ROUND)
    }

    fn rows(&self) -> u32 {
        let share = (self.below.polar(0.0) - self.above.polar(0.0)) / PI;
        ((ROWS as f32 * share).round() as u32).max(6)
    }

    /// Its painted outside.
    pub fn outside(&self, colour: Colour) -> Sheet {
        let patch = *self;
        Sheet::new(self.columns(), self.rows(), move |at| {
            patch.surface(at, 0.0)
        })
        .uv_by(move |at| {
            let (turn, polar) = patch.place(at);
            Vector2::new(turn, polar / PI)
        })
        .colour(colour)
    }

    /// `part` with this piece in it, its skin in `colour`, lined with pith
    /// and closed at its breaks.
    pub fn add_to(&self, part: Part, colour: Colour) -> Part {
        let patch = *self;
        let inside = Sheet::new(self.columns(), self.rows(), move |at| {
            let (point, facing) = patch.surface(at, 1.0);
            (point, -facing)
        })
        .colour(CREAM);
        let mut part = part.shape(self.outside(colour), SKIN).shape(inside, PITH);
        let (columns, rows) = (self.columns(), self.rows());
        if self.above != End::Top {
            part = part.shape(
                self.broken(columns, |x| Vector2::new(x, 0.0), Vector2::y()),
                PITH,
            );
        }
        if self.below != End::Bottom {
            part = part.shape(
                self.broken(columns, |x| Vector2::new(x, 1.0), -Vector2::y()),
                PITH,
            );
        }
        if self.sides.is_some() {
            part = part
                .shape(
                    self.broken(rows, |y| Vector2::new(0.0, y), Vector2::x()),
                    PITH,
                )
                .shape(
                    self.broken(rows, |y| Vector2::new(1.0, y), -Vector2::x()),
                    PITH,
                );
        }
        part
    }

    /// A broken edge through the rind, along the side of its square that
    /// `edge` runs along, `inward` the way into the square from it.
    fn broken(
        &self,
        steps: u32,
        edge: impl Fn(f32) -> Vector2<f32> + Send + Sync + 'static,
        inward: Vector2<f32>,
    ) -> Sheet {
        let patch = *self;
        Sheet::new(steps, 1, move |at| {
            let on = edge(at.x);
            let (point, facing) = patch.surface(on, at.y);
            let (within, _) = patch.surface(on + inward * 0.02, at.y);
            // At the bottom every side meets, and there is no way in.
            let out = (point - within).try_normalize(1e-6).unwrap_or(facing);
            (point, out)
        })
        .colour(CREAM)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RIND: Rind = Rind { radius: 0.5 };

    /// Neighbours meet along the crack between them, the last with the
    /// first too.
    #[test]
    fn pieces_fit_together_along_their_cracks() {
        for pieces in [
            RIND.shoulders().collect::<Vec<_>>(),
            RIND.bowl_pieces().collect(),
        ] {
            for (index, one) in pieces.iter().enumerate() {
                let next = &pieces[(index + 1) % pieces.len()];
                for step in 0..=10 {
                    let down = step as f32 / 10.0;
                    let (a, _) = one.surface(Vector2::new(1.0, down), 0.0);
                    let (b, _) = next.surface(Vector2::new(0.0, down), 0.0);
                    assert!((a - b).norm() < 1e-4, "{index} at {down}: {a:?} {b:?}");
                }
            }
        }
    }

    /// The middle of the gash is open, and the skin opposite it is not.
    #[test]
    fn the_gash_is_open() {
        let polar = gash().y.acos();
        assert!(beyond_gape(0.0, polar) < 0.0);
        assert!(beyond_gape(0.125, polar) > 0.0);
        assert!(beyond_gape(0.0, WAIST_CRACK) >= 0.0);
    }
}
