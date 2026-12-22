//! What the jar breaks into: its own wall, cut along jagged cracks.
//!
//! ```text
//!   lip ┌───────────┐  one piece: neck, handles, stopper
//!       ├──/\──/\/──┤  ring crack 2
//!       │  │  │  │  │  four sherds
//!       ├─\/──/\──\─┤  ring crack 1
//!       │ │  │  │  ││  four sherds, their cracks between those above
//!       ├──/\─/\────┤  ring crack 0
//!  foot └───────────┘  one piece
//! ```
//!
//! Neighbours share a crack, so the sherds would fit back together, and each
//! wears its own share of the paint.

use std::sync::Arc;

use nalgebra::{Vector2, Vector3};

use super::form::{self, texture_v, CLAY, PAINTED};
use super::kind::Style;
use super::wall::Wall;
use crate::sculpture::{Part, Sculpture};
use crate::shape::{BevelledBox, Sheet};
use crate::utils::noise::scatter;

/// Sherds round each ring of the body.
const ROUND: u32 = 4;

/// How far a crack strays: along the wall, and round it, as shares of each.
const STRAY_ALONG: f32 = 0.022;
const STRAY_ROUND: f32 = 0.03;

/// Kinks in a crack round the whole jar, and in one up a ring.
const RING_KINKS: u32 = 18;
const RISE_KINKS: u32 = 5;

/// How finely a sherd is meshed, round the whole jar and along a piece.
const COLUMNS: u32 = 72;
const ROWS: u32 = 15;

/// The chips thrown off with them, and their half size, in shares of the
/// jar's height.
pub const CHIPS: u32 = 7;
const CHIP: (f32, f32) = (0.014, 0.03);

/// A piece of the wall: what it runs between, round it and along it.
#[derive(Clone)]
struct Patch {
    style: &'static Style,
    wall: Arc<Wall>,
    /// The cracks up its two sides, or `None` if it goes all the way round.
    sides: Option<[RiseCrack; 2]>,
    below: End,
    above: End,
}

/// Where a piece ends along the wall.
#[derive(Clone, Copy, PartialEq)]
enum End {
    Foot,
    Crack(usize),
    Lip,
}

/// A crack up a ring of sherds: where round the jar, and which one it is.
#[derive(Clone, Copy)]
struct RiseCrack {
    turn: f32,
    salt: u32,
}

impl RiseCrack {
    /// The `index`th crack up body ring `ring`.
    fn new(ring: u32, index: u32) -> Self {
        Self {
            turn: (index as f32 + 0.5 * ring as f32) / ROUND as f32,
            salt: 100 + ring * 16 + index % ROUND,
        }
    }

    /// Where round the jar it is, `up` of the way up its ring.
    fn at(self, up: f32) -> f32 {
        self.turn + STRAY_ROUND * jagged(self.salt, up * RISE_KINKS as f32, RISE_KINKS + 1)
    }
}

impl End {
    /// Where along `wall` it is, `turn` of the way round.
    fn along(self, style: &Style, wall: &Wall, turn: f32) -> f32 {
        match self {
            End::Foot => 0.0,
            End::Lip => 1.0,
            End::Crack(crack) => {
                let height = wall.at(1.0).y;
                let kinks = turn.rem_euclid(1.0) * RING_KINKS as f32;
                wall.along_at(style.cracks[crack] * height)
                    + STRAY_ALONG * jagged(crack as u32, kinks, RING_KINKS)
            }
        }
    }
}

/// A jagged line at `x` kinks along it, -1 to 1, the same again after
/// `period` kinks.
fn jagged(salt: u32, x: f32, period: u32) -> f32 {
    let kink = |i: u32| scatter(i % period, salt);
    let from = x.floor();
    let share = x - from;
    kink(from as u32) * (1.0 - share) + kink(from as u32 + 1) * share
}

impl Patch {
    /// Where round and along the wall the patch's square is at `at`.
    fn place(&self, at: Vector2<f32>) -> (f32, f32) {
        let turn = match self.sides {
            None => at.x,
            Some([left, right]) => {
                let (from, to) = (left.at(at.y), right.at(at.y));
                from + (to - from) * at.x
            }
        };
        let (from, to) = (
            self.below.along(self.style, &self.wall, turn),
            self.above.along(self.style, &self.wall, turn),
        );
        (turn, from + (to - from) * at.y)
    }

    /// The point at `at` in the patch's square, `depth` of the way through
    /// the wall, and the way out there.
    fn surface(&self, at: Vector2<f32>, depth: f32) -> (Vector3<f32>, Vector3<f32>) {
        let (turn, along) = self.place(at);
        let (point, out) = self.wall.surface(turn, along);
        (point - out * depth * self.thickness(), out)
    }

    /// How thick the wall is, m.
    fn thickness(&self) -> f32 {
        self.style.thickness * self.wall.at(1.0).y
    }

    fn columns(&self) -> u32 {
        match self.sides {
            None => COLUMNS,
            Some(_) => COLUMNS / ROUND,
        }
    }

    /// Its painted outside.
    fn outside(&self) -> Sheet {
        let (patch, painted) = (self.clone(), self.clone());
        Sheet::new(self.columns(), ROWS, move |at| patch.surface(at, 0.0)).uv_by(move |at| {
            let (turn, along) = painted.place(at);
            Vector2::new(turn, texture_v(&painted.wall, along))
        })
    }

    /// Its bare inside.
    fn inside(&self) -> Sheet {
        let patch = self.clone();
        Sheet::new(self.columns(), ROWS, move |at| {
            let (point, out) = patch.surface(at, 1.0);
            (point, -out)
        })
        .colour(self.style.bare)
    }

    /// A broken edge through the wall, along the side of its square that
    /// `edge` runs along, `inward` the way into the square from it.
    fn broken(
        &self,
        steps: u32,
        edge: impl Fn(f32) -> Vector2<f32> + Send + Sync + 'static,
        inward: Vector2<f32>,
    ) -> Sheet {
        let patch = self.clone();
        Sheet::new(steps, 1, move |at| {
            let on = edge(at.x);
            let (point, _) = patch.surface(on, at.y);
            let (within, _) = patch.surface(on + inward * 0.02, at.y);
            (point, (point - within).normalize())
        })
        .colour(self.style.bare)
    }

    /// `part` with this patch of wall in it, closed at its breaks.
    fn add_to(&self, part: Part) -> Part {
        let mut part = part
            .shape(self.outside(), PAINTED)
            .shape(self.inside(), CLAY);
        let columns = self.columns();
        if self.below != End::Foot {
            part = part.shape(
                self.broken(columns, |x| Vector2::new(x, 0.0), Vector2::y()),
                CLAY,
            );
        }
        if self.above != End::Lip {
            part = part.shape(
                self.broken(columns, |x| Vector2::new(x, 1.0), -Vector2::y()),
                CLAY,
            );
        }
        if self.sides.is_some() {
            part = part
                .shape(
                    self.broken(ROWS, |y| Vector2::new(0.0, y), Vector2::x()),
                    CLAY,
                )
                .shape(
                    self.broken(ROWS, |y| Vector2::new(1.0, y), -Vector2::x()),
                    CLAY,
                );
        }
        part
    }
}

/// Every sherd of a jar of `style` and `height`, a part each, where it was in the jar
/// standing on the origin.
pub fn sculpture(style: &'static Style, height: f32) -> Sculpture {
    let wall = Arc::new(Wall::new(style, height));
    let patch = |sides, below, above| Patch {
        style,
        wall: Arc::clone(&wall),
        sides,
        below,
        above,
    };
    let foot = {
        // The disc it stands on, drawn from outside; inside the hollow
        // foot nothing sees it.
        let under = wall.at(0.0).x;
        let disc = Sheet::new(24, 1, move |at| {
            let (sin, cos) = (at.x * std::f32::consts::TAU).sin_cos();
            (Vector3::new(sin, 0.0, cos) * under * at.y, -Vector3::y())
        })
        .colour(style.bare);
        patch(None, End::Foot, End::Crack(0)).add_to(Part::new().shape(disc, CLAY))
    };
    let body = (0..2u32).flat_map(|ring| (0..ROUND).map(move |index| (ring, index)));
    let mut sculpture = Sculpture::new().part(form::uneven(foot, height));
    for (ring, index) in body {
        let sides = [RiseCrack::new(ring, index), RiseCrack::new(ring, index + 1)];
        let sherd = patch(
            Some(sides),
            End::Crack(ring as usize),
            End::Crack(ring as usize + 1),
        );
        sculpture = sculpture.part(form::uneven(sherd.add_to(Part::new()), height));
    }
    let neck = patch(None, End::Crack(2), End::Lip).add_to(form::top(Part::new(), style, height));
    sculpture.part(form::uneven(neck, height))
}

/// The `i`th chip thrown off a jar of `style` and `height`: a crumb of its wall.
pub fn chip(style: &Style, height: f32, i: u32) -> Sculpture {
    let size = |axis: u32| {
        let share = 0.5 + 0.5 * scatter(i, 200 + axis);
        height * (CHIP.0 + (CHIP.1 - CHIP.0) * share)
    };
    let half = Vector3::new(size(0), 0.5 * style.thickness * height, size(1));
    let chip = BevelledBox::new(half, 0.2 * half.y).colour(style.bare);
    Sculpture::new().part(form::uneven(Part::new().shape(chip, CLAY), height))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::jar::kind::JarKind;
    use crate::rendering::material::MaterialId;

    fn sherd(ring: u32, index: u32) -> Patch {
        let style = JarKind::PaintedAmphora.style();
        Patch {
            style,
            wall: Arc::new(Wall::new(style, 1.2)),
            sides: Some([RiseCrack::new(ring, index), RiseCrack::new(ring, index + 1)]),
            below: End::Crack(ring as usize),
            above: End::Crack(ring as usize + 1),
        }
    }

    /// Neighbours meet along the crack between them, the last with the
    /// first too.
    #[test]
    fn sherds_fit_together_along_their_cracks() {
        for index in 0..ROUND {
            let (one, next) = (sherd(1, index), sherd(1, index + 1));
            for step in 0..=10 {
                let up = step as f32 / 10.0;
                let (a, _) = one.surface(Vector2::new(1.0, up), 0.0);
                let (b, _) = next.surface(Vector2::new(0.0, up), 0.0);
                assert!((a - b).norm() < 1e-4, "{index} at {up}: {a:?} {b:?}");
            }
        }
    }

    #[test]
    fn it_breaks_into_a_part_for_each_piece() {
        assert_eq!(
            sculpture(JarKind::PaintedAmphora.style(), 1.2)
                .sculpt()
                .looks(&[MaterialId(0); 2])
                .len(),
            10
        );
    }
}
