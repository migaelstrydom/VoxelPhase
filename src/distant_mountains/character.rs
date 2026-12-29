//! What makes one mountain unlike the next: how its peaks are cut and stand.

use nalgebra::Vector3;
use rand::rngs::StdRng;
use rand::Rng;

use super::round::heading;
use super::spire::{Cut, Spire};

/// The turn from one spire to the next, which never lines three up.
const GOLDEN_TURN: f32 = 0.381_966;

/// How many roots a floating mountain has.
const ROOTS: u32 = 4;
/// How far down they start, of the mountain's radius: inside its body, and low
/// enough to come out underneath it.
const ROOTS_FROM: f32 = 0.18;
/// How far down the longest goes, of the mountain's radius.
pub const ROOTS_TO: f32 = 1.35;

/// A mountain's character: which strange rock it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Character {
    /// Blades leaning out of one stem, one over the next like petals.
    Blades,
    /// A great hunched slab, blunt, and thin spires behind it.
    Slab,
    /// A horn that curls right over, among low round shells.
    Horn,
}

/// Where a spire stands and how large it is, as shares of its mountain's
/// radius and height.
struct Stand {
    /// Of the middle of its foot from the mountain's.
    aside: Vector3<f32>,
    height: f32,
    breadth: f32,
    toward: Vector3<f32>,
    cut: Cut,
}

impl Character {
    /// One of them, by chance.
    pub fn drawn(rng: &mut StdRng) -> Self {
        [Self::Blades, Self::Slab, Self::Horn][rng.gen_range(0..3)]
    }

    /// `count` peaks of a mountain `radius` wide, the first of them reaching its
    /// whole `height`.
    pub fn peaks(self, count: u32, height: f32, radius: f32, rng: &mut StdRng) -> Vec<Spire> {
        // The way the mountain runs: its spires stand along it and bend its
        // way, so that they are seen broad from the same side.
        let along = rng.gen_range(0.0..1.0);
        (0..count)
            .map(|nth| {
                let stand = match self {
                    Self::Blades => blade(nth, count, along, rng),
                    Self::Slab => slab_or_spire(nth, along, rng),
                    Self::Horn => horn_or_shell(nth, along, rng),
                };
                stand.spire(height, radius, rng)
            })
            .collect()
    }

    /// The roots of a floating mountain `radius` wide.
    pub fn roots(radius: f32, rng: &mut StdRng) -> Vec<Spire> {
        let first = rng.gen_range(0.0..1.0);
        (0..ROOTS)
            .map(|nth| {
                let turn = first + nth as f32 * GOLDEN_TURN;
                let longest = nth == 0;
                let height = if longest {
                    1.0
                } else {
                    rng.gen_range(0.4..0.75)
                };
                let stand = Stand {
                    aside: heading(turn) * if longest { 0.08 } else { 0.32 }
                        - Vector3::y() * ROOTS_FROM,
                    height,
                    breadth: 0.28 + 0.3 * height,
                    toward: heading(turn + rng.gen_range(-0.2..0.2)),
                    cut: Cut {
                        thin: rng.gen_range(0.7..0.95),
                        stem: 0.3,
                        bend: rng.gen_range(0.15..0.6),
                        taper: 0.7,
                        spread: 0.35,
                    },
                };
                stand.spire((ROOTS_FROM - ROOTS_TO) * radius, radius, rng)
            })
            .collect()
    }
}

/// The `nth` of `count` blades: the tallest in the middle, the others by turns
/// to either side of it, leaning out the more the farther they stand.
fn blade(nth: u32, count: u32, along: f32, rng: &mut StdRng) -> Stand {
    let side = if nth % 2 == 0 { 1.0 } else { -1.0 };
    let place = nth.div_ceil(2) as f32 / (count / 2).max(1) as f32;
    let way = heading(along + rng.gen_range(-0.06..0.06)) * side;
    let depth = heading(along + 0.25) * rng.gen_range(-0.4..0.4);
    let height = if nth == 0 {
        1.0
    } else {
        (1.0 - 0.4 * place) * rng.gen_range(0.6..1.0)
    };
    Stand {
        aside: way * 0.5 * place * rng.gen_range(0.7..1.0) + depth,
        height,
        breadth: rng.gen_range(0.44..0.64),
        toward: way,
        cut: Cut {
            thin: rng.gen_range(0.4..0.6),
            stem: 0.1,
            bend: 0.25 + 0.6 * place,
            taper: rng.gen_range(0.6..0.85),
            spread: 0.25,
        },
    }
}

/// The slab first, then the thin spires behind it.
fn slab_or_spire(nth: u32, along: f32, rng: &mut StdRng) -> Stand {
    if nth == 0 {
        return Stand {
            aside: heading(along) * -0.2,
            height: 1.0,
            breadth: 0.72,
            toward: heading(along),
            cut: Cut {
                thin: 0.6,
                stem: 0.25,
                bend: rng.gen_range(0.8..1.1),
                taper: 0.42,
                spread: 0.15,
            },
        };
    }
    let side = if nth % 2 == 0 { 1.0 } else { -1.0 };
    Stand {
        aside: heading(along) * -side * rng.gen_range(0.4..0.65)
            + heading(along + 0.25) * side * rng.gen_range(0.2..0.45),
        height: rng.gen_range(0.5..0.95),
        breadth: rng.gen_range(0.24..0.34),
        toward: heading(along + rng.gen_range(-0.15..0.15)) * side,
        cut: Cut {
            thin: rng.gen_range(0.6..0.9),
            stem: 0.3,
            bend: rng.gen_range(0.15..0.45),
            taper: 0.95,
            spread: 0.35,
        },
    }
}

/// The horn first, then the shells round its foot.
fn horn_or_shell(nth: u32, along: f32, rng: &mut StdRng) -> Stand {
    if nth == 0 {
        return Stand {
            aside: heading(along) * -0.35,
            // Its axis: its own breadth, where it curls over, makes up the rest.
            height: 0.92,
            breadth: 0.5,
            toward: heading(along),
            cut: Cut {
                thin: 0.7,
                stem: 0.5,
                bend: rng.gen_range(2.2..3.0),
                taper: 0.75,
                spread: 0.2,
            },
        };
    }
    let turn = along + 0.1 + nth as f32 * GOLDEN_TURN;
    Stand {
        aside: heading(turn) * rng.gen_range(0.4..0.6),
        height: rng.gen_range(0.35..0.62),
        breadth: rng.gen_range(0.42..0.56),
        toward: heading(turn + rng.gen_range(-0.1..0.1)),
        cut: Cut {
            thin: rng.gen_range(0.6..0.9),
            stem: 0.1,
            bend: rng.gen_range(0.5..1.2),
            taper: 0.45,
            spread: 0.1,
        },
    }
}

impl Stand {
    /// The spire itself, on a mountain `radius` wide whose peaks go up to
    /// `height`.
    fn spire(self, height: f32, radius: f32, rng: &mut StdRng) -> Spire {
        Spire {
            foot: self.aside * radius,
            radius: self.breadth * radius,
            height: self.height * height,
            toward: self.toward,
            cut: self.cut,
            seed: rng.gen(),
        }
    }
}
