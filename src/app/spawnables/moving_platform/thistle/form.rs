//! The thistle's measures: where everything on it is, for the box deck it
//! stands in for.
//!
//! ```text
//!     ┌──────·──────┐    the box
//!     │  ·       ·  │
//!     │·  rounded  ·│    its rim touches the box at the middle of each side,
//!     ·   square    ·    where it is boarded, and leaves its corners to the
//!     │·           ·│    petals
//!     │  ·       ·  │
//!     └──────·──────┘
//! ```

use std::f32::consts::TAU;
use std::ops::RangeInclusive;

use nalgebra::Vector3;

use crate::utils::noise::scatter;

/// Half of the boxes it fills, which are square from above, m: across, and
/// through. Its relief and its petals are made for these: filling another,
/// what is drawn strays from the one hull it collides as by more than whoever
/// stands on it may meet.
pub const HALF_ACROSS: RangeInclusive<f32> = 1.0..=1.5;
pub const HALF_THROUGH: f32 = 0.15;
/// Half the box of the one tools show, m: the largest, which most levels have.
pub const SHOWN: Vector3<f32> = Vector3::new(*HALF_ACROSS.end(), HALF_THROUGH, *HALF_ACROSS.end());

/// How square its rim is from above: 2 is an ellipse, higher is boxier.
const SQUARENESS: f32 = 3.0;

/// How far out over the rim's nearest a petal that moves reaches, open, m;
/// and how much of the way from the rim to the box's corner it reaches more.
const OVERHANG: f32 = 0.34;
const INTO_CORNER: f32 = 0.55;

/// Petals that move, and how far in from the rim, as a share of the way, and
/// how high, as a share of half its thickness, each is hinged.
const PETALS: usize = 21;
const HINGE: (f32, f32) = (0.9, 0.12);
/// Every so many of them is a bract: longer, and narrower, as shares.
const BRACT_EVERY: usize = 3;
const BRACT: (f32, f32) = (1.12, 0.4);
/// How unevenly they stand and how unalike in length they are, as shares of
/// the way from one to the next and of their length.
const UNEVEN: f32 = 0.22;
const UNALIKE: f32 = 0.26;

/// Its tendrils: how far to one side of astern each points, radians, how many
/// beads it has, and the radius of the first, m.
const STRANDS: [(f32, usize, f32); 3] = [(-0.44, 20, 0.05), (0.05, 25, 0.058), (0.5, 18, 0.046)];
/// How much smaller each bead is than the one before, and how much larger the
/// last is than it would be: a pearl.
const DWINDLING: f32 = 0.95;
const PEARL: f32 = 1.9;
/// From one bead's middle to the next, of their radius.
const BEAD_STEP: f32 = 1.72;
/// Where the stems leave its belly, as a share of half its thickness below its
/// middle, and how far out they run under it, of the nearest its rim is.
const STEM_DEPTH: f32 = 1.4;
const STEM_REACH: f32 = 0.82;

/// The measures of a thistle that fills a box.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Form {
    /// Half the box: across, through and along.
    pub half: Vector3<f32>,
}

/// Where a petal that moves grows, and how big it is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PetalPlace {
    /// Where it is hinged.
    pub hinge: Vector3<f32>,
    /// The way it points, radians from +Z toward +X.
    pub bearing: f32,
    /// How far it reaches from its hinge along that, and how wide it is, m.
    pub reach: f32,
    pub width: f32,
    /// Whether it is a bract, narrow and long.
    pub bract: bool,
    /// Seed of what is its own.
    pub seed: u32,
}

/// A tendril: a stem under the belly, and the beads strung on from its end.
#[derive(Debug, Clone, PartialEq)]
pub struct Strand {
    /// Where its stem grows from, and how long it is, m.
    pub root: Vector3<f32>,
    pub stem: f32,
    /// How far to one side of straight astern it points, radians.
    pub fanned: f32,
    /// The radius of each bead, from the stem out, m.
    pub beads: Vec<f32>,
}

impl Strand {
    /// From each bead's middle to the last one's, and the first's to the end
    /// of the stem, m.
    pub fn steps(&self) -> Vec<f32> {
        let before = std::iter::once(&0.0).chain(&self.beads);
        before
            .zip(&self.beads)
            .map(|(before, bead)| 0.5 * BEAD_STEP * (before + bead))
            .collect()
    }
}

/// What grows from its body and moves.
#[derive(Debug, Clone, PartialEq)]
pub enum Limb {
    Petal(PetalPlace),
    Tendril(Strand),
}

impl Limb {
    /// How many parts of its model it is: a petal is one, a tendril its stem
    /// and then one to a bead.
    pub fn parts(&self) -> usize {
        match self {
            Self::Petal(_) => 1,
            Self::Tendril(strand) => 1 + strand.beads.len(),
        }
    }
}

/// Straight out from the middle on `bearing`, radians from +Z toward +X.
pub fn out(bearing: f32) -> Vector3<f32> {
    Vector3::new(bearing.sin(), 0.0, bearing.cos())
}

impl Form {
    /// Why no thistle fills this box, if none does.
    pub fn validate(&self) -> Result<(), String> {
        let (x, y, z) = (self.half.x, self.half.y, self.half.z);
        if x == z && y == HALF_THROUGH && HALF_ACROSS.contains(&x) {
            return Ok(());
        }
        let (least, most) = (HALF_ACROSS.start(), HALF_ACROSS.end());
        Err(format!(
            "a thistle is square, of half extents {least} to {most} m across and \
             {HALF_THROUGH} m through, not ({x}, {y}, {z}): set its `half_extents`"
        ))
    }

    /// What grows from it, in the order its model's parts have them, after
    /// the body's.
    pub fn limbs(&self) -> Vec<Limb> {
        let petals = self.petals().into_iter().map(Limb::Petal);
        let tendrils = self.strands().into_iter().map(Limb::Tendril);
        petals.chain(tendrils).collect()
    }

    /// How far the rim is from the middle on `bearing`, m.
    pub fn rim(&self, bearing: f32) -> f32 {
        let share = |along: f32, half: f32| (along.abs() / half).powf(SQUARENESS);
        (share(bearing.sin(), self.half.x) + share(bearing.cos(), self.half.z))
            .powf(-1.0 / SQUARENESS)
    }

    /// How far the box's side is from the middle on `bearing`, m.
    fn side(&self, bearing: f32) -> f32 {
        (self.half.x / bearing.sin().abs()).min(self.half.z / bearing.cos().abs())
    }

    /// The place `share` of the way out to the rim on `bearing`, `height` of
    /// half its thickness over its middle.
    pub fn at(&self, bearing: f32, share: f32, height: f32) -> Vector3<f32> {
        out(bearing) * (self.rim(bearing) * share) + Vector3::y() * (self.half.y * height)
    }

    /// How far out `at` is, as a share of the way to the rim, and on which
    /// bearing.
    pub fn share_of(&self, at: &Vector3<f32>) -> (f32, f32) {
        let bearing = at.x.atan2(at.z);
        (at.xz().norm() / self.rim(bearing), bearing)
    }

    /// Its tendrils.
    fn strands(&self) -> Vec<Strand> {
        STRANDS
            .iter()
            .map(|&(fanned, beads, first)| Strand {
                root: -Vector3::y() * (self.half.y * STEM_DEPTH),
                stem: STEM_REACH * self.half.x.min(self.half.z),
                fanned,
                beads: (0..beads)
                    .map(|nth| {
                        let pearl = if nth + 1 == beads { PEARL } else { 1.0 };
                        first * DWINDLING.powi(nth as i32) * pearl
                    })
                    .collect(),
            })
            .collect()
    }

    /// The petals that move, in order round it.
    fn petals(&self) -> Vec<PetalPlace> {
        (0..PETALS)
            .map(|nth| {
                let seed = nth as u32;
                let bearing = (nth as f32 + UNEVEN * scatter(seed, 11)) / PETALS as f32 * TAU;
                let rim = self.rim(bearing);
                let tip = rim + OVERHANG + INTO_CORNER * (self.side(bearing) - rim);
                let hinge = self.at(bearing, HINGE.0, HINGE.1);
                let unalike = 1.0 - UNALIKE * (0.5 + 0.5 * scatter(seed, 12));
                let bract = nth % BRACT_EVERY == 1;
                let (longer, narrower) = if bract { BRACT } else { (1.0, 1.0) };
                PetalPlace {
                    hinge,
                    bearing,
                    reach: (tip - hinge.xz().norm()) * unalike * longer,
                    width: rim * TAU / PETALS as f32 * (1.4 + 0.16 * scatter(seed, 13)) * narrower,
                    bract,
                    seed,
                }
            })
            .collect()
    }
}
