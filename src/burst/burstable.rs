//! A body full of juice that a hard enough blow splits or bursts.

use std::sync::Arc;

use nalgebra::{Unit, Vector3};
use specs::{Component, DenseVecStorage};

use super::husk::HuskPiece;
use super::leak::Leak;
use crate::model::Model;
use crate::stains::StainKind;

/// How hard a blow must be, as the change of velocity it gave the body,
/// m/s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BurstThresholds {
    /// Past this a knock splits the skin and it leaks as it goes.
    pub split: f32,
    /// Past this a knock bursts it.
    pub burst: f32,
    /// Past this a blast splits it. Lower than a knock's: a blast presses
    /// on the whole skin at once, where a knock meets it at a patch.
    pub blast_split: f32,
    /// Past this a blast bursts it.
    pub blast_burst: f32,
}

impl Default for BurstThresholds {
    /// A fruit splits dropped from about 1.3 m onto hard ground, and bursts
    /// dropped from about 3.3 m: what a fall off a terrace does, and a
    /// tumble across a lawn does not. A grenade bursts a fruit within about
    /// 2 m of it (one of half a metre's radius is thrown at 7 m/s from
    /// 1.5 m) and splits one a little further off.
    fn default() -> Self {
        Self {
            split: 5.0,
            burst: 8.0,
            blast_split: 3.0,
            blast_burst: 5.0,
        }
    }
}

/// What a burst throws and leaves.
#[derive(Clone)]
pub struct Juice {
    /// The stain it leaves.
    pub stain: StainKind,
    /// Its colour in the air, linear.
    pub spray: Vector3<f32>,
    /// The pieces of flesh and skin it flies apart into, drawn about their
    /// own centres, each thrown once.
    pub pieces: Vec<Arc<Model>>,
    /// How often a piece bounces before it ends where it lands: flesh not at
    /// all, a hard seed a few times.
    pub bounces: u32,
}

/// How a body is drawn once its skin has split, for one that shows it.
#[derive(Clone)]
pub struct SplitLook {
    /// The whole of it, in its body's frame.
    pub model: Arc<Model>,
    /// The way out to where it is open, in its body's frame: where it leaks.
    pub at: Unit<Vector3<f32>>,
}

/// The shape it lies in, as its splat takes it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BurstShape {
    /// Round: its splat spreads from where it struck.
    Round,
    /// Long along `axis` (in its own frame) for `half_length` either side of
    /// its middle, m: its splat lies the length of it.
    Long {
        axis: Unit<Vector3<f32>>,
        half_length: f32,
    },
}

/// Whether the skin still holds.
#[derive(Debug, Clone, PartialEq)]
pub enum Rind {
    Whole,
    /// Split: it leaks as it rolls.
    Split(Leak),
}

#[derive(Component, Clone)]
#[storage(DenseVecStorage)]
pub struct Burstable {
    pub juice: Juice,
    /// Its radius, m: what sizes its splat, spray and pieces.
    pub radius: f32,
    pub thresholds: BurstThresholds,
    pub shape: BurstShape,
    /// The pieces of a hard skin, left lying as bodies when it bursts. A
    /// fruit has none: all of it flies.
    pub husk: Vec<HuskPiece>,
    /// How it is drawn once split; as it was if `None`, and split where it
    /// was struck.
    pub split_look: Option<SplitLook>,
    pub rind: Rind,
    /// Its velocity the frame before, m/s: how it was moving when the blow
    /// that bursts it came, which the solve has already taken away.
    pub last_velocity: Vector3<f32>,
}

impl Burstable {
    /// A round body of `radius` full of `juice`.
    pub fn new(juice: Juice, radius: f32) -> Self {
        Self {
            juice,
            radius,
            thresholds: BurstThresholds::default(),
            shape: BurstShape::Round,
            husk: Vec::new(),
            split_look: None,
            rind: Rind::Whole,
            last_velocity: Vector3::zeros(),
        }
    }

    /// This body, giving at `thresholds`.
    pub fn giving_at(mut self, thresholds: BurstThresholds) -> Self {
        self.thresholds = thresholds;
        self
    }

    /// This body, leaving `husk` when it bursts.
    pub fn with_husk(mut self, husk: Vec<HuskPiece>) -> Self {
        self.husk = husk;
        self
    }

    /// This body, drawn as `look` once it has split.
    pub fn splitting_to(mut self, look: SplitLook) -> Self {
        self.split_look = Some(look);
        self
    }

    /// This body, long along `axis` (its own frame) for `half_length`
    /// either side of its middle.
    pub fn long(mut self, axis: Unit<Vector3<f32>>, half_length: f32) -> Self {
        self.shape = BurstShape::Long { axis, half_length };
        self
    }
}
