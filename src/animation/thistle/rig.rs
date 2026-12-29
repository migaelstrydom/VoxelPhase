//! The rig itself: what a thistle feels in a frame, and the wind, the petals
//! and the tendrils that answer it.

use nalgebra::Vector3;
use specs::{Component, DenseVecStorage};

use super::petals::{PetalRoom, PetalRow};
use super::tendrils::Tendril;
use crate::model::{Model, Transform};

/// How long the wind takes to be felt, s: what smooths a turnaround into
/// petals that open and close.
const WIND_LAG: f32 = 0.16;

/// Something striking the thistle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Blow {
    /// Where, in the entity's frame.
    pub at: Vector3<f32>,
    /// How sudden, m/s.
    pub speed: f32,
}

/// A straight line along which something in the way is felt for, in the
/// entity's frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Feeler {
    pub from: Vector3<f32>,
    /// Its way, of length 1.
    pub way: Vector3<f32>,
    /// How far along that it feels, m.
    pub length: f32,
}

/// What a thistle feels in a frame, in its entity's frame.
#[derive(Debug, Clone, Default)]
pub struct Felt {
    /// How it moves, m/s.
    pub velocity: Vector3<f32>,
    /// Where whoever may tread on a petal stands.
    pub trodden_at: Option<Vector3<f32>>,
    /// What room each petal has, in the order of [`PetalRow::feelers`].
    pub room: Vec<PetalRoom>,
    /// How far each tendril's feeler goes before it meets something, m.
    pub astern: Vec<Option<f32>>,
    /// What struck it.
    pub blows: Vec<Blow>,
}

/// A thistle's petals and tendrils.
#[derive(Component, Debug, Clone)]
#[storage(DenseVecStorage)]
pub struct ThistleRig {
    petals: PetalRow,
    tendrils: Vec<Tendril>,
    /// The speed at which the wind is at its strongest, m/s.
    cruise_speed: f32,
    /// The wind felt, in the entity's frame, a share of that at cruising
    /// speed.
    air: Vector3<f32>,
    /// Seconds it has lived.
    clock: f32,
}

impl ThistleRig {
    /// A rig at rest, that sweeps its petals furthest at `cruise_speed` m/s.
    pub fn new(petals: PetalRow, tendrils: Vec<Tendril>, cruise_speed: f32) -> Self {
        Self {
            petals,
            tendrils,
            cruise_speed,
            air: Vector3::zeros(),
            clock: 0.0,
        }
    }

    /// Its petals and its tendrils, for where they feel for what is in their
    /// way.
    pub fn petals(&self) -> &PetalRow {
        &self.petals
    }

    pub fn tendrils(&self) -> &[Tendril] {
        &self.tendrils
    }

    /// Carry it `dt` seconds on, feeling `felt`.
    pub fn advance(&mut self, dt: f32, felt: &Felt) {
        self.clock += dt;
        let air = (-felt.velocity / self.cruise_speed.max(1e-3)).cap_magnitude(1.0);
        self.air += (air - self.air) * (1.0 - (-dt / WIND_LAG).exp());
        self.petals.advance(dt, felt, &self.air, self.clock);
        for (nth, tendril) in self.tendrils.iter_mut().enumerate() {
            let room = felt.astern.get(nth).copied().flatten();
            tendril.advance(dt, &self.air, room);
        }
    }

    /// Write the pose of every part it moves into `poses`, those of `model`
    /// in part order. The rest it leaves.
    pub fn pose(&self, model: &Model, poses: &mut [Transform]) {
        self.petals.pose(poses);
        for tendril in &self.tendrils {
            tendril.pose(model, -self.air.y, self.clock, poses);
        }
    }
}
