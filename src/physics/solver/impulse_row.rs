//! One direction in which a pair of bodies push on each other, worked out
//! once a substep so that solving it is a handful of multiplications.
//!
//! A contact's normal, each of its tangents and its spin are all the same
//! thing to the solver: a speed read off the two bodies' velocities, and a
//! change an impulse makes to them.
//!
//! ```text
//!                      ┌─ reads ─▶ speed ──▶ the row's own rule ──▶ impulse ─┐
//!   PairVector ────────┤          (a dot product)                            │
//!   (both velocities) ◀┴────────────── + push × impulse ◀────────────────────┘
//! ```
//!
//! The lever arms, masses, inertias and shock scales are all in `push`. The
//! two bodies' velocities are one [`PairVector`], which the rows of a manifold
//! hand on from one to the next.

use nalgebra::Vector3;

use super::solver_bodies::SolverBody;

/// A linear and an angular part for each of two bodies: the first body's,
/// then the second's. Zeros for a first body that is static geometry.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct PairVector([f32; 12]);

impl PairVector {
    /// From the linear and angular part of each body.
    pub fn new(a: (Vector3<f32>, Vector3<f32>), b: (Vector3<f32>, Vector3<f32>)) -> Self {
        let mut parts = [0.0; 12];
        for (part, value) in parts.chunks_exact_mut(3).zip([a.0, a.1, b.0, b.1]) {
            part.copy_from_slice(value.as_slice());
        }
        Self(parts)
    }

    /// The velocities of two bodies, the first `None` for static geometry.
    pub fn velocities(a: Option<&SolverBody>, b: &SolverBody) -> Self {
        let of = |body: &SolverBody| (body.linear_velocity, body.angular_velocity);
        Self::new(a.map_or_else(Default::default, of), of(b))
    }

    /// The first body's linear and angular part.
    pub fn a(&self) -> (Vector3<f32>, Vector3<f32>) {
        (self.part(0), self.part(1))
    }

    /// The second body's linear and angular part.
    pub fn b(&self) -> (Vector3<f32>, Vector3<f32>) {
        (self.part(2), self.part(3))
    }

    fn part(&self, index: usize) -> Vector3<f32> {
        Vector3::from_column_slice(&self.0[index * 3..index * 3 + 3])
    }

    /// All the products first, then summed four lanes at a time: written so,
    /// it compiles to vector instructions.
    #[inline(always)]
    pub fn dot(&self, other: &Self) -> f32 {
        let mut products = self.0;
        for (product, theirs) in products.iter_mut().zip(&other.0) {
            *product *= theirs;
        }
        let [x0, y0, z0, w0, x1, y1, z1, w1, x2, y2, z2, w2] = products;
        let lanes = [x0 + x1 + x2, y0 + y1 + y2, z0 + z1 + z2, w0 + w1 + w2];
        (lanes[0] + lanes[1]) + (lanes[2] + lanes[3])
    }

    #[inline(always)]
    pub fn add_scaled(&mut self, other: &Self, scale: f32) {
        for (ours, theirs) in self.0.iter_mut().zip(&other.0) {
            *ours += theirs * scale;
        }
    }
}

/// A direction a pair push on each other in, or an axis they turn each other
/// about.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct ImpulseRow {
    /// What the row's speed is made up of: its dot product with the pair's
    /// velocities is how fast the second body moves along the row relative to
    /// the first. An impulse along the row is this many times itself, as an
    /// impulse and a torque on each body.
    pub reads: PairVector,
    /// How a unit impulse along the row changes the pair's velocities.
    pub push: PairVector,
    /// How a unit impulse along the row changes the row's own speed.
    pub inv_mass: f32,
}

impl ImpulseRow {
    pub fn new(reads: PairVector, push: PairVector) -> Self {
        Self {
            reads,
            push,
            inv_mass: reads.dot(&push),
        }
    }

    /// How fast the pair are moving along the row: the second body relative
    /// to the first.
    #[inline(always)]
    pub fn speed(&self, velocities: &PairVector) -> f32 {
        self.reads.dot(velocities)
    }

    /// Apply `impulse` along the row to the second body and its opposite to
    /// the first.
    #[inline(always)]
    pub fn push(&self, velocities: &mut PairVector, impulse: f32) {
        velocities.add_scaled(&self.push, impulse);
    }
}
