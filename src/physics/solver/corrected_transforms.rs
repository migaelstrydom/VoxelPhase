//! Where position correction has moved bodies to so far.

use generational_arena::{Arena, Index};
use nalgebra::{Point3, UnitQuaternion};

use crate::physics::body::RigidBody;

use super::body_slots::BodySlots;

/// A body's transform while it is being corrected.
///
/// It changes with every correction (true Gauss-Seidel), so later ones within
/// the same iteration see the corrected geometry.
#[derive(Debug, Clone, Copy)]
pub(crate) struct CorrectedTransform {
    pub position: Point3<f32>,
    pub rotation: UnitQuaternion<f32>,
}

/// The corrected transforms of every body a correction reads or moves.
#[derive(Debug, Default)]
pub(crate) struct CorrectedTransforms {
    slots: BodySlots,
    transforms: Vec<CorrectedTransform>,
}

impl CorrectedTransforms {
    /// The slot of `body`, which is `index` in the arena, starting from where
    /// it is on first use.
    pub fn gather(&mut self, index: Index, body: &RigidBody) -> usize {
        self.slots.get(index).unwrap_or_else(|| {
            self.transforms.push(CorrectedTransform {
                position: body.position(),
                rotation: body.rotation(),
            });
            self.slots.add(index)
        })
    }

    pub fn at(&self, slot: usize) -> &CorrectedTransform {
        &self.transforms[slot]
    }

    pub fn at_mut(&mut self, slot: usize) -> &mut CorrectedTransform {
        &mut self.transforms[slot]
    }

    /// The transform of a body gathered before.
    pub fn get_mut(&mut self, index: Index) -> Option<&mut CorrectedTransform> {
        self.slots.get(index).map(|slot| &mut self.transforms[slot])
    }

    /// Move the bodies to where they were corrected to.
    pub fn write_back(&self, bodies: &mut Arena<RigidBody>) {
        for (index, transform) in self.slots.handles().iter().zip(&self.transforms) {
            if let Some(body) = bodies.get_mut(*index).filter(|body| !body.is_static()) {
                body.set_position(transform.position);
                body.set_rotation(transform.rotation);
            }
        }
    }
}
