//! What something wet leaves where it lands, before it has landed: the
//! kind and size of the mark, laid as a [`Stroke`] once where and how fast
//! it struck are known.

use nalgebra::{Point3, Unit, Vector3};

use super::kind::StainKind;
use super::stroke::Stroke;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Splash {
    pub kind: StainKind,
    /// What a gentle landing of it covers, m.
    pub radius: f32,
    /// How much pulp it leaves at its head, 0..1.
    pub pulp: f32,
}

impl Splash {
    /// Its mark, landing at `point` on ground facing `normal` at `velocity`.
    /// `None` for a normal that has no direction.
    pub fn land(
        &self,
        point: Point3<f32>,
        normal: Vector3<f32>,
        velocity: Vector3<f32>,
        seed: f32,
    ) -> Option<Stroke> {
        let normal = Unit::try_new(normal, 1e-6)?;
        Some(
            Stroke::splat(point, normal, velocity, self.radius, self.kind, seed)
                .with_pulp(self.pulp),
        )
    }
}
