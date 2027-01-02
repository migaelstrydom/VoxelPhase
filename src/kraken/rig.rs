//! The arm's mesh, bent along its centreline. It is sculpted straight up +Y
//! from its root, its suckers on +Z; each vertex keeps its place round the
//! arm wherever the arm goes.

use nalgebra::{Matrix3, Point3, Vector3};
use specs::{Component, DenseVecStorage};

use super::centreline::{tangents, Knot};
use crate::model::MeshPrimitive;

/// How long the arm is, m.
pub const ARM_LENGTH: f32 = 16.0;

/// Its radius at its root and at its tip, m, and how soon it tapers: 1 is
/// evenly.
const ROOT_GIRTH: f32 = 0.75;
const TIP_GIRTH: f32 = 0.025;
const TAPER: f32 = 1.15;

/// Its radius a share of the way from root to tip, m.
pub fn girth_at(along: f32) -> f32 {
    TIP_GIRTH + (ROOT_GIRTH - TIP_GIRTH) * (1.0 - along.clamp(0.0, 1.0)).powf(TAPER)
}

/// The arm's look, straight, for bending.
#[derive(Component, Clone)]
#[storage(DenseVecStorage)]
pub struct ArmRig {
    /// Its mesh as sculpted, a primitive a material.
    rest: Vec<MeshPrimitive>,
}

/// Where a slice across the arm goes: its middle, and the way its x, y and z
/// point, as columns.
#[derive(Clone, Copy)]
struct Slice {
    middle: Point3<f32>,
    turn: Matrix3<f32>,
}

impl ArmRig {
    /// A rig for an arm sculpted as `rest`.
    pub fn new(rest: Vec<MeshPrimitive>) -> Self {
        Self { rest }
    }

    /// Write its meshes, bent along `knots` and measured from `origin`, into
    /// `meshes`.
    pub fn bend(&self, knots: &[Knot], origin: Point3<f32>, meshes: &mut Vec<MeshPrimitive>) {
        if meshes.len() != self.rest.len() {
            meshes.clone_from(&self.rest);
        }
        let slices: Vec<Slice> = knots
            .iter()
            .zip(tangents(knots))
            .map(|(knot, way)| Slice {
                middle: knot.at,
                turn: Matrix3::from_columns(&[way.cross(&knot.inward), way, knot.inward]),
            })
            .collect();
        for (rest, mesh) in self.rest.iter().zip(meshes.iter_mut()) {
            for (from, to) in rest.vertices.iter().zip(mesh.vertices.iter_mut()) {
                let (slice, past) = slice_at(&slices, from.pos.y);
                let across = Vector3::new(from.pos.x, past, from.pos.z);
                to.pos = slice.middle - origin + slice.turn * across;
                to.normal = (slice.turn * from.normal)
                    .try_normalize(1e-6)
                    .unwrap_or_else(Vector3::y);
            }
        }
    }
}

/// The slice `height` m up the straight arm, between the two either side of
/// it, and how far past the arm's end that is, m.
fn slice_at(slices: &[Slice], height: f32) -> (Slice, f32) {
    let on_arm = height.clamp(0.0, ARM_LENGTH);
    let place = on_arm / ARM_LENGTH * (slices.len() - 1) as f32;
    let below = (place as usize).min(slices.len() - 2);
    let (a, b) = (&slices[below], &slices[below + 1]);
    let share = place - below as f32;
    let slice = Slice {
        middle: a.middle + (b.middle - a.middle) * share,
        turn: a.turn + (b.turn - a.turn) * share,
    };
    (slice, height - on_arm)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Mesh;
    use crate::rendering::material::MaterialId;
    use crate::shape::{Shape, Sweep};

    /// Laid along +X with its suckers down, a straight arm is the sculpted
    /// one turned, and not turned inside out.
    #[test]
    fn a_straight_arm_laid_over_keeps_its_shape() {
        let top = Vector3::y() * ARM_LENGTH;
        let rod: Mesh = Sweep::through(vec![(Vector3::zeros(), 0.5), (top, 0.5)]).mesh();
        let rig = ArmRig::new(vec![MeshPrimitive::new(rod.clone(), MaterialId(0))]);
        let knots: Vec<Knot> = (0..9)
            .map(|index| Knot {
                at: Point3::new(index as f32 / 8.0 * ARM_LENGTH, 3.0, 0.0),
                inward: -Vector3::y(),
            })
            .collect();
        let mut bent = Vec::new();
        rig.bend(&knots, Point3::new(0.0, 3.0, 0.0), &mut bent);
        for (from, to) in rod.vertices.iter().zip(&bent[0].vertices) {
            let turned = |v: Vector3<f32>| Vector3::new(v.y, -v.z, -v.x);
            assert!((to.pos - turned(from.pos)).norm() < 1e-3);
            assert!((to.normal - turned(from.normal)).norm() < 1e-3);
        }
    }
}
