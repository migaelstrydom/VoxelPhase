//! The rig: a swimmer's finest mesh as sculpted, and its stroke.

use std::sync::Arc;

use specs::{Component, VecStorage};

use super::stroke::Stroke;
use crate::model::MeshPrimitive;

/// A swimmer's look reshaped by its stroke every frame.
#[derive(Component)]
#[storage(VecStorage)]
pub struct SwimRig {
    /// Its finest mesh as sculpted, a primitive a material, in its body's
    /// frame; shared by every swimmer of the kind.
    rest: Arc<Vec<MeshPrimitive>>,
    /// How it moves.
    stroke: Arc<Stroke>,
}

impl SwimRig {
    pub fn new(rest: Arc<Vec<MeshPrimitive>>, stroke: Arc<Stroke>) -> Self {
        Self { rest, stroke }
    }

    /// Its meshes at rest, for the first frame's drawing.
    pub fn rest_meshes(&self) -> Vec<MeshPrimitive> {
        self.rest.to_vec()
    }

    /// Write its meshes `phase` radians through a beat at `effort` (0 idle,
    /// 1 a sprint) into `meshes`, which hold its rest meshes or a frame's
    /// shaping of them.
    pub fn shape(&self, phase: f32, effort: f32, meshes: &mut Vec<MeshPrimitive>) {
        if meshes.len() != self.rest.len() {
            *meshes = self.rest_meshes();
        }
        for (rest, mesh) in self.rest.iter().zip(meshes.iter_mut()) {
            for (from, to) in rest.vertices.iter().zip(mesh.vertices.iter_mut()) {
                let (pos, turn) = self.stroke.moved(from.pos, phase, effort);
                to.pos = pos;
                to.normal = turn * from.normal;
            }
        }
    }
}
