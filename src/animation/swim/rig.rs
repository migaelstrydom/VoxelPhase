//! The rig: a swimmer's look, its finest mesh as sculpted, and its stroke.

use std::sync::Arc;

use nalgebra::Isometry3;
use specs::{Component, VecStorage};

use super::stroke::Stroke;
use super::trail::{TrailLine, TrailState, Trails};
use crate::model::{MeshPrimitive, Model};

/// A swimmer's look reshaped by its stroke every frame while it is near
/// enough to be seen moving, and drawn still, at whatever detail its
/// distance asks, while it is not.
#[derive(Clone, Component)]
#[storage(VecStorage)]
pub struct SwimRig {
    /// Its look, every level: what it is drawn as while it is still.
    model: Arc<Model>,
    /// Its finest mesh as sculpted, a primitive a material, in its body's
    /// frame: what the stroke reshapes.
    rest: Vec<MeshPrimitive>,
    /// How it moves.
    stroke: Arc<Stroke>,
    /// Its streamers, if any trail from it.
    trails: Option<Arc<Trails>>,
    /// Where this swimmer's streamers are.
    trailing: TrailState,
}

impl SwimRig {
    /// A rig for `model`, a look of one part, moving by `stroke`.
    pub fn new(model: Arc<Model>, stroke: Arc<Stroke>) -> Self {
        assert_eq!(model.parts().len(), 1, "a swimmer's look is one part");
        let rest = model.parts()[0].primitives.clone();
        Self {
            model,
            rest,
            stroke,
            trails: None,
            trailing: TrailState::default(),
        }
    }

    /// With streamers along `lines` (in its body's frame, root first): the
    /// vertices by each follow it through the water rather than the
    /// stroke.
    pub fn trailing(mut self, lines: Vec<TrailLine>) -> Self {
        self.trails = Some(Arc::new(Trails::bind(lines, &self.rest)));
        self
    }

    /// Carry its streamers `dt` seconds on with its body now at `body`.
    pub fn follow(&mut self, body: &Isometry3<f32>, dt: f32) {
        if let Some(trails) = &self.trails {
            self.trailing.follow(trails, body, dt);
        }
    }

    /// Its look, every level.
    pub fn model(&self) -> &Arc<Model> {
        &self.model
    }

    /// Its meshes at rest.
    pub fn rest_meshes(&self) -> Vec<MeshPrimitive> {
        self.rest.clone()
    }

    /// Write its meshes `phase` radians through a beat at `effort` (0 idle,
    /// 1 a sprint) into `meshes`, which hold its rest meshes or a frame's
    /// shaping of them; its streamers where [`Self::follow`] last carried
    /// them, its body at `body`, or at rest if it never has.
    pub fn shape(
        &self,
        phase: f32,
        effort: f32,
        body: &Isometry3<f32>,
        meshes: &mut Vec<MeshPrimitive>,
    ) {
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
        if let Some(trails) = &self.trails {
            self.trailing.bend(trails, body, effort, &self.rest, meshes);
        }
    }
}
