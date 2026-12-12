//! The rig: a swimmer's look, its finest mesh as sculpted, and its stroke.
//! The stroke moves the mesh in its sculpture's frame; its part's
//! transform then places it in the body's, so a look drawn larger swims
//! the same stroke, larger.

use std::sync::Arc;

use nalgebra::{Isometry3, Matrix4, Point3, UnitQuaternion};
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
    /// Its finest mesh as sculpted, a primitive a material, in its
    /// sculpture's frame: what the stroke reshapes.
    rest: Vec<MeshPrimitive>,
    /// The same, placed in its body's frame by its part's transform: what
    /// its streamers bend.
    placed: Vec<MeshPrimitive>,
    /// Its part's transform, from its sculpture's frame to its body's: a
    /// look sculpted at one size and drawn at another.
    placing: Matrix4<f32>,
    /// That transform's turn, for normals.
    turning: UnitQuaternion<f32>,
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
        let part = &model.parts()[0];
        let scale = part.local_transform.scale;
        assert!(
            (scale.max() - scale.min()).abs() < 1e-5,
            "a swimmer is scaled alike every way"
        );
        let rest = part.primitives.clone();
        let placing = part.local_transform.to_matrix();
        let turning = part.local_transform.rotation;
        let mut placed = rest.clone();
        for mesh in &mut placed {
            for vertex in &mut mesh.vertices {
                vertex.pos = placing.transform_point(&Point3::from(vertex.pos)).coords;
                vertex.normal = turning * vertex.normal;
            }
        }
        Self {
            model,
            rest,
            placed,
            placing,
            turning,
            stroke,
            trails: None,
            trailing: TrailState::default(),
        }
    }

    /// With streamers along `lines` (in its sculpture's frame, root first):
    /// the vertices by each follow it through the water rather than the
    /// stroke.
    pub fn trailing(mut self, lines: Vec<TrailLine>) -> Self {
        let placing = self.placing;
        let scale = self.model.parts()[0].local_transform.scale.x;
        let trails = Trails::bind(lines, &self.rest)
            .placed(|p| placing.transform_point(&Point3::from(p)).coords, scale);
        self.trails = Some(Arc::new(trails));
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

    /// Its meshes at rest, in its body's frame.
    pub fn rest_meshes(&self) -> Vec<MeshPrimitive> {
        self.placed.clone()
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
                to.pos = self.placing.transform_point(&Point3::from(pos)).coords;
                to.normal = self.turning * (turn * from.normal);
            }
        }
        if let Some(trails) = &self.trails {
            self.trailing
                .bend(trails, body, effort, &self.placed, meshes);
        }
    }
}
