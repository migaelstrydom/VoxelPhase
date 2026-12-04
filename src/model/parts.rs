//! Models as flat lists of parts, each a set of mesh primitives under its
//! own transform.

use std::ops::{Deref, DerefMut};

use crate::rendering::material::MaterialId;

use super::detail::DetailLevel;
use super::mesh::Mesh;
use super::transform::Transform;

/// A mesh in a material: what a model's part draws. It reads and works as
/// its mesh.
#[derive(Clone)]
pub struct MeshPrimitive {
    pub mesh: Mesh,
    pub material: MaterialId,
}

impl MeshPrimitive {
    pub fn new(mesh: Mesh, material: MaterialId) -> Self {
        Self { mesh, material }
    }
}

impl Deref for MeshPrimitive {
    type Target = Mesh;

    fn deref(&self) -> &Mesh {
        &self.mesh
    }
}

impl DerefMut for MeshPrimitive {
    fn deref_mut(&mut self) -> &mut Mesh {
        &mut self.mesh
    }
}

/// A part of a model with its own transform and mesh primitives.
#[derive(Clone)]
pub struct ModelPart {
    /// Local transform relative to model origin.
    pub local_transform: Transform,

    /// The mesh primitives making up this part.
    pub primitives: Vec<MeshPrimitive>,
}

impl ModelPart {
    /// Create a new part with default transform.
    pub fn new(primitives: Vec<MeshPrimitive>) -> Self {
        Self {
            local_transform: Transform::default(),
            primitives,
        }
    }
}

/// A complete model composed of multiple parts.
#[derive(Clone)]
pub struct Model {
    /// Flat array of parts.
    pub parts: Vec<ModelPart>,
    /// Coarser stand-ins for it, finest first: empty unless it was made by a
    /// [`super::ModelRecipe`] that can make it coarser.
    pub coarser: Vec<DetailLevel>,
}

impl Model {
    /// Create a model from a list of parts.
    pub fn flat(parts: Vec<ModelPart>) -> Self {
        Self {
            parts,
            coarser: Vec::new(),
        }
    }
}
