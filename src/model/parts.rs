//! Models as flat lists of parts, each a set of mesh primitives under its
//! own transform.

use std::ops::{Deref, DerefMut};
use std::sync::Arc;

use nalgebra::Vector3;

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

/// A whole model: its parts, each under its own transform, and coarser
/// stand-ins for it.
///
/// Made with every level of detail by a sculpture or a recipe
/// ([`Model::from_levels`], [`Model::from_recipe`]), or with none by
/// something that makes it at runtime and says so ([`Model::single_level`]).
/// Nothing edits a model once it is made: what changes one changes every
/// level alike ([`Model::with_materials`], [`Model::scaled`]).
#[derive(Clone)]
pub struct Model {
    pub(super) parts: Vec<ModelPart>,
    /// Coarser stand-ins for it, finest first: empty for a single-level
    /// model.
    pub(super) coarser: Vec<DetailLevel>,
}

impl Model {
    /// A model with no coarser levels: for what is made at runtime (a cut
    /// piece, a shard, a skin of leaves), never for a sculpted look.
    pub fn single_level(parts: Vec<ModelPart>) -> Self {
        Self {
            parts,
            coarser: Vec::new(),
        }
    }

    /// `finest`, with coarser stand-ins for it, finest first, each with how
    /// far its surface may stray from the finest's, m.
    ///
    /// # Panics
    ///
    /// If a coarser level's parts or primitives do not match the finest's:
    /// whatever made the levels is wrong, and a unit test of it should say
    /// so.
    pub fn from_levels(
        finest: Vec<ModelPart>,
        coarser: impl IntoIterator<Item = (Vec<ModelPart>, f32)>,
    ) -> Self {
        let mut model = Self::single_level(finest);
        for (index, (parts, deviation)) in coarser.into_iter().enumerate() {
            let level = Self::single_level(parts);
            if let Err(mismatch) = model.matches(&level) {
                panic!("coarser level {index} does not match the finest: {mismatch}");
            }
            model.coarser.push(DetailLevel {
                model: Arc::new(level),
                deviation,
            });
        }
        model
    }

    /// Its parts, at its finest.
    pub fn parts(&self) -> &[ModelPart] {
        &self.parts
    }

    /// Its coarser stand-ins, finest first.
    pub fn coarser(&self) -> &[DetailLevel] {
        &self.coarser
    }

    /// The same model, every level of it, with each primitive's material
    /// replaced by what `material` gives for it.
    pub fn with_materials(&self, material: impl Fn(MaterialId) -> MaterialId) -> Self {
        self.each_level(|mut model| {
            for primitive in model.parts.iter_mut().flat_map(|part| &mut part.primitives) {
                primitive.material = material(primitive.material);
            }
            (model, 1.0)
        })
    }

    /// The same model, every level of it, `scale` times as big about its
    /// origin. Its levels stray by as much more.
    pub fn scaled(&self, scale: f32) -> Self {
        self.each_level(|mut model| {
            let meshes = model.parts.iter_mut().flat_map(|part| &mut part.primitives);
            for vertex in meshes.flat_map(|mesh| &mut mesh.vertices) {
                vertex.pos *= scale;
            }
            (model, scale)
        })
    }

    /// The same model, every level of it, moved `by` in its own frame.
    pub fn translated(&self, by: Vector3<f32>) -> Self {
        self.each_level(|mut model| {
            let meshes = model.parts.iter_mut().flat_map(|part| &mut part.primitives);
            for vertex in meshes.flat_map(|mesh| &mut mesh.vertices) {
                vertex.pos += by;
            }
            (model, 1.0)
        })
    }

    /// The same model, every level of it, with nothing drawn of the parts
    /// at `parts`: what is left of a creature whose shell broke off.
    pub fn without(&self, parts: &[usize]) -> Self {
        self.each_level(|mut model| {
            for &part in parts {
                if let Some(part) = model.parts.get_mut(part) {
                    part.primitives.clear();
                }
            }
            (model, 1.0)
        })
    }

    /// The model with `change` made to each level apart, each level's
    /// deviation multiplied by what it gives.
    fn each_level(&self, change: impl Fn(Model) -> (Model, f32)) -> Self {
        let (mut model, _) = change(Self::single_level(self.parts.clone()));
        model.coarser = self
            .coarser
            .iter()
            .map(|level| {
                let (changed, stretch) = change((*level.model).clone());
                DetailLevel {
                    model: Arc::new(changed),
                    deviation: level.deviation * stretch,
                }
            })
            .collect();
        model
    }
}
