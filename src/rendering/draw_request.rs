//! What a caller hands the renderer to draw: a model placed and posed, and
//! how a mesh is shaded.

use std::sync::Arc;

use ash::vk;
use nalgebra::Matrix4;

use crate::core::error::{EngineError, EngineResult};
use crate::model::{Model, Transform};
use crate::rendering::material::{SurfaceModulation, SurfaceParams};
use crate::rendering::reflection::ProbeOwner;
use crate::resources::textures::{TextureHandle, TextureManager};

/// One model to draw: which, where, posed how, tinted how, and whose.
#[derive(Clone, Copy)]
pub struct ModelDraw<'a> {
    /// The model at its finest; the renderer picks which of its levels of
    /// detail to draw.
    pub model: &'a Arc<Model>,
    /// Where it is: model space to world space.
    pub world_transform: &'a Matrix4<f32>,
    /// How each part is moved from its rest pose, in part order; a part past
    /// the end of the slice (every part, for an empty one) is drawn at rest.
    pub part_transforms: &'a [Transform],
    /// How its materials are tinted, lit from within or faded for this draw.
    pub modulation: SurfaceModulation,
    /// The object it belongs to, across frames. A model with a material that
    /// reflects its surroundings needs one to hold a reflection probe,
    /// centred on `world_transform`'s origin; without one it reflects the
    /// sky.
    pub owner: Option<ProbeOwner>,
}

/// How a draw is shaded, ready to bind: its texture's descriptor set and
/// its surface parameters.
#[derive(Clone, Copy)]
pub struct Shading {
    /// The texture's descriptor set.
    pub(crate) texture_set: vk::DescriptorSet,
    /// Roughness, metallic, emission and the rest, for the surface table.
    pub(crate) surface: SurfaceParams,
}

impl Shading {
    /// `texture` and `surface`, with the texture's descriptor set fetched
    /// from `textures` (and made, the first time it is asked for).
    pub fn of(
        texture: &TextureHandle,
        surface: SurfaceParams,
        textures: &TextureManager,
    ) -> EngineResult<Self> {
        let texture_set = textures
            .get_or_create_descriptor_set(texture)
            .map_err(|e| EngineError::Texture {
                path: None,
                reason: format!("descriptor set creation: {}", e),
            })?;
        Ok(Self {
            texture_set,
            surface,
        })
    }
}
