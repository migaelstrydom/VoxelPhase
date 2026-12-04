//! Levels of detail: a model made again, coarser, to stand in for it far
//! away.
//!
//! ```text
//!   Model (finest) └── coarser: [DetailLevel { model, deviation }]
//!                       one per step down to its coarsest, made by a
//!                       sculpture (`crate::sculpture`)
//! ```
//!
//! A model is not simplified after it is made: its sculpture makes it
//! again at a coarser [`Detail`], as it would at that grain (a clay skin
//! cut from a coarser grid, fewer sides round a tube). Which level is drawn is the renderer's
//! choice, from how large a level's deviation would look on screen.

use std::sync::Arc;

use super::parts::{Model, ModelPart};

/// How coarsely a model is made: [`Detail::FINEST`], and each step coarser
/// doubles its grain.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Detail(u8);

impl Detail {
    /// As the model is authored.
    pub const FINEST: Self = Self(0);

    /// `steps` coarser than the finest.
    pub const fn coarsened(steps: u8) -> Self {
        Self(steps)
    }

    /// Steps coarser than the finest.
    pub fn steps(self) -> u8 {
        self.0
    }

    /// The next coarser detail.
    pub fn coarser(self) -> Self {
        Self(self.0 + 1)
    }

    /// Every detail from the finest to `self`, finest first.
    pub fn up_to(self) -> impl Iterator<Item = Detail> {
        (0..=self.0).map(Self)
    }

    /// How many times coarser than the finest: 2 to the power of the steps.
    pub fn factor(self) -> f32 {
        (1u32 << self.0) as f32
    }

    /// A length the finest is made at (a grid's spacing, a step along a
    /// curve), at this detail.
    pub fn grain(self, finest: f32) -> f32 {
        finest * self.factor()
    }

    /// A count the finest is made with (sides round a tube, stations round
    /// a ring), at this detail: halved each step, never below `least`.
    pub fn count(self, finest: u32, least: u32) -> u32 {
        (finest >> self.0).max(least.min(finest))
    }
}

/// A coarser stand-in for a model.
#[derive(Clone)]
pub struct DetailLevel {
    /// The model made at a coarser detail. Its own `coarser` is empty.
    pub model: Arc<Model>,
    /// How far its surface may stray from the finest's, m, in model space.
    pub deviation: f32,
}

impl Model {
    /// Whether `other` has the same parts as this, each with the same
    /// primitives in the same materials; if not, how it differs.
    pub(super) fn matches(&self, other: &Model) -> Result<(), String> {
        if self.parts.len() != other.parts.len() {
            return Err(format!(
                "{} parts against {}",
                other.parts.len(),
                self.parts.len()
            ));
        }
        for (index, (mine, theirs)) in self.parts.iter().zip(&other.parts).enumerate() {
            let materials = |part: &ModelPart| {
                part.primitives
                    .iter()
                    .map(|primitive| primitive.material)
                    .collect::<Vec<_>>()
            };
            if materials(mine) != materials(theirs) {
                return Err(format!(
                    "part {index} has primitives in {:?} against {:?}",
                    materials(theirs),
                    materials(mine)
                ));
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Vector2, Vector3, Vector4};

    use super::*;
    use crate::model::Mesh;
    use crate::model::MeshPrimitive;
    use crate::rendering::material::MaterialId;
    use crate::rendering::vertex::Vertex;

    fn corner() -> Vertex {
        Vertex {
            pos: Vector3::zeros(),
            color: Vector4::repeat(1.0),
            tex_coords: Vector2::zeros(),
            normal: Vector3::y(),
            ao: 1.0,
        }
    }

    /// A model of one triangle in each of `materials`.
    fn fans(materials: &[u32]) -> Model {
        let primitives = materials
            .iter()
            .map(|&material| {
                MeshPrimitive::new(
                    Mesh::new(vec![corner(); 3], vec![0, 1, 2]),
                    MaterialId(material),
                )
            })
            .collect();
        Model::single_level(vec![ModelPart::new(primitives)])
    }

    #[test]
    fn counts_halve_each_step_but_never_below_their_least() {
        let detail = |steps| Detail::coarsened(steps);
        assert_eq!(detail(0).count(12, 6), 12);
        assert_eq!(detail(1).count(12, 6), 6);
        assert_eq!(detail(2).count(12, 6), 6);
        assert_eq!(detail(2).grain(0.005), 0.02);
    }

    #[test]
    fn a_level_with_other_primitives_does_not_match() {
        let finest = fans(&[0, 1]);
        let other = fans(&[0, 2]);
        let fewer = fans(&[0]);
        assert!(finest.matches(&finest.clone()).is_ok());
        assert!(finest.matches(&other).is_err());
        assert!(finest.matches(&fewer).is_err());
    }
}
