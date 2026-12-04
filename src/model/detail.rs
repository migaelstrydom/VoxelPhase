//! Levels of detail: a model made again, coarser, to stand in for it far
//! away.
//!
//! ```text
//!   ModelRecipe ──Model::from_recipe──▶ Model (finest)
//!   (make, deviation,                     └── coarser: [DetailLevel { model, deviation }]
//!    coarsest)                                    one per step down to the recipe's coarsest
//! ```
//!
//! A model is not simplified after it is made: whatever makes it is asked
//! for it again at a coarser [`Detail`], and makes it as it would at that
//! grain (a clay skin cut from a coarser grid, fewer sides round a tube).
//! Only the maker knows its whole recipe (what it paints, appends and
//! splits off after skinning), so only the maker can make a coarser one
//! that is still the same thing. Which level is drawn is the renderer's
//! choice, from how large a level's deviation would look on screen.

use std::sync::Arc;

use super::parts::{Model, ModelPart};
use crate::rendering::vertex::Vertex;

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

/// What makes a model, at any detail from the finest to its coarsest.
///
/// Every level it makes has the same parts as the finest, each with the
/// same number of primitives in the same materials: the renderer draws a
/// level in place of the finest with the same part transforms. A primitive
/// may be empty at a coarse level.
pub trait ModelRecipe {
    /// The coarsest detail it still holds together at: thin walls closed,
    /// small parts still there, nothing that should be solid seen through.
    fn coarsest(&self) -> Detail;

    /// The model made at `detail`.
    fn make(&self, detail: Detail) -> Model;

    /// How far the surface made at `detail` may stray from the finest's, m:
    /// what decides how far away it may stand in for it. Zero at the
    /// finest.
    fn deviation(&self, detail: Detail) -> f32;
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
    /// The model `recipe` makes, with every coarser level down to its
    /// coarsest.
    ///
    /// # Panics
    ///
    /// If a coarser level's parts or primitives do not match the finest's:
    /// the recipe is wrong, and a unit test of it should say so.
    pub fn from_recipe(recipe: &impl ModelRecipe) -> Model {
        let mut finest = recipe.make(Detail::FINEST);
        finest.coarser = recipe
            .coarsest()
            .up_to()
            .skip(1)
            .map(|detail| {
                let model = recipe.make(detail);
                if let Err(mismatch) = finest.matches(&model) {
                    panic!("the model at {detail:?} does not match the finest: {mismatch}");
                }
                DetailLevel {
                    model: Arc::new(model),
                    deviation: recipe.deviation(detail),
                }
            })
            .collect();
        finest
    }

    /// Change every vertex of it, at every level: a change made to the
    /// finest alone would leave its stand-ins as they were.
    pub fn edit_vertices(&mut self, mut edit: impl FnMut(&mut Vertex)) {
        let levels = std::iter::once(&mut self.parts).chain(
            self.coarser
                .iter_mut()
                .map(|level| &mut Arc::make_mut(&mut level.model).parts),
        );
        levels
            .flatten()
            .flat_map(|part| part.primitives.iter_mut())
            .flat_map(|primitive| primitive.vertices.iter_mut())
            .for_each(&mut edit);
    }

    /// Whether `other` has the same parts as this, each with the same
    /// primitives in the same materials; if not, how it differs.
    pub fn matches(&self, other: &Model) -> Result<(), String> {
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
    use crate::model::MeshPrimitive;
    use crate::rendering::material::MaterialId;

    fn corner() -> Vertex {
        Vertex {
            pos: Vector3::zeros(),
            color: Vector4::repeat(1.0),
            tex_coords: Vector2::zeros(),
            normal: Vector3::y(),
            ao: 1.0,
        }
    }

    /// A model of one triangle per `count` in each of `materials`.
    struct Fans {
        materials: Vec<u32>,
        coarsest: u8,
    }

    impl ModelRecipe for Fans {
        fn coarsest(&self) -> Detail {
            Detail::coarsened(self.coarsest)
        }

        fn make(&self, detail: Detail) -> Model {
            let triangles = detail.count(8, 1) as usize;
            let primitives = self
                .materials
                .iter()
                .map(|&material| MeshPrimitive {
                    vertices: vec![corner(); 3],
                    indices: (0..triangles).flat_map(|_| [0, 1, 2]).collect(),
                    material: MaterialId(material),
                })
                .collect();
            Model::flat(vec![ModelPart::new(primitives)])
        }

        fn deviation(&self, detail: Detail) -> f32 {
            0.01 * (detail.factor() - 1.0)
        }
    }

    #[test]
    fn a_recipe_gives_a_level_per_step_down_to_its_coarsest() {
        let model = Model::from_recipe(&Fans {
            materials: vec![0, 1],
            coarsest: 2,
        });
        let triangles = |model: &Model| model.parts[0].primitives[0].indices.len() / 3;
        assert_eq!(triangles(&model), 8);
        let levels: Vec<(usize, f32)> = model
            .coarser
            .iter()
            .map(|level| (triangles(&level.model), level.deviation))
            .collect();
        assert_eq!(levels, vec![(4, 0.01), (2, 0.03)]);
        assert!(model
            .coarser
            .iter()
            .all(|level| level.model.coarser.is_empty()));
    }

    #[test]
    fn an_edit_reaches_every_level() {
        let mut model = Model::from_recipe(&Fans {
            materials: vec![0],
            coarsest: 2,
        });
        model.edit_vertices(|vertex| vertex.pos.y += 1.0);
        let heights = |model: &Model| {
            model.parts[0].primitives[0]
                .vertices
                .iter()
                .all(|vertex| vertex.pos.y == 1.0)
        };
        assert!(heights(&model));
        assert!(model.coarser.iter().all(|level| heights(&level.model)));
    }

    #[test]
    fn a_recipe_made_only_finest_has_no_coarser_levels() {
        let model = Model::from_recipe(&Fans {
            materials: vec![0],
            coarsest: 0,
        });
        assert!(model.coarser.is_empty());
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
        let finest = Fans {
            materials: vec![0, 1],
            coarsest: 0,
        }
        .make(Detail::FINEST);
        let other = Fans {
            materials: vec![0, 2],
            coarsest: 0,
        }
        .make(Detail::FINEST);
        let fewer = Fans {
            materials: vec![0],
            coarsest: 0,
        }
        .make(Detail::FINEST);
        assert!(finest.matches(&finest.clone()).is_ok());
        assert!(finest.matches(&other).is_err());
        assert!(finest.matches(&fewer).is_err());
    }
}
