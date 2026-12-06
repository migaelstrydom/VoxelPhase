//! A skin's coarser stand-ins: the same skin grown again with its vertices
//! further apart, each measured against the finest.
//!
//! ```text
//!   SkinSpec ──grow at vertex_spacing ×1──▶ finest ─────────────┐
//!            ──grow at vertex_spacing ×2──▶ coarser ──measured──┤
//!            ──grow at vertex_spacing ×4──▶ coarser ──measured──┴──▶ SkinLevels
//! ```
//!
//! A skin is its own level maker, not the simplifier's: growing it coarser
//! samples the same nubs and relief more sparsely, which costs a fraction
//! of the finest, where simplifying every plant's unique skin would cost
//! several times it.

use std::sync::Arc;

use nalgebra::Isometry3;
use rayon::prelude::*;

use super::shape::FoliageShape;
use super::skin::{Skin, SkinSpec};
use crate::model::{Look, Mesh, Model, ModelPart};
use crate::rendering::material::MaterialId;
use crate::shape::measure::MeasuredAgainst;

/// The most coarser levels a skin is grown at: by the last, at four times
/// the finest's spacing, a nub is a vertex or two. Any coarser opens holes
/// where faces between lobes are dropped as buried.
const MOST_COARSER: u32 = 2;
/// A coarser level that keeps more than this share of the triangles of the
/// one before is not worth drawing: a lobe's sphere is at its fewest.
const MOST_KEPT: f32 = 0.75;

/// A skin at its finest and its coarser stand-ins, in the clump's frame.
#[derive(Debug, Clone)]
pub struct SkinLevels {
    /// The skin as grown at the spec's spacing.
    pub finest: Skin,
    /// Coarser stand-ins, finest first, each with how far it strays from
    /// the finest, m.
    pub coarser: Vec<(Skin, f32)>,
}

impl SkinSpec {
    /// The skin over `shape`, its nubs placed from `seed`, with coarser
    /// stand-ins grown at twice and four times its spacing, as many
    /// of them as each keep few enough of the triangles of the one before.
    pub fn grow_levels(&self, shape: &FoliageShape, seed: u32) -> SkinLevels {
        let grown: Vec<Skin> = (0..=MOST_COARSER)
            .into_par_iter()
            .map(|level| {
                let spec = SkinSpec {
                    vertex_spacing: self.vertex_spacing * (1 << level) as f32,
                    ..*self
                };
                spec.grow(shape, seed)
            })
            .collect();
        let mut grown = grown.into_iter();
        let finest = grown.next().expect("the finest is always grown");
        let mut kept = Vec::new();
        let mut before = triangles(&finest);
        for skin in grown {
            if triangles(&skin) as f32 > MOST_KEPT * before as f32 {
                break;
            }
            before = triangles(&skin);
            kept.push(skin);
        }
        let against = MeasuredAgainst::new(&mesh(&finest));
        let coarser = kept
            .into_par_iter()
            .map(|skin| {
                let deviation = against.deviation_of(&mesh(&skin));
                (skin, deviation)
            })
            .collect();
        SkinLevels { finest, coarser }
    }
}

impl SkinLevels {
    /// Every level moved by `by`: into a body it rides on at that offset.
    pub fn moved(self, by: &Isometry3<f32>) -> Self {
        Self {
            finest: self.finest.moved(by),
            coarser: self
                .coarser
                .into_iter()
                .map(|(skin, deviation)| (skin.moved(by), deviation))
                .collect(),
        }
    }

    /// The skin as a look in `material`, a level of it for each level.
    pub fn look(self, material: MaterialId) -> Look {
        Look::from_levels(
            vec![self.finest.primitive(material)],
            self.coarser
                .into_iter()
                .map(|(skin, deviation)| (vec![skin.primitive(material)], deviation))
                .collect(),
        )
    }

    /// The skin as a model of its own in `material`, a level of it for each
    /// level, uploaded once and drawn in its entity's frame wherever that
    /// goes.
    pub fn model(self, material: MaterialId) -> Arc<Model> {
        let part = |skin: Skin| vec![ModelPart::new(vec![skin.primitive(material)])];
        Arc::new(Model::from_levels(
            part(self.finest),
            self.coarser
                .into_iter()
                .map(|(skin, deviation)| (part(skin), deviation)),
        ))
    }
}

fn triangles(skin: &Skin) -> usize {
    skin.indices.len() / 3
}

fn mesh(skin: &Skin) -> Mesh {
    Mesh::new(skin.vertices.clone(), skin.indices.clone())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::foliage::shape::ShrubSpec;

    /// Each coarser level has at most three quarters of the triangles of
    /// the one before, and strays further from the finest than the one
    /// before, by about as much as the nubs it loses are deep.
    #[test]
    fn coarser_skins_are_fewer_triangles_and_stray_further() {
        let shape = ShrubSpec::with_radius(0.8).grow(5);
        let spec = SkinSpec::default();
        let levels = spec.grow_levels(&shape, 5);
        assert!(levels.coarser.len() >= 2, "{} levels", levels.coarser.len());
        let mut before = (triangles(&levels.finest), 0.0);
        for (skin, deviation) in &levels.coarser {
            assert!(triangles(skin) as f32 <= MOST_KEPT * before.0 as f32);
            assert!(*deviation > before.1, "{deviation} after {}", before.1);
            before = (triangles(skin), *deviation);
        }
        let relief = spec.nub_depth + spec.roughness + spec.leaf_relief;
        assert!(before.1 < 4.0 * relief, "coarsest strays {}", before.1);
    }
}
