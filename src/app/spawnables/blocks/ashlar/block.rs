//! An ashlar: a squared block of marble from a fallen temple, dressed as
//! Greek masons dressed them, and overgrown where the garden reached it.
//! Crisp and white against the warm ground, square so it reads as a thing
//! to move, and heavy: it sinks.
//!
//! ```text
//!   AshlarDef ──▶ BevelledBox, its top and marked side split off ──▶ sculpture
//!       │            (one per size; ~44 triangles, detail in texels)
//!       ├──▶ materials: plain, top, marked faces (FaceDressing), the break
//!       ├──▶ body + box collider (ASHLAR)
//!       └──▶ BrittleSolid: cracks in two on a long fall (stone_cleaving),
//!            each half keeping its share of the dressed faces (CarvedPieces)
//! ```

use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World};

use super::dressing::{Face, FaceDressing, MasonMark};
use crate::app::spawnables::blocks::faced::{Cracking, FacedCube, LooseBlock};
use crate::app::spawnables::shared::orientation::Yaw;
use crate::app::spawnables::shared::textures::seed_from_position;
use crate::app::spawnables::stone::stone_cleaving;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::collision::convex_hull::cube_hull;
use crate::core::error::EngineResult;
use crate::fracture::BreakFace;
use crate::physics::ColliderDesc;
use crate::rendering::colour::Colour;
use crate::rendering::material::{MaterialId, SurfaceFinish};
use crate::rendering::pattern;
use crate::rendering::substance::palette::Palette;
use crate::rendering::substance::{self, ColliderSubstance, Substance};
use crate::sculpture::{millimetres, SculptCache, Sculpted, Sculpture, Slot};

/// Honed marble, whiter than the temple's weathered ivory: the crisp
/// register the garden's warm ground is read against. Warm and matte all the
/// same, as the temple's is, or its shaded faces mirror the sky and read as
/// ice; a little sheen on the honed margin, and grey-blue veins dark enough
/// that warm light does not turn the field to concrete.
///
/// Its density is a gameplay value: heavy enough to sink, light enough to
/// be pushed.
pub const ASHLAR: Substance = Substance {
    finish: SurfaceFinish {
        roughness: 0.6,
        metallic: 0.0,
    },
    palette: Palette::from_base_const(Colour::new(0.9, 0.87, 0.81, 1.0), 0.06)
        .with_dark(Colour::new(0.79, 0.75, 0.7, 1.0))
        .with_accent(Colour::new(0.48, 0.5, 0.56, 1.0)),
    ..substance::MARBLE.with_coefficients(0.05, 0.5, 2000.0)
};

/// Texels across one dressed face: the field's furrows and the letter must
/// hold their shape at a few metres.
const FACE_TEXTURE_SIZE: u32 = 512;

/// Texels across the marble a break shows.
const BREAK_TEXTURE_SIZE: u32 = 256;

/// One marble for every ashlar: blocks from one quarry.
const MARBLE_SEED: u32 = 404;

/// How far each arris is cut back, as a share of the half-edge: a crisp
/// edge that still catches a line of light.
const BEVEL_FRACTION: f32 = 0.05;

/// The colour of fresh marble where a block cracks, and how far across a
/// break one repeat of its texture reaches, m.
const FRESH_MARBLE: Colour = Colour::new(1.05, 1.06, 1.08, 1.0);
const BREAK_TEXTURE_SPAN: f32 = 1.0;

/// Slots of the sculpture, in the order of its first three materials; the
/// fourth material is the break's.
const PLAIN: Slot = Slot(0);
const TOP: Slot = Slot(1);
const MARKED: Slot = Slot(2);
const BREAK: usize = 3;
const MATERIAL_COUNT: usize = 4;

/// The marked face, in the block's own frame.
const MARKED_FACE: Vector3<f32> = Vector3::new(0.0, 0.0, 1.0);

#[derive(Deserialize)]
pub struct AshlarDef {
    /// Centre of the block.
    pub pos: (f32, f32, f32),
    /// Edge length, in metres.
    #[serde(default = "AshlarDef::default_size")]
    pub size: f32,
    /// Rotation about `+Y`, in degrees.
    #[serde(default)]
    pub yaw: f32,
    /// The mason's letter on its `+Z` face, a Greek capital; picked from
    /// where it stands when none is named.
    #[serde(default)]
    pub mark: Option<char>,
}

impl AshlarDef {
    pub fn default_size() -> f32 {
        0.8
    }

    fn half_extents(&self) -> Vector3<f32> {
        Vector3::repeat(self.size * 0.5)
    }

    fn mark(&self) -> MasonMark {
        self.mark
            .and_then(MasonMark::of)
            .unwrap_or_else(|| MasonMark::picked(seed_from_position(self.pos, 0)))
    }
}

impl Spawnable for AshlarDef {
    fn validate(&self) -> Result<(), String> {
        if self.size <= 0.0 {
            return Err(format!(
                "an ashlar needs a size above zero, not {}",
                self.size
            ));
        }
        match self.mark {
            Some(letter) if MasonMark::of(letter).is_none() => Err(format!(
                "an ashlar's mark is one of {}, not {letter}",
                MasonMark::letters()
            )),
            _ => Ok(()),
        }
    }

    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let face = |ctx: &mut MaterialCtx, face| {
            ctx.carved(
                &ASHLAR,
                &pattern::HONED_MARBLE,
                MARBLE_SEED,
                FACE_TEXTURE_SIZE,
                &FaceDressing(face),
            )
        };
        Ok(vec![
            face(ctx, Face::Plain)?,
            face(ctx, Face::Top)?,
            face(ctx, Face::Marked(self.mark()))?,
            ctx.patterned(
                &ASHLAR,
                &pattern::HONED_MARBLE,
                MARBLE_SEED,
                BREAK_TEXTURE_SIZE,
            )?,
        ])
    }

    fn sculpt_looks(&self) {
        ashlar_sculpted(self.half_extents());
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let half_extents = self.half_extents();
        let hull = Arc::new(cube_hull(half_extents));
        let look = Arc::new(
            ashlar_sculpted(half_extents)
                .looks(&materials[..BREAK])
                .swap_remove(0),
        );
        let mass = ASHLAR.physics.density * hull.compute_volume();
        let (entity, collider) = LooseBlock {
            centre: Point3::new(self.pos.0, self.pos.1, self.pos.2),
            rotation: Yaw::degrees(self.yaw).rotation(),
            collider: ColliderDesc::box_shape(half_extents).of(&ASHLAR),
            look: look.clone(),
        }
        .spawn(world);
        // Cracked, each half keeps its share of the dressed faces and shows
        // fresh marble where it parted.
        let cracking = Cracking {
            hull,
            look,
            rule: stone_cleaving(mass),
            breaks: BreakFace {
                material: materials[BREAK],
                colour: FRESH_MARBLE.to_vec4(),
                texture_span: BREAK_TEXTURE_SPAN,
            },
            collider: |hull| ColliderDesc::convex_hull(hull).of(&ASHLAR),
        };
        vec![cracking.onto(entity, collider).build()]
    }
}

/// The block [`sculpture`] makes, sculpted once a run for each size.
fn ashlar_sculpted(half_extents: Vector3<f32>) -> Arc<Sculpted> {
    static SCULPTED: LazyLock<SculptCache<[i32; 3]>> = LazyLock::new(SculptCache::new);
    let key = half_extents.map(millimetres).into();
    SCULPTED.get(key, || sculpture(half_extents))
}

/// The block about its centre: its top and its `+Z` face split off for
/// their own dressing.
fn sculpture(half_extents: Vector3<f32>) -> Sculpture {
    FacedCube {
        half: half_extents.x,
        bevel: BEVEL_FRACTION,
        rest: PLAIN,
        faces: vec![(Vector3::y(), TOP), (MARKED_FACE, MARKED)],
    }
    .sculpture()
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    let half = AshlarDef::default_size() * 0.5;
    vec![("ashlar", sculpture(Vector3::repeat(half)))]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::spawnables::blocks::faced::testing::dropped;

    fn ashlar(drop: f32) -> AshlarDef {
        AshlarDef {
            pos: (0.0, 0.4 + drop, 0.0),
            size: 0.8,
            yaw: 0.0,
            mark: None,
        }
    }

    /// Tipped off something low, it is knocked about whole.
    #[test]
    fn a_short_drop_leaves_an_ashlar_whole() {
        assert_eq!(dropped(&ashlar(0.4), 120).0, 1);
    }

    /// From a height it cracks in two, each half drawn with its share of the
    /// dressed faces.
    #[test]
    fn a_long_fall_cracks_an_ashlar_in_two() {
        let (pieces, all_drawn) = dropped(&ashlar(4.0), 150);
        assert_eq!(pieces, 2, "a fallen ashlar should lie in two pieces");
        assert!(all_drawn, "a piece of the ashlar has no drawing");
    }

    /// The dressing is the detail; the block itself is a box with its edges
    /// cut back, cheap enough that a garden can be strewn with them.
    #[test]
    fn an_ashlar_is_a_handful_of_triangles() {
        let sculpted = sculpture(Vector3::repeat(0.4)).sculpt();
        let triangles: usize = sculpted
            .meshes_at(0)
            .map(|(_, _, mesh)| mesh.indices.len() / 3)
            .sum();
        assert!(triangles <= 64, "{triangles} triangles");
    }

    /// Each dressed face gets its own material: the top, the marked side,
    /// and the rest.
    #[test]
    fn its_top_and_marked_side_are_split_off() {
        let sculpted = sculpture(Vector3::repeat(0.4)).sculpt();
        let slots: Vec<Slot> = sculpted.meshes_at(0).map(|(_, slot, _)| slot).collect();
        for slot in [PLAIN, TOP, MARKED] {
            assert!(slots.contains(&slot), "{slot:?} has no mesh");
        }
    }

    /// It sinks.
    #[test]
    fn an_ashlar_is_denser_than_water() {
        assert!(ASHLAR.physics.density > 1000.0);
    }

    #[test]
    fn an_unknown_mark_is_a_load_error() {
        let def = |mark| AshlarDef {
            pos: (0.0, 0.0, 0.0),
            size: 0.8,
            yaw: 0.0,
            mark,
        };
        assert!(def(Some('Δ')).validate().is_ok());
        assert!(def(Some('D')).validate().is_err());
        assert!(def(None).validate().is_ok());
    }
}
