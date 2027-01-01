//! A loose wooden box of one solid piece: crate, baulk or plank. Nothing breaks
//! it but fire, which cracks it as it burns and takes the pieces.

use std::sync::Arc;

use nalgebra::{Point3, UnitQuaternion, Vector3};
use specs::{Builder, Entity, World};

use crate::app::spawnables::shared::loose_block::{Cracking, LooseBlock};
use crate::cleave::CleaveRule;
use crate::collision::convex_hull::cube_hull;
use crate::fire::components::Flammable;
use crate::fracture::BreakFace;
use crate::model::Look;
use crate::physics::{BulkShape, ColliderDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;

/// How it comes apart once burnt through: no blow cracks it, and fire does in
/// a few big pieces, along cuts so steep that they slide off one another.
const BURNS_APART: CleaveRule = CleaveRule {
    threshold: f32::INFINITY,
    pieces: 5,
    tilt: 42.0,
    min_volume: 0.002,
};

/// What holds its pieces to each other until they burn through: a blast past
/// this, N·s/m², or a blow past this, N·s, scatters them sooner.
const KEYED_AGAINST_BLASTS: f32 = 6.0;
const KEYED_AGAINST_BLOWS: f32 = 30.0;

/// How far across a break one repeat of its texture reaches, m.
const BREAK_TEXTURE_SPAN: f32 = 1.0;

/// A wooden box to be stood in the world.
pub struct Firewood<F> {
    pub centre: Point3<f32>,
    pub rotation: UnitQuaternion<f32>,
    pub half_extents: Vector3<f32>,
    pub look: Arc<Look>,
    /// The material its breaks are drawn in.
    pub inside: MaterialId,
    /// What fluids and blasts see of it whole, if that is not a solid box.
    pub bulk: Option<BulkShape>,
    /// Gives a collider of any shape what the thing is made of.
    pub made_of: F,
}

impl<F> Firewood<F>
where
    F: Fn(ColliderDesc) -> ColliderDesc + Send + Sync + 'static,
{
    pub fn spawn(self, world: &mut World) -> Entity {
        let made_of = self.made_of;
        let mut collider = made_of(ColliderDesc::box_shape(self.half_extents));
        if let Some(bulk) = self.bulk {
            collider = collider.bulk(bulk);
        }
        let (entity, collider) = LooseBlock {
            centre: self.centre,
            rotation: self.rotation,
            collider,
            look: self.look.clone(),
        }
        .spawn(world);
        let (compound, solid) = Cracking {
            hull: Arc::new(cube_hull(self.half_extents)),
            look: self.look,
            rule: BURNS_APART,
            breaks: BreakFace {
                material: self.inside,
                colour: Colour::WHITE.to_vec4(),
                texture_span: BREAK_TEXTURE_SPAN,
            },
            collider: move |hull| made_of(ColliderDesc::convex_hull(hull)),
        }
        .of(collider);
        entity
            .with(compound)
            .with(solid.keyed_at(KEYED_AGAINST_BLASTS, KEYED_AGAINST_BLOWS))
            .with(Flammable)
            .build()
    }
}
