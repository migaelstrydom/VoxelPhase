//! Wood that fire cracks as it burns, and nothing else does.
//!
//! ```text
//!   Firewood ──▶ a loose thing of one piece: a crate, a baulk, a barrel
//!      │
//!      ▼
//!   BurnsApart ──▶ BrittleSolid over the blocks of any body: a bridge's beams,
//!                  whose planks only come off them as their joints burn
//! ```

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, UnitQuaternion};
use specs::{Builder, Entity, World};

use crate::app::spawnables::shared::loose_block::{one_part, LooseBlock};
use crate::cleave::{BrittleSolid, CleaveRule};
use crate::collision::ConvexShape;
use crate::fire::components::Flammable;
use crate::fracture::{BreakFace, CarvedBlock, Cuttable};
use crate::model::{Look, PartLooks};
use crate::physics::{BulkShape, ColliderDesc, ColliderHandle, PhysicsWorld};
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;

/// How a block comes apart once burnt through: no blow cracks it, and fire does
/// in a few big pieces, along cuts so steep that they slide off one another.
const CRACKING: CleaveRule = CleaveRule {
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

/// What the pieces of burning blocks are made of and look like.
pub struct BurnsApart<F> {
    /// The material their breaks are drawn in.
    pub inside: MaterialId,
    /// Gives a collider of any shape what the wood is made of.
    pub made_of: F,
}

impl<F> BurnsApart<F>
where
    F: Fn(ColliderDesc) -> ColliderDesc + Send + Sync + 'static,
{
    /// What has fire crack those of `colliders`, drawn as `looks` has them,
    /// that can be cut: one too thin for its length burns whole. They are on a
    /// body already, where they will stay in it.
    pub fn crack(
        self,
        world: &PhysicsWorld,
        looks: &PartLooks,
        colliders: impl IntoIterator<Item = ColliderHandle>,
    ) -> BrittleSolid {
        let blocks = colliders.into_iter().filter_map(|handle| {
            let collider = world.collider(handle)?;
            let block = CarvedBlock {
                hull: collider.shape().solid().to_hull()?,
                frame: *collider.offset(),
                look: looks.get(handle)?.clone(),
            };
            Some((handle, block))
        });
        self.solid(blocks)
    }

    fn solid(
        self,
        blocks: impl IntoIterator<Item = (ColliderHandle, CarvedBlock)>,
    ) -> BrittleSolid {
        let breaks = BreakFace {
            material: self.inside,
            colour: Colour::WHITE.to_vec4(),
            texture_span: BREAK_TEXTURE_SPAN,
        };
        let made_of = self.made_of;
        let blocks = Cuttable::carved(blocks, breaks, move |hull| {
            made_of(ColliderDesc::convex_hull(hull))
        });
        BrittleSolid::new(CRACKING, blocks).keyed_at(KEYED_AGAINST_BLASTS, KEYED_AGAINST_BLOWS)
    }
}

/// A loose wooden thing of one solid piece, to be stood in the world.
pub struct Firewood<F> {
    pub centre: Point3<f32>,
    pub rotation: UnitQuaternion<f32>,
    /// Its shape. Fire cracks a box or a hull that is not too thin to cut, and
    /// burns anything else whole.
    pub shape: ConvexShape,
    pub look: Arc<Look>,
    /// What fluids and blasts see of it whole, if that is not a solid one.
    pub bulk: Option<BulkShape>,
    pub burns: BurnsApart<F>,
}

impl<F> Firewood<F>
where
    F: Fn(ColliderDesc) -> ColliderDesc + Send + Sync + 'static,
{
    pub fn spawn(self, world: &mut World) -> Entity {
        let block = self.shape.to_hull().map(|hull| CarvedBlock {
            hull,
            frame: Isometry3::identity(),
            look: self.look.clone(),
        });
        let mut collider = (self.burns.made_of)(ColliderDesc::convex(self.shape));
        if let Some(bulk) = self.bulk {
            collider = collider.bulk(bulk);
        }
        let (entity, collider) = LooseBlock {
            centre: self.centre,
            rotation: self.rotation,
            collider,
            look: self.look,
        }
        .spawn(world);
        entity
            .with(one_part(collider))
            .with(self.burns.solid(block.map(|block| (collider, block))))
            .with(Flammable)
            .build()
    }
}
