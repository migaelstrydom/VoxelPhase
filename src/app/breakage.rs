//! The break pipeline on its own, for tools and tests that step a world by
//! hand: the systems that crack, cleave, split and draw breakable bodies, in
//! the order the dispatcher runs them.
//!
//! ```text
//!   GlassCrackSystem ──┐
//!   BubbleBurstSystem ─┤
//!   SolidCleaveSystem ─┴▶ FractureSystem ──▶ SheetShareSystem ─┐
//!                                           SolidShareSystem  │
//!                                           AnchorShareSystem ├▶ PartDrawSystem
//!                                           PlantShareSystem  │
//!                                           PlumbingShareSystem │
//!                                           BubbleShareSystem │
//!                                           HeldTilesSystem ────┘
//! ```

use crate::burst::Burstable;
use specs::{RunNow, World, WorldExt};

use crate::cleave::{BrittleSolid, SolidCleaveSystem, SolidShareSystem};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, TerrainAnchored, Velocity,
};
use crate::debug::DebugLog;
use crate::flinders::Flinder;
use crate::foliage::Foliage;
use crate::fracture::{CompoundFracture, Debris, DebrisBudget, FractureSystem, PieceSplits};
use crate::glass::{
    BrittleSheet, BubbleBurstSystem, BubbleShareSystem, GlassBubbles, GlassCrackSystem,
    SheetShareSystem,
};
use crate::held::{HeldTiles, HeldTilesSystem};
use crate::model::PartLooks;
use crate::particles::ParticleEmitter;
use crate::physics::PhysicsImpulseQueue;
use crate::plants::{PlantPiece, PlantShareSystem};
use crate::pump::{Plumbing, PlumbingShareSystem, WaterPump};
use crate::systems::{AnchorShareSystem, PartDrawSystem};

/// Register what the break pipeline reads and writes, for a world built by
/// hand rather than by `WorldBuilder`.
pub fn register(world: &mut World) {
    world.register::<Position>();
    world.register::<Velocity>();
    world.register::<Orientation>();
    world.register::<RigidBodyComponent>();
    world.register::<ModelInstance>();
    world.register::<Renderable>();
    world.register::<PartLooks>();
    world.register::<CompoundFracture>();
    world.register::<BrittleSheet>();
    world.register::<BrittleSolid>();
    world.register::<GlassBubbles>();
    world.register::<Debris>();
    world.register::<Flinder>();
    world.register::<ParticleEmitter>();
    world.register::<Burstable>();
    world.register::<TerrainAnchored>();
    world.register::<HeldTiles>();
    world.register::<PlantPiece>();
    world.register::<Foliage>();
    world.register::<Plumbing>();
    world.register::<WaterPump>();
    if !world.has_value::<DebrisBudget>() {
        world.insert(DebrisBudget::default());
    }
    world.insert(PieceSplits::default());
    world.insert(PhysicsImpulseQueue::default());
    world.insert(DebugLog::default());
}

/// One frame of the break pipeline, after the physics step.
pub fn run(world: &mut World) {
    GlassCrackSystem.run_now(world);
    BubbleBurstSystem.run_now(world);
    SolidCleaveSystem.run_now(world);
    FractureSystem.run_now(world);
    BubbleShareSystem.run_now(world);
    SheetShareSystem.run_now(world);
    SolidShareSystem.run_now(world);
    AnchorShareSystem.run_now(world);
    PlantShareSystem.run_now(world);
    PlumbingShareSystem.run_now(world);
    HeldTilesSystem.run_now(world);
    PartDrawSystem.run_now(world);
    world.maintain();
}
