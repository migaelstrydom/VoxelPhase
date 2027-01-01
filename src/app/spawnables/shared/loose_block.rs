//! A thing of one solid piece standing loose in the world, and how one cracks.
//!
//! ```text
//!   LooseBlock ──▶ body + collider + PartLooks + model ──▶ EntityBuilder
//!   Cracking  ──▶ CompoundFracture + BrittleSolid over CarvedPieces, each
//!                 piece keeping its share of the carved faces
//! ```

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, UnitQuaternion, Vector3};
use specs::{Builder, EntityBuilder, World, WorldExt};

use crate::cleave::{BrittleSolid, CleaveRule};
use crate::collision::convex_hull::ConvexHull;
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::fracture::{
    BreakFace, CarvedBlock, CarvedPieces, CompoundFracture, Cuttable, PartGraph,
};
use crate::model::{Look, PartLooks};
use crate::physics::{ColliderDesc, ColliderHandle, RigidBodyDesc};
use crate::systems::PhysicsResource;

/// A block standing loose in the world: one body, one collider, drawn by its
/// look.
pub struct LooseBlock {
    pub centre: Point3<f32>,
    pub rotation: UnitQuaternion<f32>,
    pub collider: ColliderDesc,
    pub look: Arc<Look>,
}

impl LooseBlock {
    /// Its body and collider made, and the entity begun with everything
    /// every block carries; the caller adds what its kind needs and builds.
    pub fn spawn(self, world: &mut World) -> (EntityBuilder<'_>, ColliderHandle) {
        let mut physics = world.write_resource::<PhysicsResource>();
        let body = physics.world.create_body(
            RigidBodyDesc::dynamic()
                .position(self.centre)
                .rotation(self.rotation)
                .linear_damping(0.01)
                .angular_damping(0.005),
        );
        let collider = physics
            .world
            .attach_collider(body, self.collider)
            .expect("a block attaches to its own new body");
        let looks = PartLooks::new([(collider, self.look)]);
        let model = looks
            .drawn(&physics.world, body)
            .expect("a block has something to draw");
        drop(physics);

        let entity = world
            .create_entity()
            .with(Position(self.centre.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation(self.rotation))
            .with(RigidBodyComponent(body))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .with(looks);
        (entity, collider)
    }
}

/// How a block cracks: by `rule`, its pieces cut from its whole `look` and
/// showing `breaks` where they parted, each colliding as `collider` makes it.
pub struct Cracking<F> {
    pub hull: Arc<ConvexHull>,
    pub look: Arc<Look>,
    pub rule: CleaveRule,
    pub breaks: BreakFace,
    pub collider: F,
}

impl<F> Cracking<F>
where
    F: Fn(Arc<ConvexHull>) -> ColliderDesc + Send + Sync + 'static,
{
    /// The block's entity, able to crack.
    pub fn onto<'a>(
        self,
        entity: EntityBuilder<'a>,
        collider: ColliderHandle,
    ) -> EntityBuilder<'a> {
        let (compound, solid) = self.of(collider);
        entity.with(compound).with(solid)
    }

    /// What makes the block of `collider` able to crack: a compound of one
    /// part, which is all a block needs, and how that part cleaves.
    pub fn of(self, collider: ColliderHandle) -> (CompoundFracture, BrittleSolid) {
        let pieces = CarvedPieces::new(
            vec![CarvedBlock {
                hull: self.hull,
                frame: Isometry3::identity(),
                look: self.look,
            }],
            self.breaks,
            self.collider,
        );
        let mut graph = PartGraph::default();
        graph.add_part([collider]);
        let blocks = Cuttable::new(Arc::new(pieces)).with(collider, Vector3::zeros());
        (
            CompoundFracture::new(graph),
            BrittleSolid::new(self.rule, blocks),
        )
    }
}

#[cfg(test)]
pub mod testing {
    //! Dropping a block onto a floor and seeing what is left of it.

    use specs::{Join, World, WorldExt};

    use crate::app::breakage;
    use crate::app::spawnables::Spawnable;
    use crate::components::{ModelInstance, RigidBodyComponent};
    use crate::debug::DebugLines;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::stepping::{SequentialStepper, Stepper};
    use crate::physics::{PhysicsConfig, PhysicsWorld};
    use crate::rendering::material::MaterialId;
    use crate::systems::PhysicsResource;
    use crate::time::Time;

    const FRAME_DT: f32 = 1.0 / 60.0;

    /// What is left of a block dropped onto a floor.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct Landed {
        /// How many pieces it lies in.
        pub pieces: usize,
        /// Whether every one is drawn.
        pub all_drawn: bool,
        /// The fastest any of it rose, m/s, at any frame: how high a
        /// piece was thrown back up.
        pub fastest_rise: f32,
    }

    /// `spawnable`, spawned over a floor at y = 0 and run through the game's
    /// break pipeline for `frames` frames.
    pub fn dropped(spawnable: &dyn Spawnable, frames: usize) -> Landed {
        let mut world = World::new();
        breakage::register(&mut world);
        world.insert(Time::fixed(FRAME_DT));
        let mut config = PhysicsConfig::default();
        config.sleep.enabled = false;
        world.insert(PhysicsResource::new(
            PhysicsWorld::new(config),
            Box::new(SequentialStepper::new(FRAME_DT, 4)),
        ));
        let materials: Vec<MaterialId> = (0..spawnable.material_count() as u32)
            .map(MaterialId)
            .collect();
        spawnable.spawn(&mut world, &materials);

        let geometry = FlatQuadGeometry::new(50.0);
        let mut stepper = SequentialStepper::new(FRAME_DT, 4);
        let mut fastest_rise = 0.0f32;
        for _ in 0..frames {
            {
                let mut physics = world.write_resource::<PhysicsResource>();
                let mut debug = DebugLines::default();
                stepper.step(
                    &mut physics.world,
                    FRAME_DT,
                    &geometry,
                    &[],
                    &[],
                    &mut debug,
                );
            }
            breakage::run(&mut world);
            let physics = world.read_resource::<PhysicsResource>();
            let bodies = world.read_storage::<RigidBodyComponent>();
            for body in bodies.join() {
                if let Some(body) = physics.world.body(body.0) {
                    fastest_rise = fastest_rise.max(body.linear_velocity().y);
                }
            }
        }
        let physics = world.read_resource::<PhysicsResource>();
        let bodies = world.read_storage::<RigidBodyComponent>();
        let models = world.read_storage::<ModelInstance>();
        let mut pieces = 0;
        let mut all_drawn = true;
        for (entity, body) in (&world.entities(), &bodies).join() {
            pieces += physics
                .world
                .body(body.0)
                .map_or(0, |b| b.colliders().len());
            all_drawn &= models.get(entity).is_some_and(|m| {
                m.model
                    .parts()
                    .iter()
                    .flat_map(|part| &part.primitives)
                    .any(|primitive| !primitive.indices.is_empty())
            });
        }
        Landed {
            pieces,
            all_drawn,
            fastest_rise,
        }
    }
}
