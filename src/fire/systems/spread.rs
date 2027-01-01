//! Fire passing from one body to another.
//!
//! ```text
//!   flammable, and near a fire ─▶ Kindling: its burn points, and its warmth
//!                                    │ a flame close to one of them
//!                                    ▼
//!                       warm enough ─▶ OnFire, from that point
//! ```

use nalgebra::{Isometry3, Point3};
use specs::shred::ResourceId;
use specs::{
    Entities, Entity, Join, LendJoin, Read, ReadStorage, System, SystemData, World, WriteStorage,
};

use crate::components::{ModelInstance, Orientation, Position, RigidBodyComponent};
use crate::fire::components::{Flammable, OnFire};
use crate::fire::flames::Flames;
use crate::fire::{burn_points, Burning, Kindling, Tinder};
use crate::rendering::material::MaterialManager;
use crate::systems::PhysicsResource;
use crate::time::Time;

/// How near a fire's flames a body must be to be looked at at all, m: more than
/// they jump, as its look may stand out from what it collides as, and some have
/// nothing to collide as.
const NEAR: f32 = 3.0;
/// Each body by a fire is looked at once in this many frames.
const TURNS: u32 = 12;

/// Sets alight what is flammable and has been held in another body's flames
/// for long enough.
///
/// Gives at most one body a frame its [`Kindling`], as scattering points over
/// a look is the dear part, and looks at each in its turn.
#[derive(Default)]
pub struct FireSpreadSystem {
    frame: u32,
}

/// Everything [`FireSpreadSystem`] touches.
#[derive(SystemData)]
pub struct SpreadData<'a> {
    entities: Entities<'a>,
    time: Read<'a, Time>,
    materials: Option<Read<'a, MaterialManager>>,
    flammables: ReadStorage<'a, Flammable>,
    models: ReadStorage<'a, ModelInstance>,
    positions: ReadStorage<'a, Position>,
    orientations: ReadStorage<'a, Orientation>,
    physics: Option<Read<'a, PhysicsResource>>,
    bodies: ReadStorage<'a, RigidBodyComponent>,
    burnings: ReadStorage<'a, Burning>,
    kindlings: WriteStorage<'a, Kindling>,
    on_fires: WriteStorage<'a, OnFire>,
}

impl<'a> System<'a> for FireSpreadSystem {
    type SystemData = SpreadData<'a>;

    fn run(&mut self, mut data: Self::SystemData) {
        self.frame = self.frame.wrapping_add(1);
        let burning = (
            &data.burnings,
            &data.positions,
            (&data.orientations).maybe(),
        );
        let flames = Flames::of(
            burning
                .join()
                .map(|(fire, at, turned)| (fire, at.pose(turned))),
        );

        let turn: Vec<(Entity, Isometry3<f32>)> = (
            &data.entities,
            &data.flammables,
            &data.positions,
            (&data.orientations).maybe(),
            !&data.on_fires,
        )
            .join()
            .filter(|(entity, ..)| entity.id().wrapping_add(self.frame) % TURNS == 0)
            .map(|(entity, _, at, turned, _)| (entity, at.pose(turned)))
            .collect();
        let dt = TURNS as f32 * data.time.delta_seconds();
        let mut scattered = false;
        for (entity, pose) in turn {
            let at = Point3::from(pose.translation.vector);
            let reach = data
                .physics
                .as_ref()
                .zip(data.bodies.get(entity))
                .map_or(0.0, |(physics, body)| physics.world.reach(body.0));
            if !flames.may_be_near(&at, reach + NEAR) {
                // Nothing to catch from, and cold by the time there is.
                data.kindlings.remove(entity);
                continue;
            }
            if !data.kindlings.contains(entity) && !std::mem::replace(&mut scattered, true) {
                let Some(model) = data.models.get(entity) else {
                    continue;
                };
                let tinder = Tinder::of(data.materials.as_deref());
                let points = burn_points::over(&model.model, tinder);
                let _ = data.kindlings.insert(entity, Kindling::new(points));
            }
            let Some(kindling) = data.kindlings.get_mut(entity) else {
                continue;
            };
            let flames = flames.within(&at, kindling.reach());
            if let Some(from) = kindling.hold(&flames, &pose, dt) {
                let _ = data.on_fires.insert(entity, OnFire::Caught { from });
            }
        }
    }
}
