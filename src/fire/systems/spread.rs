//! Fire passing from one body to another.
//!
//! ```text
//!   flammable, and near a fire ─▶ Kindling: its burn points, and its warmth
//!                                    │ a flame close to one of them
//!                                    ▼
//!                       warm enough ─▶ OnFire, from that point
//! ```
//!
//! What water has put out of a burning body, or kept the fire off, is kindling
//! again, for that body's own flames too.

use nalgebra::{Isometry3, Point3};
use specs::shred::ResourceId;
use specs::{
    Entities, Entity, Join, LendJoin, Read, ReadStorage, System, SystemData, World, Write,
    WriteStorage,
};

use crate::components::{Orientation, Position, RigidBodyComponent};
use crate::fire::components::{Flammable, OnFire};
use crate::fire::flames::{Flame, Flames};
use crate::fire::kindling::Held;
use crate::fire::{steam, Burning, Kindling};
use crate::particles::ParticlePool;
use crate::systems::PhysicsResource;
use crate::time::Time;

use super::fuel::Fuel;

/// How near a fire's flames a body must be to be looked at at all, m: more than
/// they jump, as its look may stand out from what it collides as, and some have
/// nothing to collide as.
const NEAR: f32 = 3.0;
/// Each body by a fire is looked at once in this many frames.
const TURNS: u32 = 12;

/// Sets alight what is flammable and has been held in flames for long enough:
/// a body not yet alight in another's, and what water has left of a fire in
/// any. Dries first what of them is wet, which steams as it does.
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
    fuel: Fuel<'a>,
    flammables: ReadStorage<'a, Flammable>,
    positions: ReadStorage<'a, Position>,
    orientations: ReadStorage<'a, Orientation>,
    physics: Option<Read<'a, PhysicsResource>>,
    bodies: ReadStorage<'a, RigidBodyComponent>,
    burnings: WriteStorage<'a, Burning>,
    kindlings: WriteStorage<'a, Kindling>,
    on_fires: WriteStorage<'a, OnFire>,
    particles: Option<Write<'a, ParticlePool>>,
}

impl<'a> System<'a> for FireSpreadSystem {
    type SystemData = SpreadData<'a>;

    fn run(&mut self, mut data: Self::SystemData) {
        self.frame = self.frame.wrapping_add(1);
        let dt = TURNS as f32 * data.time.delta_seconds();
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
        // What the flames do to bodies that have a fire already waits until all
        // the flames have been looked at, as those are read off the same fires.
        let mut on_burning: Vec<(Entity, Vec<Flame>)> = Vec::new();
        let mut came: Vec<(Entity, Held)> = Vec::new();
        let mut scattered = false;
        for (entity, pose) in data.in_turn(self.frame) {
            let at = Point3::from(pose.translation.vector);
            if let Some(fire) = data.burnings.get(entity) {
                if fire.leaves_some() {
                    on_burning.push((entity, flames.within(&at, fire.reach())));
                }
                continue;
            }
            if data.on_fires.contains(entity) {
                continue;
            }
            if !flames.may_be_near(&at, data.reach(entity) + NEAR) {
                // Nothing to catch from, and cold by the time there is.
                data.kindlings.remove(entity);
                continue;
            }
            if !data.kindlings.contains(entity) && !std::mem::replace(&mut scattered, true) {
                if let Some(kindling) = data.fuel.of(entity, &pose) {
                    let _ = data.kindlings.insert(entity, kindling);
                }
            }
            if let Some(kindling) = data.kindlings.get_mut(entity) {
                let flames = flames.within(&at, kindling.reach());
                came.push((entity, kindling.hold(&flames, &pose, dt, |_| true)));
            }
        }
        for (entity, flames) in on_burning {
            if let Some(fire) = data.burnings.get_mut(entity) {
                came.push((entity, fire.hold(&flames, dt)));
            }
        }

        data.settle(came, dt);
    }
}

impl SpreadData<'_> {
    /// The bodies whose turn it is in `frame`, each with where it stands.
    fn in_turn(&self, frame: u32) -> Vec<(Entity, Isometry3<f32>)> {
        let flammable = (
            &self.entities,
            &self.flammables,
            &self.positions,
            (&self.orientations).maybe(),
        );
        flammable
            .join()
            .filter(|(entity, ..)| entity.id().wrapping_add(frame) % TURNS == 0)
            .map(|(entity, _, at, turned)| (entity, at.pose(turned)))
            .collect()
    }

    /// How far `entity` reaches from its origin, as it collides, m.
    fn reach(&self, entity: Entity) -> f32 {
        let body = self.physics.as_ref().zip(self.bodies.get(entity));
        body.map_or(0.0, |(physics, body)| physics.world.reach(body.0))
    }

    /// Lets the steam go from what has stood in flames for `dt`, and sets
    /// alight what has caught.
    fn settle(&mut self, came: Vec<(Entity, Held)>, dt: f32) {
        let mut rng = rand::thread_rng();
        for (entity, held) in came {
            if let Some(pool) = &mut self.particles {
                steam::dry(&held.steaming, dt, pool, &mut rng);
            }
            if let Some(from) = held.caught {
                let _ = self.on_fires.insert(entity, OnFire::Caught { from });
            }
        }
    }
}
