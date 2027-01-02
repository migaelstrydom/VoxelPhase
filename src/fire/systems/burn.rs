//! A fire's life: begun, aged, and over.

use nalgebra::{Isometry3, Point3};
use specs::shred::ResourceId;
use specs::{
    Entities, Entity, Join, LendJoin, Read, ReadStorage, System, SystemData, World, Write,
    WriteStorage,
};

use crate::components::{Orientation, Position, RigidBodyComponent};
use crate::fire::components::{FireSeat, OnFire};
use crate::fire::{Burning, Kindling};
use crate::systems::PhysicsResource;
use crate::time::Time;

use super::fuel::Fuel;

/// The most fires begun in one frame. What a blast lights catches over a
/// second or more, so the last of them being a few frames late goes unseen.
const BEGUN_A_FRAME: usize = 2;

/// Gives every `OnFire` its [`Burning`] (over its entity's look, or in its
/// seat), ages each, and removes from the world what has burnt up.
///
/// A tended fire whose `OnFire` is taken away is put out, as a brazier's is
/// when it is knocked over. One that consumes its body loses its `OnFire` when
/// water has put the last of it out, and keeps its `Burning`, which is what the
/// body is charred by and what burns on if it is lit again.
pub struct BurnSystem;

/// Everything [`BurnSystem`] touches.
#[derive(SystemData)]
pub struct BurnData<'a> {
    entities: Entities<'a>,
    time: Read<'a, Time>,
    fuel: Fuel<'a>,
    physics: Option<Write<'a, PhysicsResource>>,
    bodies: ReadStorage<'a, RigidBodyComponent>,
    positions: ReadStorage<'a, Position>,
    orientations: ReadStorage<'a, Orientation>,
    seats: ReadStorage<'a, FireSeat>,
    kindlings: WriteStorage<'a, Kindling>,
    on_fires: WriteStorage<'a, OnFire>,
    burnings: WriteStorage<'a, Burning>,
}

impl<'a> System<'a> for BurnSystem {
    type SystemData = BurnData<'a>;

    fn run(&mut self, mut data: Self::SystemData) {
        data.begin();
        data.begin_again();
        data.age();
        data.end();
    }
}

impl BurnData<'_> {
    /// Gives fires that have none yet their [`Burning`].
    fn begin(&mut self) {
        let lit: Vec<(Entity, OnFire, Isometry3<f32>)> = (
            &self.entities,
            &self.on_fires,
            &self.positions,
            (&self.orientations).maybe(),
            !&self.burnings,
        )
            .join()
            .take(BEGUN_A_FRAME)
            .map(|(entity, fire, at, turned, _)| (entity, *fire, at.pose(turned)))
            .collect();
        for (entity, fire, pose) in lit {
            let burning = match fire {
                OnFire::Tended => self.seats.get(entity).map(Burning::tended),
                OnFire::Caught { from } => self.caught(entity, from, &pose),
            };
            match burning {
                Some(burning) => {
                    let _ = self.burnings.insert(entity, burning);
                }
                // Nothing of it can burn, or it is wet.
                None => {
                    self.on_fires.remove(entity);
                }
            }
        }
    }

    /// The fire on `entity`, standing at `pose`, that reached it from `from`.
    /// What is too wet to catch stays as wet as it was.
    fn caught(
        &mut self,
        entity: Entity,
        from: Point3<f32>,
        pose: &Isometry3<f32>,
    ) -> Option<Burning> {
        let kindling = self.kindlings.remove(entity);
        let kindling = kindling.or_else(|| self.fuel.of(entity, pose))?;
        match Burning::caught(kindling, from, pose) {
            Ok(burning) => Some(burning),
            Err(kindling) => {
                let _ = self.kindlings.insert(entity, kindling);
                None
            }
        }
    }

    /// Lights again what has gone out and been set alight since.
    fn begin_again(&mut self) {
        for (fire, on_fire) in (&mut self.burnings, &self.on_fires).join() {
            if let OnFire::Caught { from } = on_fire {
                if fire.is_out() {
                    fire.light(*from);
                }
            }
        }
    }

    fn age(&mut self) {
        let dt = self.time.delta_seconds();
        let burning = (
            &mut self.burnings,
            &self.positions,
            (&self.orientations).maybe(),
        );
        for (fire, at, turned) in burning.join() {
            fire.advance(dt, at.pose(turned));
        }
    }

    /// Settles what has become of each fire: put out, or its body burnt up.
    fn end(&mut self) {
        let unfed: Vec<Entity> = (&self.entities, &self.burnings, !&self.on_fires)
            .join()
            .filter(|(_, fire, _)| fire.is_tended())
            .map(|(entity, ..)| entity)
            .collect();
        for entity in unfed {
            self.burnings.remove(entity);
        }
        for (entity, fire) in (&self.entities, &self.burnings).join() {
            if fire.is_out() {
                self.on_fires.remove(entity);
            }
        }
        for (entity, fire) in (&self.entities, &self.burnings).join() {
            if !fire.is_spent() {
                continue;
            }
            if let (Some(physics), Some(body)) = (&mut self.physics, self.bodies.get(entity)) {
                physics.world.remove_body(body.0);
            }
            let _ = self.entities.delete(entity);
        }
    }
}
