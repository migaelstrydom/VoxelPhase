//! A fire's life: begun, aged, and over.

use nalgebra::{Isometry3, Point3, Vector3};
use specs::shred::ResourceId;
use specs::{
    Entities, Entity, Join, LendJoin, Read, ReadStorage, System, SystemData, World, Write,
    WriteStorage,
};

use crate::components::{ModelInstance, Orientation, Position, RigidBodyComponent};
use crate::fire::burn_points::{self, BurnPoint};
use crate::fire::components::{FireSeat, OnFire};
use crate::fire::{Burning, Kindling, Tinder};
use crate::rendering::material::MaterialManager;
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;

/// The most fires begun in one frame. What a blast lights catches over a
/// second or more, so the last of them being a few frames late goes unseen.
const BEGUN_A_FRAME: usize = 2;

/// Gives every `OnFire` its [`Burning`] (over its entity's look, or in its
/// seat), ages each, and removes from the world what has burnt up.
///
/// A tended fire whose `OnFire` is taken away is put out, as a brazier's is
/// when it is knocked over. Nothing puts out one that consumes its body: when
/// each point of it burns is settled as it catches.
pub struct BurnSystem;

/// Everything [`BurnSystem`] touches.
#[derive(SystemData)]
pub struct BurnData<'a> {
    entities: Entities<'a>,
    time: Read<'a, Time>,
    materials: Option<Read<'a, MaterialManager>>,
    terrain: Option<Read<'a, TerrainWorld>>,
    physics: Option<Write<'a, PhysicsResource>>,
    bodies: ReadStorage<'a, RigidBodyComponent>,
    models: ReadStorage<'a, ModelInstance>,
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
                // Nothing of it can burn.
                None => {
                    self.on_fires.remove(entity);
                }
            }
        }
    }

    /// The fire on `entity`, standing at `pose`, that reached it from `from`.
    fn caught(
        &mut self,
        entity: Entity,
        from: Point3<f32>,
        pose: &Isometry3<f32>,
    ) -> Option<Burning> {
        let mut points = match self.kindlings.remove(entity) {
            Some(kindling) => kindling.into_points(),
            None => burn_points::over(
                &self.models.get(entity)?.model,
                Tinder::of(self.materials.as_deref()),
            ),
        };
        // Roots and whatever else is in the ground do not burn.
        if let Some(terrain) = &self.terrain {
            points.retain(|point: &BurnPoint| {
                let at = pose * point.position;
                !terrain.is_mesh_solid_at(at.x, at.y, at.z)
            });
        }
        if points.is_empty() {
            return None;
        }
        let to_body = pose.inverse();
        Some(Burning::caught(
            points,
            to_body * from,
            to_body * Vector3::y(),
        ))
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

    /// Takes away fires that have been put out, and bodies that have burnt up.
    fn end(&mut self) {
        let put_out: Vec<Entity> = (&self.entities, &self.burnings, !&self.on_fires)
            .join()
            .map(|(entity, ..)| entity)
            .collect();
        for entity in put_out {
            self.burnings.remove(entity);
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
