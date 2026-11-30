//! Flying every flinder, and ending the ones that strike something.

use specs::{Builder, Entities, Join, LazyUpdate, Read, ReadExpect, System, WriteStorage};

use super::flight::{FlightRules, Outcome, Surroundings};
use super::flinder::Flinder;
use crate::components::{Orientation, Position};
use crate::sensing::{ProbeSet, ProbeTarget};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;

/// Flies every flinder against the terrain and the physics world's bodies,
/// and ends the ones that strike something with what they leave there.
#[derive(Default)]
pub struct FlinderSystem {
    rules: FlightRules,
}

impl<'a> System<'a> for FlinderSystem {
    #[allow(clippy::type_complexity)]
    type SystemData = (
        Entities<'a>,
        ReadExpect<'a, Time>,
        Option<Read<'a, TerrainWorld>>,
        Read<'a, PhysicsResource>,
        Read<'a, LazyUpdate>,
        WriteStorage<'a, Flinder>,
        WriteStorage<'a, Position>,
        WriteStorage<'a, Orientation>,
    );

    fn run(
        &mut self,
        (entities, time, terrain, physics, lazy, mut flinders, mut positions, mut orientations): Self::SystemData,
    ) {
        let dt = time.delta_seconds();
        let terrain = terrain.as_deref();
        let ground = ProbeSet::new([terrain.map(|t| t as &dyn ProbeTarget)]);
        let floor_y = terrain.map(|t| t.bounds().min.y - self.rules.floor_margin);
        let air_density = physics.world.config().atmosphere.density;
        for (entity, flinder) in (&entities, &mut flinders).join() {
            let bodies = flinder.bodies(&physics.world);
            let around = Surroundings {
                ground: &ground,
                bodies: &bodies,
                air_density,
                floor_y,
            };
            match flinder.flight.step(dt, &self.rules, &around) {
                Outcome::Flying => {
                    if let Some(position) = positions.get_mut(entity) {
                        position.0 = flinder.flight.position.coords;
                    }
                    if let Some(orientation) = orientations.get_mut(entity) {
                        orientation.0 = flinder.flight.orientation;
                    }
                }
                Outcome::Struck(at) => {
                    if let Some(ending) = flinder.take_ending() {
                        lazy.create_entity(&entities)
                            .with(Position(at.coords))
                            .with(ending)
                            .build();
                    }
                    let _ = entities.delete(entity);
                }
                Outcome::Expired => {
                    let _ = entities.delete(entity);
                }
            }
        }
    }
}
