//! Flying every flinder, and ending the ones that strike something.

use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use specs::{Builder, Entities, Join, LazyUpdate, Read, ReadExpect, System, Write, WriteStorage};

use super::flight::{FlightRules, Outcome, Surroundings};
use super::flinder::Flinder;
use super::shards::Scatter;
use crate::components::{Orientation, Position, TerrainMeshInstance};
use crate::sensing::{ProbeSet, ProbeTarget};
use crate::stains::Stains;
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;

/// Seed of the shards' scatter: a blast replays the same.
const SCATTER_SEED: u64 = 0x5ca77e;

/// Flies every flinder against the terrain and the physics world's bodies,
/// and ends the ones that strike something with what they leave there and
/// the shards they break into.
pub struct FlinderSystem {
    rules: FlightRules,
    scatter: Scatter,
    rng: StdRng,
}

impl Default for FlinderSystem {
    fn default() -> Self {
        Self {
            rules: FlightRules::default(),
            scatter: Scatter::default(),
            rng: StdRng::seed_from_u64(SCATTER_SEED),
        }
    }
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
        Write<'a, Stains>,
    );

    fn run(
        &mut self,
        (
            entities,
            time,
            terrain,
            physics,
            lazy,
            mut flinders,
            mut positions,
            mut orientations,
            mut stains,
        ): Self::SystemData,
    ) {
        let dt = time.delta_seconds();
        let terrain = terrain.as_deref();
        let ground = ProbeSet::new([terrain.map(|t| t as &dyn ProbeTarget)]);
        let floor_y = terrain.map(|t| t.bounds().min.y - self.rules.floor_margin);
        let air_density = physics.world.config().atmosphere.density;
        for (entity, flinder) in (&entities, &mut flinders).join() {
            let incoming = flinder.flight.velocity;
            let (flight, bodies) = flinder.flight_among(&physics.world);
            let around = Surroundings {
                ground: &ground,
                bodies: &bodies,
                air_density,
                floor_y,
            };
            match flight.step(dt, &self.rules, &around) {
                Outcome::Flying => {
                    if let Some(position) = positions.get_mut(entity) {
                        position.0 = flinder.flight.position.coords;
                    }
                    if let Some(orientation) = orientations.get_mut(entity) {
                        orientation.0 = flinder.flight.orientation;
                    }
                }
                Outcome::Struck(landing) => {
                    let at = landing.point;
                    // Stains lie on the ground only: on a body they would
                    // be left hanging where it moved from.
                    if let Some(splash) = flinder.take_splash().filter(|_| landing.ground) {
                        let seed = self.rng.gen::<f32>();
                        if let Some(stroke) = splash.land(at, landing.normal, incoming, seed) {
                            stains.add(stroke);
                        }
                    }
                    if let Some(ending) = flinder.take_ending() {
                        lazy.create_entity(&entities)
                            .with(Position(at.coords))
                            .with(ending)
                            .build();
                    }
                    if let Some(shards) = flinder.take_shards() {
                        for (flight, model) in
                            shards.scatter(at, incoming, &self.scatter, &mut self.rng)
                        {
                            lazy.create_entity(&entities)
                                .with(Position(flight.position.coords))
                                .with(Orientation::default())
                                .with(TerrainMeshInstance {
                                    anchor: at.coords,
                                    model,
                                })
                                .with(Flinder::new(flight, None))
                                .build();
                        }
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
