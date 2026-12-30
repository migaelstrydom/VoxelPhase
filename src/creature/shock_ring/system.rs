use specs::{Entities, Join, Read, System, Write, WriteStorage};

use super::dust;
use super::land::Land;
use super::ring::ShockRing;
use crate::particles::{ParticleConfig, ParticlePool};
use crate::physics::bench_harness::geometry::EmptyGeometry;
use crate::physics::StaticGeometry;
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;
use crate::water::WaterWorld;

/// Runs every ring of shock on, strikes whom it comes to and raises its dust.
///
/// Runs after the physics step, whose shoves its own join, and before harm
/// judges them.
pub struct ShockRingSystem;

impl<'a> System<'a> for ShockRingSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, Time>,
        Option<Read<'a, TerrainWorld>>,
        Option<Read<'a, WaterWorld>>,
        Read<'a, ParticleConfig>,
        Write<'a, PhysicsResource>,
        Write<'a, ParticlePool>,
        WriteStorage<'a, ShockRing>,
    );

    fn run(&mut self, data: Self::SystemData) {
        let (entities, time, terrain, water, config, mut physics, mut pool, mut rings) = data;
        let scenery: &dyn StaticGeometry = match terrain.as_deref() {
            Some(terrain) => terrain,
            None => &EmptyGeometry,
        };
        let water = water.as_ref().map(|water| water.query());
        let mut rng = rand::thread_rng();

        for (entity, ring) in (&entities, &mut rings).join() {
            let from = ring.front;
            let shoves = {
                let land = Land {
                    world: &physics.world,
                    scenery,
                    water,
                };
                ring.advance(time.delta_seconds(), &land);
                ring.strike(&land)
            };
            for shove in shoves {
                physics.world.strike(shove);
            }
            dust::raise(ring, from, &config, &mut pool, &mut rng);
            if ring.is_spent() {
                let _ = entities.delete(entity);
            }
        }
    }
}
