//! Sparks circling whatever holds something the level asks for, so that it
//! is seen from afar to be no ordinary thing.
//!
//! ```text
//!   the Hover anchor of what is shut away ──▶ each spark's Position, on a
//!                                             tilted circle about it
//!   the spark's ParticleEmitter ────────────▶ the glints it trails
//!   let out, taken, or gone ────────────────▶ the sparks go; what they
//!                                             trailed fades
//! ```

use std::f32::consts::TAU;

use nalgebra::{Rotation3, Vector3};
use specs::{
    Builder, Component, DenseVecStorage, Entities, Entity, Join, Read, ReadStorage, System, World,
    WorldExt, WriteStorage,
};

use crate::components::Position;
use crate::particles::{ParticleEffectType, ParticleEmitter};
use crate::time::Time;

use super::enclosed::Enclosed;
use super::hover::Hover;

/// How many sparks circle one thing.
const SPARKS: usize = 3;
/// How far out they circle, as a share of the radius of what they circle.
const CLEARANCE: f32 = 1.28;
/// How far each one's circle leans off level, radians.
const LEAN: f32 = 0.6;
/// Rounds a second.
const ROUNDS_PER_SECOND: f32 = 0.5;
/// Glints each trails a second.
const GLINTS_PER_SECOND: f32 = 75.0;

/// A spark circling something [`Enclosed`], for as long as it is.
#[derive(Component, Clone, Copy, Debug)]
#[storage(DenseVecStorage)]
pub struct Attendant {
    /// What is shut away.
    of: Entity,
    /// The radius of its circle, m.
    radius: f32,
    /// The way its circle leans, radians about +Y.
    leaning: f32,
    /// How far round it is, in rounds.
    round: f32,
}

impl Attendant {
    /// The sparks that circle `of`, shut in something of `radius` metres.
    pub fn circling(world: &mut World, of: Entity, radius: f32) -> Vec<Entity> {
        let centre = world
            .read_storage::<Hover>()
            .get(of)
            .map_or_else(Vector3::zeros, |hover| hover.anchor);
        (0..SPARKS)
            .map(|spark| {
                let share = spark as f32 / SPARKS as f32;
                let attendant = Attendant {
                    of,
                    radius: radius * CLEARANCE,
                    leaning: share * TAU,
                    // Turning the circle's lean about carries the spark on
                    // it back by as much, so this sets them evenly round.
                    round: -share,
                };
                world
                    .create_entity()
                    .with(Position(centre + attendant.offset()))
                    .with(attendant)
                    .with(
                        ParticleEmitter::new(ParticleEffectType::Sparkle)
                            .with_spawn_rate(GLINTS_PER_SECOND)
                            .with_scale(radius),
                    )
                    .build()
            })
            .collect()
    }

    /// Where it is, from the middle of what it circles.
    fn offset(&self) -> Vector3<f32> {
        let (sin, cos) = (self.round * TAU).sin_cos();
        let level = Vector3::new(cos, 0.0, sin) * self.radius;
        let leaned = Rotation3::from_axis_angle(&Vector3::x_axis(), LEAN) * level;
        Rotation3::from_axis_angle(&Vector3::y_axis(), self.leaning) * leaned
    }
}

/// Moves every spark on round what it circles, and removes those whose
/// charge is out. Runs once what is enclosed has been carried along.
pub struct AttendantSystem;

impl<'a> System<'a> for AttendantSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, Time>,
        ReadStorage<'a, Enclosed>,
        ReadStorage<'a, Hover>,
        WriteStorage<'a, Attendant>,
        WriteStorage<'a, Position>,
    );

    fn run(
        &mut self,
        (entities, time, enclosed, hovers, mut attendants, mut positions): Self::SystemData,
    ) {
        for (entity, attendant, position) in (&entities, &mut attendants, &mut positions).join() {
            let shut_away = entities.is_alive(attendant.of) && enclosed.contains(attendant.of);
            match hovers.get(attendant.of).filter(|_| shut_away) {
                Some(hover) => {
                    attendant.round += ROUNDS_PER_SECOND * time.delta_seconds();
                    position.0 = hover.anchor + attendant.offset();
                }
                None => {
                    // The join gave it, so it is there to delete.
                    let _ = entities.delete(entity);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::UnitQuaternion;
    use specs::RunNow;

    use super::*;

    #[test]
    fn sparks_keep_their_distance_from_what_moves_and_go_once_it_is_let_out() {
        let mut world = World::new();
        world.register::<Position>();
        world.register::<Enclosed>();
        world.register::<Hover>();
        world.register::<Attendant>();
        world.register::<ParticleEmitter>();
        world.insert(Time::default());
        let body = world.create_entity().build();
        let solid = world
            .create_entity()
            .with(Hover::new(
                Vector3::zeros(),
                UnitQuaternion::identity(),
                0.0,
            ))
            .with(Enclosed { within: body })
            .build();
        let sparks = Attendant::circling(&mut world, solid, 2.0);

        let there = Vector3::new(5.0, -3.0, 1.0);
        world
            .write_storage::<Hover>()
            .get_mut(solid)
            .unwrap()
            .anchor = there;
        AttendantSystem.run_now(&world);
        world.maintain();
        for &spark in &sparks {
            let away = (world.read_storage::<Position>().get(spark).unwrap().0 - there).norm();
            assert!((away - 2.0 * CLEARANCE).abs() < 1e-4, "{away} m away");
        }

        world.write_storage::<Enclosed>().remove(solid);
        AttendantSystem.run_now(&world);
        world.maintain();
        assert!(sparks.iter().all(|&spark| !world.is_alive(spark)));
    }
}
