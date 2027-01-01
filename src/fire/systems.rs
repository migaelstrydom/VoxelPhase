//! Fire-related ECS systems.
//!
//! `FireIgnitionSystem` sets alight what is flammable and near an explosion.
//! `BurnSystem` gives each fire its [`Burning`], ages it, and puts it out when
//! the last of it has burnt. `FireShareSystem` leaves every piece of a body
//! that breaks the fire that was on it.

use nalgebra::{Isometry3, Point3, Vector3};
use specs::{Entities, Join, LendJoin, Read, ReadStorage, System, Write, WriteStorage};

use crate::components::{ModelInstance, Orientation, Position, RigidBodyComponent};
use crate::explosion::Explosion;
use crate::fracture::PieceSplits;
use crate::rendering::material::{MaterialId, MaterialManager};
use crate::rendering::surface_source::SurfaceSource;
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::time::Time;

use super::components::{FireSeat, Flammable, OnFire};
use super::{BurnPoints, Burning, Tinder};

/// Ignites flammable entities caught in an explosion's blast radius, once
/// each: what has burnt does not burn again.
///
/// Runs after `ExplosionSystem`, which marks explosions as processed; they
/// are deleted at the frame's end, and are still here to read.
pub struct FireIgnitionSystem;

impl<'a> System<'a> for FireIgnitionSystem {
    type SystemData = (
        Entities<'a>,
        ReadStorage<'a, Explosion>,
        ReadStorage<'a, Flammable>,
        ReadStorage<'a, Position>,
        ReadStorage<'a, Burning>,
        WriteStorage<'a, OnFire>,
    );

    fn run(&mut self, data: Self::SystemData) {
        let (entities, explosions, flammables, positions, burnings, mut on_fires) = data;
        for blast in (&explosions).join() {
            let caught: Vec<_> = (&entities, &flammables, &positions, !&burnings, !&on_fires)
                .join()
                .filter(|(_, _, at, _, _)| (at.0 - blast.center.coords).norm() < blast.blast_radius)
                .map(|(entity, ..)| entity)
                .collect();
            for entity in caught {
                let _ = on_fires.insert(entity, OnFire::caught(blast.center));
            }
        }
    }
}

/// What a material burns as.
fn tinder_of(materials: Option<&MaterialManager>, id: MaterialId) -> Tinder {
    let leafy = materials.is_some_and(|materials| {
        let source = materials.get_surface_params(id).source;
        source.contains(SurfaceSource::FOLIAGE)
    });
    if leafy {
        Tinder::Leaves
    } else {
        Tinder::Wood
    }
}

/// Where an entity stands.
fn pose_of(position: &Position, orientation: Option<&Orientation>) -> Isometry3<f32> {
    let turned = orientation.map(|o| o.0).unwrap_or_default();
    Isometry3::from_parts(position.0.into(), turned)
}

/// Shares a burning body's fire out among its pieces when it breaks, and
/// leaves pieces of what is flammable flammable.
///
/// Runs once the pieces have their models.
pub struct FireShareSystem;

impl<'a> System<'a> for FireShareSystem {
    type SystemData = (
        Read<'a, PieceSplits>,
        Option<Read<'a, MaterialManager>>,
        ReadStorage<'a, ModelInstance>,
        ReadStorage<'a, Position>,
        ReadStorage<'a, Orientation>,
        WriteStorage<'a, Flammable>,
        WriteStorage<'a, OnFire>,
        WriteStorage<'a, Burning>,
    );

    fn run(
        &mut self,
        (
            splits,
            materials,
            models,
            positions,
            orientations,
            mut flammables,
            mut on_fires,
            mut burnings,
        ): Self::SystemData,
    ) {
        for split in splits.iter() {
            if flammables.contains(split.from) {
                let _ = flammables.insert(split.piece, Flammable);
            }
            let Some(whole) = burnings.get(split.from) else {
                continue;
            };
            let shares = [split.piece, split.from].map(|entity| {
                let look = &models.get(entity)?.model;
                let pose = pose_of(positions.get(entity)?, orientations.get(entity));
                let points = BurnPoints::over(look, |id| tinder_of(materials.as_deref(), id));
                Some((entity, whole.carried_to(points, &pose)))
            });
            let alight = on_fires.get(split.from).cloned();
            for (entity, share) in shares.into_iter().flatten() {
                let _ = burnings.insert(entity, share);
            }
            if let Some(fire) = alight {
                let _ = on_fires.insert(split.piece, fire);
            }
        }
    }
}

/// Gives every fire its [`Burning`]: over its entity's look, or in its seat;
/// ages each, and takes `OnFire` from those that are out. The [`Burning`]
/// stays: what burnt stays burnt. What was all leaves is then gone.
pub struct BurnSystem;

impl<'a> System<'a> for BurnSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, Time>,
        Option<Read<'a, MaterialManager>>,
        Option<Read<'a, TerrainWorld>>,
        Option<Write<'a, PhysicsResource>>,
        ReadStorage<'a, RigidBodyComponent>,
        ReadStorage<'a, ModelInstance>,
        ReadStorage<'a, Position>,
        ReadStorage<'a, Orientation>,
        ReadStorage<'a, FireSeat>,
        WriteStorage<'a, OnFire>,
        WriteStorage<'a, Burning>,
    );

    fn run(
        &mut self,
        (
            entities,
            time,
            materials,
            terrain,
            mut physics,
            bodies,
            models,
            positions,
            orientations,
            seats,
            mut on_fires,
            mut burnings,
        ): Self::SystemData,
    ) {
        let dt = time.delta_seconds();

        let begun: Vec<_> = (&entities, &on_fires, &positions, !&burnings)
            .join()
            .filter_map(|(entity, fire, position, _)| {
                let Some(from) = fire.from else {
                    return Some((entity, Burning::tended(seats.get(entity)?)));
                };
                let pose = pose_of(position, orientations.get(entity));
                let mut look = BurnPoints::over(&models.get(entity)?.model, |id| {
                    tinder_of(materials.as_deref(), id)
                });
                // Roots and whatever else is in the ground do not burn.
                if let Some(terrain) = &terrain {
                    look.points.retain(|point| {
                        let at: Point3<f32> = pose * point.position;
                        !terrain.is_mesh_solid_at(at.x, at.y, at.z)
                    });
                }
                let to_body = pose.inverse();
                let up = to_body * Vector3::y();
                Some((entity, Burning::caught(look, to_body * from, up)))
            })
            .collect();
        for (entity, burning) in begun {
            let _ = burnings.insert(entity, burning);
        }

        let mut over = Vec::new();
        let burning_bodies = (
            &entities,
            &mut burnings,
            &positions,
            (&mut on_fires).maybe(),
        );
        for (entity, burning, position, fire) in burning_bodies.join() {
            match fire {
                Some(fire) => {
                    fire.burn_time += dt;
                    burning.advance(dt, pose_of(position, orientations.get(entity)));
                    if burning.is_out() {
                        over.push(entity);
                    }
                }
                // Put out by what lit it, as a brazier knocked over is.
                None if !burning.is_out() => over.push(entity),
                None => {}
            }
        }
        for entity in over {
            if on_fires.remove(entity).is_none() {
                burnings.remove(entity);
            } else if burnings.get(entity).is_some_and(Burning::is_all_leaves) {
                if let (Some(physics), Some(body)) = (&mut physics, bodies.get(entity)) {
                    physics.world.remove_body(body.0);
                }
                let _ = entities.delete(entity);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use specs::{Builder, RunNow, World, WorldExt};

    use super::*;

    fn world() -> World {
        let mut world = World::new();
        world.register::<ModelInstance>();
        world.register::<RigidBodyComponent>();
        world.register::<Position>();
        world.register::<Orientation>();
        world.register::<FireSeat>();
        world.register::<OnFire>();
        world.register::<Burning>();
        world.register::<Flammable>();
        world.register::<Explosion>();
        world.insert(Time::fixed(0.1));
        world
    }

    #[test]
    fn a_tended_fire_burns_until_it_is_put_out_and_can_be_lit_again() {
        let mut world = world();
        let seat = FireSeat {
            base: Vector3::zeros(),
            size: Vector3::new(0.5, 0.8, 0.5),
        };
        let entity = world
            .create_entity()
            .with(Position(Vector3::zeros()))
            .with(seat)
            .with(OnFire::everlasting())
            .build();
        let burning = |world: &World| world.read_storage::<Burning>().contains(entity);

        for _ in 0..1000 {
            BurnSystem.run_now(&world);
        }
        assert!(burning(&world));
        assert!(world.read_storage::<OnFire>().contains(entity));

        world.write_storage::<OnFire>().remove(entity);
        BurnSystem.run_now(&world);
        assert!(!burning(&world));
    }

    #[test]
    fn a_blast_lights_only_what_is_flammable_and_near() {
        let mut world = world();
        world
            .create_entity()
            .with(Explosion::new(Point3::origin()))
            .build();
        let mut stand = |x: f32, flammable: bool| {
            let mut entity = world
                .create_entity()
                .with(Position(Vector3::new(x, 0.0, 0.0)));
            if flammable {
                entity = entity.with(Flammable);
            }
            entity.build()
        };
        let (near, stone, far) = (stand(2.0, true), stand(2.0, false), stand(50.0, true));
        FireIgnitionSystem.run_now(&world);
        let alight = world.read_storage::<OnFire>();
        assert!(alight.contains(near));
        assert!(!alight.contains(stone));
        assert!(!alight.contains(far));
    }
}
