//! A solid shut inside a body, as in a giant fruit: it goes where the body
//! goes, cannot be taken, and is left hanging where the body came apart, no
//! higher over the ground than a hand reaches.
//!
//! ```text
//!   the body there ───▶ the solid's Hover anchor follows it
//!   burst ────────────▶ out: the solid hovers where that was, or under it
//!   out of the world ─▶ LevelRestart: nobody can reach it there
//! ```

use nalgebra::Vector3;
use specs::{
    Component, DenseVecStorage, Entities, Entity, Join, Read, ReadStorage, System, Write,
    WriteStorage,
};

use crate::components::Position;
use crate::sensing::ProbeTarget;
use crate::systems::{world_floor, LevelRestart};
use crate::terrain::TerrainWorld;

use super::hover::Hover;

/// The highest a thing let out hangs over the ground, m: walked into, it is
/// taken.
const LET_OUT_HEIGHT: f32 = 0.9;
/// How far down the ground is looked for, m. Further, it hangs where it is.
const GROUND_WITHIN: f32 = 4.0;

/// Worn by a collectable shut inside a body, for as long as it is.
#[derive(Component, Clone, Copy, Debug)]
#[storage(DenseVecStorage)]
pub struct Enclosed {
    /// What it is inside.
    pub within: Entity,
}

/// Carries every enclosed thing along with what it is inside, and lets it
/// out once that is gone. Runs after whatever bursts or removes bodies, and
/// before the hovers are posed.
pub struct EnclosedSystem;

impl<'a> System<'a> for EnclosedSystem {
    type SystemData = (
        Entities<'a>,
        Option<Read<'a, TerrainWorld>>,
        ReadStorage<'a, Position>,
        WriteStorage<'a, Enclosed>,
        WriteStorage<'a, Hover>,
        Write<'a, LevelRestart>,
    );

    fn run(
        &mut self,
        (entities, terrain, positions, mut enclosed, mut hovers, mut restart): Self::SystemData,
    ) {
        let floor = terrain.as_deref().map(world_floor);
        let mut out = Vec::new();
        for (entity, inside, hover) in (&entities, &enclosed, &mut hovers).join() {
            let within = entities
                .is_alive(inside.within)
                .then(|| positions.get(inside.within))
                .flatten();
            match within {
                Some(position) => hover.anchor = position.0,
                None => {
                    out.push(entity);
                    let ground = terrain.as_deref().and_then(|terrain| {
                        terrain.raycast(hover.anchor.into(), -Vector3::y(), GROUND_WITHIN)
                    });
                    if let Some(ground) = ground {
                        let highest = ground.point.y + LET_OUT_HEIGHT;
                        hover.anchor.y = hover.anchor.y.min(highest);
                    }
                    if floor.is_some_and(|floor| hover.anchor.y < floor) {
                        restart.requested = true;
                    }
                }
            }
        }
        for entity in out {
            enclosed.remove(entity);
        }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::UnitQuaternion;
    use specs::{Builder, RunNow, World, WorldExt};

    use super::*;
    use crate::creature::{Collectable, CollectionSystem};
    use crate::damage::Health;
    use crate::geometry::PlatonicSolid;
    use crate::level::{build_segments, resolve_placements, Level};
    use crate::objective::LevelProgress;
    use crate::particles::ParticleEmitter;
    use crate::player::Player;
    use crate::time::Time;

    /// A solid inside a body, the two made apart.
    fn scene() -> (World, Entity, Entity) {
        let mut world = World::new();
        world.register::<Position>();
        world.register::<Enclosed>();
        world.register::<Hover>();
        world.insert(LevelRestart::default());
        let body = world
            .create_entity()
            .with(Position(Vector3::zeros()))
            .build();
        let hover = Hover::new(Vector3::zeros(), UnitQuaternion::identity(), 0.0);
        let solid = world
            .create_entity()
            .with(hover)
            .with(Enclosed { within: body })
            .build();
        (world, body, solid)
    }

    fn terrain() -> TerrainWorld {
        let mut level: Level = ron::from_str(
            r#"Level(
                name: "Floor fixture",
                segments: [(
                    name: "main",
                    terrain: Terrain(
                        voxel_size: 1.0,
                        bounds: (min: (0.0, -8.0, 0.0), max: (16.0, 4.0, 16.0)),
                        base_height: 0.0,
                        features: [],
                    ),
                )],
                placements: [Root(segment: "main")],
                player_spawn: (8.0, 2.0, 8.0),
            )"#,
        )
        .expect("fixture level should parse");
        level.frames = resolve_placements(&level).expect("fixture placement should resolve");
        TerrainWorld::from_segments_headless(build_segments(&level).expect("fixture should build"))
    }

    fn anchor(world: &World, solid: Entity) -> Vector3<f32> {
        world.read_storage::<Hover>().get(solid).unwrap().anchor
    }

    #[test]
    fn it_goes_with_the_body_and_is_left_where_that_burst() {
        let (mut world, body, solid) = scene();
        let there = Vector3::new(4.0, 2.0, -7.0);
        world.write_storage::<Position>().get_mut(body).unwrap().0 = there;
        EnclosedSystem.run_now(&world);
        assert_eq!(anchor(&world, solid), there);
        assert!(world.read_storage::<Enclosed>().contains(solid));

        world.delete_entity(body).unwrap();
        EnclosedSystem.run_now(&world);
        assert_eq!(anchor(&world, solid), there);
        assert!(!world.read_storage::<Enclosed>().contains(solid));
        assert!(!world.read_resource::<LevelRestart>().requested);
    }

    /// Out of a big fruit's middle, or over a drop with no ground near.
    #[test]
    fn let_out_high_over_the_ground_it_hangs_where_it_can_be_reached() {
        for (burst, left) in [(1.8, LET_OUT_HEIGHT), (0.4, 0.4), (9.0, 9.0)] {
            let (mut world, body, solid) = scene();
            world.insert(terrain());
            let there = Vector3::new(8.2, burst, 8.2);
            world.write_storage::<Position>().get_mut(body).unwrap().0 = there;
            EnclosedSystem.run_now(&world);
            world.delete_entity(body).unwrap();
            EnclosedSystem.run_now(&world);
            let height = anchor(&world, solid).y;
            assert!((height - left).abs() < 0.05, "from {burst} m to {height} m");
        }
    }

    /// A player pressed up against a small fruit is within reach of the
    /// solid in it, and has it only once the fruit is gone.
    #[test]
    fn it_is_taken_only_once_it_is_out() {
        let (mut world, body, solid) = scene();
        world.register::<Player>();
        world.register::<Collectable>();
        world.register::<Health>();
        world.register::<ParticleEmitter>();
        world.insert(Time::default());
        world.insert(LevelProgress::default());
        let _ = world
            .write_storage::<Collectable>()
            .insert(solid, Collectable::solid(PlatonicSolid::Cube, 1.0));
        let _ = world
            .write_storage::<Position>()
            .insert(solid, Position(Vector3::zeros()));
        world
            .create_entity()
            .with(Player)
            .with(Position(Vector3::new(0.8, 0.0, 0.0)))
            .build();

        EnclosedSystem.run_now(&world);
        CollectionSystem.run_now(&world);
        world.maintain();
        assert!(world.is_alive(solid));

        world.delete_entity(body).unwrap();
        EnclosedSystem.run_now(&world);
        CollectionSystem.run_now(&world);
        world.maintain();
        assert!(!world.is_alive(solid));
    }

    #[test]
    fn a_body_that_fell_out_of_the_world_takes_the_level_with_it() {
        let (mut world, body, _) = scene();
        let terrain = terrain();
        let below = world_floor(&terrain) - 1.0;
        world.insert(terrain);
        world.write_storage::<Position>().get_mut(body).unwrap().0 = Vector3::new(0.0, below, 0.0);
        EnclosedSystem.run_now(&world);
        assert!(!world.read_resource::<LevelRestart>().requested);

        world.delete_entity(body).unwrap();
        EnclosedSystem.run_now(&world);
        assert!(world.read_resource::<LevelRestart>().requested);
    }
}
