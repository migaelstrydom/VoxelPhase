//! Spawns a level's objects into the ECS world, once the rest of it is made
//! ([`PreparedLevel`](super::PreparedLevel)).

use std::time::Instant;

use nalgebra::Point3;
use specs::{RunNow, World, WorldExt};

use crate::app::spawnables::Spawnable;
use crate::baked::BakedTally;
use crate::distant_mountains::spawn_distant_mountains;
use crate::level::data::{Level, LevelObject};
use crate::level::drop::{body_handles, drop_onto_below, DropOutcome};
use crate::level::prepared::LevelMaterials;
use crate::meadow::{Meadow, MeadowSystem};
use crate::physics::RigidBodyHandle;
use crate::rendering::material::MaterialId;
use crate::sculpture::SculptTally;
use crate::systems::PhysicsResource;

/// Spawn the player, all objects described in the level file, and what keeps
/// its sea.
///
/// Returns the player entity (for camera follow). Terrain and camera are
/// handled separately — this only spawns entities.
pub fn spawn_level_objects(
    world: &mut World,
    level: &Level,
    materials: &LevelMaterials,
) -> specs::Entity {
    world.insert(level.debris);
    spawn_objects(world, level, materials);
    level.kraken().spawn(world, &materials.kraken);

    // After the objects, so a dropped object cannot land on the player.
    let (px, py, pz) = level.player_spawn;
    crate::app::spawners::spawn_player(world, Point3::new(px, py, pz))
}

/// Spawn the level's objects and nothing else.
///
/// Split out for the tools that want to *look* at a level rather than play it:
/// a viewer has no use for a player, and spawning one would drag in the
/// animation and control chain for something that is never stepped.
///
/// Terrain-anchored objects read `TerrainWorld` out of the world as they spawn,
/// so it has to be in place before this is called. A look that depends on the
/// ground its object stands on (a rock's, a menhir's) is sculpted here; the
/// others are found made.
pub fn spawn_objects(world: &mut World, level: &Level, materials: &LevelMaterials) {
    if let (Some(config), Some(material)) = (level.meadow, materials.meadow) {
        // Grown at once, over the terrain as generated, so that a level
        // looked at without being run has its meadow.
        world.insert(Meadow::new(config, material));
        MeadowSystem.run_now(world);
        world.maintain();
    }
    if let Some(material) = materials.distant_mountains {
        spawn_distant_mountains(
            world,
            &level.distant_mountains,
            level.distant_footing(),
            material,
        );
    }
    let start = Instant::now();
    let (sculpting, baked) = (SculptTally::now(), BakedTally::now());
    let mut spawned_count = 0;
    for entry in spawn_order(level) {
        spawned_count += 1;
        let mats = &materials.per_object[entry.ordinal];
        let spawned = spawn_object(world, entry.object, mats);
        if let Some(problem) = spawned.drop.as_ref().and_then(DropOutcome::problem) {
            log::warn!(
                "{} #{} in '{}' {problem}",
                entry.object.describe().kind,
                entry.ordinal + 1,
                level.segments[entry.segment].name
            );
        }
    }
    let sculpted = SculptTally::now().since(sculpting);
    log::info!(
        "Objects spawned: {spawned_count} in {:.2} s, of which sculpting {} looks not sculpted before took {:.2} s",
        start.elapsed().as_secs_f64(),
        sculpted.sculpted,
        sculpted.took.as_secs_f64()
    );
    BakedTally::now().since(baked).log_made();
}

/// One level object, where it falls in the order objects are spawned.
pub struct SpawnEntry<'a> {
    /// Index in file order across the whole level, the index
    /// [`LevelMaterials::per_object`] and every report use.
    pub ordinal: usize,
    /// Index of the segment the object is authored in.
    pub segment: usize,
    pub object: &'a LevelObject,
}

/// The level's objects in the order they must be spawned: every placed object
/// first, then every dropped one, each group in file order.
///
/// A drop lands on what is already in the world, so whatever it is meant to
/// land on has to be there first. Putting placed objects first means an author
/// never has to order a temple before the dice dropped into it; drops onto
/// drops follow the file.
pub fn spawn_order(level: &Level) -> impl Iterator<Item = SpawnEntry<'_>> {
    let entries = || {
        level
            .objects()
            .enumerate()
            .map(|(ordinal, (segment, object))| SpawnEntry {
                ordinal,
                segment,
                object,
            })
    };
    entries()
        .filter(|e| !e.object.is_dropped())
        .chain(entries().filter(|e| e.object.is_dropped()))
}

/// What spawning one level object put into the world.
pub struct SpawnedObject {
    /// Every body the spawn created, of any kind.
    pub bodies: Vec<RigidBodyHandle>,
    /// How the drop went, for a dropped object.
    pub drop: Option<DropOutcome>,
}

/// Spawn one level object and, if it is dropped, drop it onto what is below.
///
/// The bodies are found by what the spawn added to the physics world, not by
/// the entities it returned, so every body counts whichever entity owns it.
pub fn spawn_object(
    world: &mut World,
    object: &LevelObject,
    materials: &[MaterialId],
) -> SpawnedObject {
    let before = body_handles(&world.read_resource::<PhysicsResource>().world);
    object.to_spawnable().spawn(world, materials);
    let bodies: Vec<_> = {
        let physics = &world.read_resource::<PhysicsResource>().world;
        let mut added: Vec<_> = body_handles(physics)
            .into_iter()
            .filter(|h| !before.contains(h))
            .collect();
        // Arena order: the order they were created in, since nothing is
        // removed while a level loads. The first is the object's own.
        added.sort_by_key(|h| h.0.into_raw_parts());
        added
    };

    let drop = object.is_dropped().then(|| drop_onto_below(world, &bodies));
    SpawnedObject { bodies, drop }
}

#[cfg(test)]
mod tests {
    use specs::Join;

    use super::*;
    use crate::app::world_builder::WorldBuilder;
    use crate::components::Position;
    use crate::footing::TerrainAnchored;
    use crate::level::create_level_water;
    use crate::level::loader::{cave_level, CAVE_FLOOR, CAVE_ROOF};
    use crate::level_check::build_terrain;

    /// The middle of the cave and of the hill over it, off the voxel lattice.
    const MIDDLE: (f32, f32) = (0.3, 0.2);

    /// The world of [`cave_level`], with `water` in it.
    fn cave(water: &str) -> World {
        let level = cave_level(water);
        let terrain = build_terrain(&level);
        let water = create_level_water(&level, &terrain);
        let mut world = WorldBuilder::new()
            .with_default_resources()
            .build()
            .expect("a world with no device attached builds infallibly");
        world.insert(terrain);
        if let Some(water) = water {
            world.insert(water);
        }
        world
    }

    /// How far under the ground something standing on it may reach, m.
    const SUNK: f32 = 2.0;

    /// The heights of what `object` spawns into `world`, and of the ground
    /// that holds it there. The world is then cleared.
    fn heights(world: &mut World, object: &LevelObject) -> Vec<f32> {
        let spawnable = object.to_spawnable();
        let materials = vec![MaterialId(0); spawnable.material_count()];
        let spawned = spawnable.spawn(world, &materials);
        world.maintain();
        let heights = {
            let positions = world.read_storage::<Position>();
            let anchored = world.read_storage::<TerrainAnchored>();
            let footings = (&anchored).join().flat_map(|held| held.footings());
            (&positions)
                .join()
                .map(|at| at.0.y)
                .chain(footings.flat_map(|footing| footing.points.iter().map(|p| p.y)))
                .collect()
        };
        world
            .delete_entities(&spawned)
            .expect("what was just spawned is there");
        heights
    }

    /// Whether `kind` starts in water, and so nowhere in a dry cave.
    fn swims(kind: &str) -> bool {
        ["Fish", "Turtle", "Shieldback"].contains(&kind)
    }

    /// Holds that the objects `placed` gives stand in the cave when their
    /// `pos` is its floor's, and on the hill over it when it has no height.
    pub(super) fn stand_where_they_are_put(placed: impl Fn(&str) -> Vec<LevelObject>) {
        let mut dry = cave("None");
        let mut flooded = cave("Some((ocean: Some((level: -11.0))))");
        let (x, z) = MIDDLE;
        for object in placed(&format!("({x}, {CAVE_FLOOR}, {z})")) {
            let kind = object.describe().kind;
            let world = if swims(kind) { &mut flooded } else { &mut dry };
            let heights = heights(world, &object);
            assert!(!heights.is_empty(), "no {kind} was spawned in the cave");
            assert!(
                heights
                    .iter()
                    .all(|y| (CAVE_FLOOR - SUNK..CAVE_ROOF).contains(y)),
                "a {kind} stands at {heights:?}, not in the cave"
            );
        }
        for object in placed(&format!("({x}, {z})")) {
            let kind = object.describe().kind;
            let heights = heights(&mut dry, &object);
            assert_eq!(heights.is_empty(), swims(kind), "{kind}: {heights:?}");
            assert!(
                heights.iter().all(|y| *y > -SUNK),
                "a {kind} stands at {heights:?}, not on the hill"
            );
        }
    }

    /// Two that are grown, not sculpted, and so are quick to make.
    #[test]
    fn a_plant_given_a_cave_floors_height_stands_in_the_cave() {
        stand_where_they_are_put(|pos| {
            ["Shrub", "Tree"]
                .map(|kind| ron::from_str(&format!("{kind}(pos: {pos})")).expect("a plant"))
                .into()
        });
    }
}

/// The same of every kind, which takes sculpting them all.
#[cfg(all(test, feature = "level_scenarios"))]
mod cave_scenarios {
    use super::tests::stand_where_they_are_put;
    use crate::fit_probe::catalogue_level;
    use crate::level::loader::parse_level;
    use crate::level::ObjectPlacement;

    /// `level`'s text with `spot` for every map position objects stand at:
    /// every `pos` of two numbers.
    fn with_spots(level: &str, spot: &str) -> String {
        let mut parts = level.split("pos: (");
        let mut moved = parts.next().unwrap_or_default().to_string();
        for part in parts {
            let (numbers, rest) = part.split_once(')').expect("a position closes");
            if numbers.matches(',').count() == 1 {
                moved += &format!("pos: {spot}{rest}");
            } else {
                moved += &format!("pos: ({numbers}){rest}");
            }
        }
        moved
    }

    /// Of every kind the catalogue level holds, which is every kind there is
    /// (`fit_probe::catalogue`), those that stand on the ground.
    #[test]
    fn every_kind_given_a_cave_floors_height_stands_in_the_cave() {
        let catalogue = std::fs::read_to_string(catalogue_level()).expect("the catalogue is there");
        stand_where_they_are_put(|pos| {
            let level = parse_level(&with_spots(&catalogue, pos)).expect("the catalogue parses");
            let spot = ron::from_str(pos).expect("a ground spot");
            let anchored = level.segments.into_iter().flat_map(|s| s.objects);
            anchored
                .filter(|object| match object.describe().placement {
                    ObjectPlacement::TerrainAnchored(at) => {
                        assert_eq!(at, spot, "a {} was not moved", object.describe().kind);
                        true
                    }
                    _ => false,
                })
                .collect()
        });
    }
}
