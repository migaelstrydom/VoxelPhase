//! Putting the room back as it began.
//!
//! ```text
//!   Level ──────────────────────────────────────────────────┐
//!   old World ── Renderer, ResourceManager, TextureManager ─┼─▶ GameWorld::assemble ─▶ new World
//!            ├── InputState (held keys, mouse capture) ─────┤
//!            ├── LevelFile (named in debug snapshots) ──────┘
//!            └── LevelProgress ─▶ the solids a death leaves ─▶ taken in the new World
//! ```
//!
//! The caller reads the level from its file again, so a room edited on disk
//! is the room the player gets back. Everything the level spawned is dropped
//! with the old world; the GPU context outlives it, and so, after a death,
//! do the solids the player keeps.

use specs::{Dispatcher, Entity, Join, World, WorldExt};

use crate::components::MaterialModulation;
use crate::core::error::{EngineError, EngineResult};
use crate::creature::{Collectable, Reward};
use crate::geometry::PlatonicSolid;
use crate::input::InputState;
use crate::level::Level;
use crate::objective::{Enclosed, LevelProgress};
use crate::rendering::material::SurfaceModulation;
use crate::rendering::renderer::Renderer;
use crate::resources::manager::ResourceManager;
use crate::resources::textures::TextureManager;
use crate::time::Time;

use super::debug_snapshot::LevelFile;
use super::game_world::GameWorld;
use super::spawners::spawn_camera;

/// Why the level begins again.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RestartCause {
    /// The player asked for it: everything is as it began.
    Asked,
    /// The player died: they keep the solids the level lets them
    /// (`Level::after_death`).
    Died,
}

/// Replace `world` and `dispatcher` with `level` as it begins, keeping the
/// renderer, the player's input and the level file's name.
///
/// An error leaves `world` without a scene, so it cannot be run on.
pub fn restart_level<'a, 'b>(
    world: &mut World,
    dispatcher: &mut Dispatcher<'a, 'b>,
    level: &Level,
    viewport: (u32, u32),
    cause: RestartCause,
) -> EngineResult<()> {
    // Wait until the GPU has finished every frame in flight: they read
    // buffers and textures that dropping the old world lets go of.
    {
        let renderer = world.read_resource::<Renderer>();
        unsafe { renderer.vulkan_context.device().device_wait_idle() }
            .map_err(|e| EngineError::InvalidState(format!("Failed to wait for idle: {}", e)))?;
    }

    let kept = match cause {
        RestartCause::Asked => Vec::new(),
        RestartCause::Died => level
            .after_death
            .solids_kept(&world.read_resource::<LevelProgress>()),
    };
    let mut old = std::mem::replace(world, World::new());
    let (mut renderer, resource_manager, texture_manager) = take_gpu_context(&mut old)?;
    let input = old.remove::<InputState>();
    let level_file = old.remove::<LevelFile>();
    drop(old);
    renderer.forget_scene();

    let GameWorld {
        world: mut fresh,
        dispatcher: fresh_dispatcher,
        player,
    } = GameWorld::assemble(renderer, resource_manager, texture_manager, level)?;
    spawn_camera(
        &mut fresh,
        player,
        level.opening_view,
        viewport.0,
        viewport.1,
    );
    take_kept_solids(&mut fresh, &kept);
    if let Some(input) = input {
        fresh.insert(input);
    }
    if let Some(level_file) = level_file {
        fresh.insert(level_file);
    }
    // Loading took time the first frame should not be handed.
    fresh.write_resource::<Time>().restart();

    *world = fresh;
    *dispatcher = fresh_dispatcher;
    Ok(())
}

/// Take the solids of the `kept` kinds out of a level just begun, as if the
/// player had walked into them, and leave them kept.
fn take_kept_solids(world: &mut World, kept: &[PlatonicSolid]) {
    let taken: Vec<(Entity, PlatonicSolid)> = {
        let collectables = world.read_storage::<Collectable>();
        (&world.entities(), &collectables)
            .join()
            .filter_map(|(entity, collectable)| match collectable.reward {
                Reward::Solid(kind) if kept.contains(&kind) => Some((entity, kind)),
                _ => None,
            })
            .collect()
    };
    for (entity, kind) in taken {
        world.write_resource::<LevelProgress>().take_solid(kind);
        put_out(world, entity);
        // The join gave it, so it is there to delete.
        let _ = world.delete_entity(entity);
    }
    world.write_resource::<LevelProgress>().keep_solids();
}

/// Put out the glow of whatever `solid` is shut inside: it holds nothing.
fn put_out(world: &mut World, solid: Entity) {
    let holder = world.read_storage::<Enclosed>().get(solid).copied();
    if let Some(Enclosed { within }) = holder {
        let dark = MaterialModulation(SurfaceModulation::emissive(0.0));
        let _ = world
            .write_storage::<MaterialModulation>()
            .insert(within, dark);
    }
}

/// The GPU context out of a world that is about to be dropped.
fn take_gpu_context(
    world: &mut World,
) -> EngineResult<(Renderer, ResourceManager, TextureManager)> {
    let missing = |what: &str| EngineError::InvalidState(format!("World has no {}", what));
    Ok((
        world
            .remove::<Renderer>()
            .ok_or_else(|| missing("Renderer"))?,
        world
            .remove::<ResourceManager>()
            .ok_or_else(|| missing("ResourceManager"))?,
        world
            .remove::<TextureManager>()
            .ok_or_else(|| missing("TextureManager"))?,
    ))
}

#[cfg(test)]
mod tests {
    use specs::Builder;

    use super::*;

    /// The solids kept are gone from the new level and count as taken; the
    /// rest, and its scrolls, stand.
    #[test]
    fn kept_solids_are_taken_from_the_level_as_it_begins() {
        let mut world = World::new();
        world.register::<Collectable>();
        world.register::<Enclosed>();
        world.register::<MaterialModulation>();
        let mut progress = LevelProgress::default();
        for _ in 0..2 {
            progress.add_solid();
        }
        world.insert(progress);
        for collectable in [
            Collectable::solid(PlatonicSolid::Cube, 1.0),
            Collectable::solid(PlatonicSolid::Tetrahedron, 1.0),
            Collectable::scroll(1.0),
        ] {
            world.create_entity().with(collectable).build();
        }
        let holders: Vec<Entity> = {
            let solids: Vec<Entity> = (&world.entities(), &world.read_storage::<Collectable>())
                .join()
                .map(|(entity, _)| entity)
                .take(2)
                .collect();
            solids
                .into_iter()
                .map(|solid| {
                    let within = world.create_entity().build();
                    let _ = world
                        .write_storage::<Enclosed>()
                        .insert(solid, Enclosed { within });
                    within
                })
                .collect()
        };

        take_kept_solids(&mut world, &[PlatonicSolid::Cube]);

        assert_eq!(world.read_storage::<Collectable>().join().count(), 2);
        let glows = world.read_storage::<MaterialModulation>();
        let put_out: Vec<bool> = holders.iter().map(|&e| glows.contains(e)).collect();
        assert_eq!(put_out, [true, false], "only what held the kept solid");
        let progress = world.read_resource::<LevelProgress>();
        assert_eq!(progress.solids_outstanding(), 1);
        assert_eq!(progress.solids_kept(), [PlatonicSolid::Cube]);
    }
}
