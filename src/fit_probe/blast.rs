//! A grenade set off in a spawned level and played out until what it broke
//! lies still, with the object each piece came off.

use std::time::Instant;

use nalgebra::Point3;
use rustc_hash::FxHashMap;
use specs::{Entity, Join, World, WorldExt};

use crate::app::breakage;
use crate::components::RigidBodyComponent;
use crate::debug::DebugLines;
use crate::explosion::Explosion;
use crate::flinders::Flinder;
use crate::fracture::PieceSplits;
use crate::level_check::is_at_rest;
use crate::physics::{PhysicsImpulseQueue, SequentialStepper, Stepper};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;

/// A frame of the game, s.
const FRAME: f32 = 1.0 / 60.0;
/// The physics step, s, and the most of them a frame takes, as in the game.
const STEP: f32 = 1.0 / 240.0;
const MOST_STEPS: u32 = 12;
/// Longest a blast is played out, s.
const PLAY_SECONDS: f32 = 30.0;
/// How many frames everything must lie still for a blast to be over.
const STILL_FRAMES: u32 = 30;

/// What a grenade made of a level.
#[derive(Debug, Clone, Copy)]
pub struct Aftermath {
    pub at: Point3<f32>,
    /// Bodies that came off something.
    pub pieces: usize,
    /// Pieces too small for a body, flown as flinders.
    pub flinders: usize,
    /// Simulated seconds until everything lay still, if it did in time.
    pub still_after: Option<f32>,
    /// What the physics step of the blast's own frame cost, s.
    pub blast_physics_seconds: f64,
    /// What the break pipeline cost on that frame, s.
    pub blast_break_seconds: f64,
    /// The costliest physics step of any later frame, s.
    pub worst_physics_seconds: f64,
}

/// Which object each loose piece came off.
#[derive(Debug, Default)]
pub(super) struct Lineage {
    came_off: FxHashMap<Entity, Entity>,
}

impl Lineage {
    /// The object `entity` came off, however many breaks ago; itself if it
    /// came off nothing.
    pub fn root(&self, entity: Entity) -> Entity {
        self.came_off.get(&entity).copied().unwrap_or(entity)
    }

    fn record(&mut self, splits: &PieceSplits) {
        for split in splits.iter() {
            let root = self.root(split.from);
            self.came_off.insert(split.piece, root);
        }
    }
}

/// Sets off a grenade at each of `blasts` in turn, each played out before
/// the next: what each made, and the object every loose piece came off.
///
/// The ground is left as it was: a blast shoves and breaks objects and
/// carves nothing. Nothing floats either, so it is not for objects in water.
pub(super) fn set_off_each(world: &mut World, blasts: &[Point3<f32>]) -> (Vec<Aftermath>, Lineage) {
    let mut lineage = Lineage::default();
    if blasts.is_empty() {
        return (Vec::new(), lineage);
    }
    breakage::register(world);
    let aftermaths = blasts
        .iter()
        .map(|&at| set_off(world, at, &mut lineage))
        .collect();
    (aftermaths, lineage)
}

/// Sets off a grenade at `at` and plays `world` on, each frame's physics
/// followed by the break pipeline, until everything lies still.
fn set_off(world: &mut World, at: Point3<f32>, lineage: &mut Lineage) -> Aftermath {
    let flinders_before = world.read_storage::<Flinder>().join().count();
    world
        .write_resource::<PhysicsImpulseQueue>()
        .push(Explosion::new(at).physics_impulse());

    let mut aftermath = Aftermath {
        at,
        pieces: 0,
        flinders: 0,
        still_after: None,
        blast_physics_seconds: 0.0,
        blast_break_seconds: 0.0,
        worst_physics_seconds: 0.0,
    };
    let mut stepper = SequentialStepper::new(STEP, MOST_STEPS);
    let mut lines = DebugLines::default();
    let (mut elapsed, mut still_frames, mut first) = (0.0, 0, true);
    while elapsed < PLAY_SECONDS {
        let stepped = Instant::now();
        {
            let impulses: Vec<_> = world
                .write_resource::<PhysicsImpulseQueue>()
                .drain()
                .collect();
            let terrain = world.read_resource::<TerrainWorld>();
            let mut physics = world.write_resource::<PhysicsResource>();
            stepper.step(
                &mut physics.world,
                FRAME,
                &*terrain,
                &impulses,
                &[],
                &mut lines,
            );
        }
        lines.clear();
        let physics_seconds = stepped.elapsed().as_secs_f64();

        let broken = Instant::now();
        breakage::run(world);
        let splits = world.read_resource::<PieceSplits>();
        lineage.record(&splits);
        aftermath.pieces += splits.iter().count();
        drop(splits);
        if first {
            aftermath.blast_physics_seconds = physics_seconds;
            aftermath.blast_break_seconds = broken.elapsed().as_secs_f64();
            first = false;
        } else {
            aftermath.worst_physics_seconds = aftermath.worst_physics_seconds.max(physics_seconds);
        }

        elapsed += FRAME;
        let physics = world.read_resource::<PhysicsResource>();
        let still = world
            .read_storage::<RigidBodyComponent>()
            .join()
            .all(|body| is_at_rest(&physics.world, body.0));
        still_frames = if still { still_frames + 1 } else { 0 };
        if still_frames >= STILL_FRAMES {
            aftermath.still_after = Some(elapsed);
            break;
        }
    }
    aftermath.flinders = world.read_storage::<Flinder>().join().count() - flinders_before;
    aftermath
}

#[cfg(test)]
mod tests {
    use specs::Builder;

    use super::*;
    use crate::fracture::PieceSplit;

    #[test]
    fn a_piece_of_a_piece_came_off_the_first_object() {
        let mut world = World::new();
        let [object, piece, chip, other] = [(); 4].map(|()| world.create_entity().build());
        let mut lineage = Lineage::default();
        for (from, piece) in [(object, piece), (piece, chip)] {
            let mut splits = PieceSplits::default();
            splits.push(PieceSplit { from, piece });
            lineage.record(&splits);
        }
        assert_eq!(lineage.root(chip), object);
        assert_eq!(lineage.root(piece), object);
        assert_eq!(lineage.root(object), object);
        assert_eq!(lineage.root(other), other);
    }
}
