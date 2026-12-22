//! What a blast does to the world around it, once the ground shows it.
//!
//! ```text
//!   ExplosionSystem ──detonate──▶ voxels carved
//!        │ Aftermath { shove, what was cut, the carve }
//!        ▼
//!   TerrainUpdateSystem, a stage a frame ──▶ the surface shows the carve
//!        │
//!        ▼
//!   AftermathSystem ──▶ the shove, for the next physics step
//!                   ──▶ what was cut loose, as rubble
//!                   ──▶ stains scraped off with their ground
//! ```
//!
//! They wait together. Rubble put into the world sooner would start inside
//! the ground it was cut from, and a shove given sooner would miss the rubble
//! and spend itself on what the lost ground still holds.

use nalgebra::Point3;
use specs::{Read, System, Write};

use crate::physics::{PhysicsImpulse, PhysicsImpulseQueue};
use crate::rubble::RubbleQueue;
use crate::stains::Stains;
use crate::terrain::{Blasted, TerrainWorld};

/// One blast, waiting for its ground.
pub struct Aftermath {
    pub centre: Point3<f32>,
    /// The furthest its crater can reach, m.
    pub reach: f32,
    pub shove: PhysicsImpulse,
    /// What it did to the terrain; `None` in a world without any.
    pub blasted: Option<Blasted>,
}

impl Aftermath {
    /// Whether `terrain` shows everything the blast carved.
    fn is_due(&self, terrain: Option<&TerrainWorld>) -> bool {
        let carve = self.blasted.as_ref().and_then(|blasted| blasted.carve);
        match (carve, terrain) {
            (Some(carve), Some(terrain)) => terrain.has_surfaced(carve),
            _ => true,
        }
    }
}

/// Blasts whose ground has yet to be remeshed.
#[derive(Default)]
pub struct AftermathQueue {
    waiting: Vec<Aftermath>,
}

impl AftermathQueue {
    pub fn push(&mut self, aftermath: Aftermath) {
        self.waiting.push(aftermath);
    }

    /// Take out the blasts whose ground `terrain` shows, oldest first.
    fn take_due(&mut self, terrain: Option<&TerrainWorld>) -> Vec<Aftermath> {
        let (due, waiting) = std::mem::take(&mut self.waiting)
            .into_iter()
            .partition(|aftermath| aftermath.is_due(terrain));
        self.waiting = waiting;
        due
    }
}

/// Lets each blast loose on the world on the frame its crater appears.
pub struct AftermathSystem;

impl<'a> System<'a> for AftermathSystem {
    type SystemData = (
        Option<Read<'a, TerrainWorld>>,
        Write<'a, AftermathQueue>,
        Write<'a, PhysicsImpulseQueue>,
        Write<'a, RubbleQueue>,
        Write<'a, Stains>,
    );

    fn run(
        &mut self,
        (terrain, mut queue, mut impulses, mut rubble, mut stains): Self::SystemData,
    ) {
        let terrain = terrain.as_deref();
        for blast in queue.take_due(terrain) {
            impulses.push(blast.shove);
            if let Some(terrain) = terrain {
                stains.scrape(blast.centre, blast.reach, terrain);
            }
            if let Some(blasted) = blast.blasted {
                rubble.push_blast(blast.shove, blasted);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use nalgebra::Vector3;
    use specs::{RunNow, World, WorldExt};

    use super::*;
    use crate::perf::Ground;
    use crate::stains::{StainKind, Stroke};
    use crate::terrain::BlastConfig;

    /// A blast on open ground does nothing to the world until its crater is
    /// there, and then does all of it at once.
    #[test]
    fn a_blast_waits_for_its_crater() {
        let ground = Ground::load(Path::new("levels/test_arena.level.ron"), (0.0, 29.0)).unwrap();
        let mut terrain = ground.fresh_terrain();
        let y = terrain.mesh_surface_height_at(0.0, 29.0).unwrap();
        let centre = Point3::new(0.0, y, 29.0);
        let blast = BlastConfig::default();

        let mut stains = Stains::default();
        stains.add(Stroke::dab(
            centre,
            Vector3::y_axis(),
            0.3,
            StainKind::Cherry,
            1.0,
        ));
        let shove = PhysicsImpulse::radial(centre, 6.0, 100.0);
        let mut queue = AftermathQueue::default();
        queue.push(Aftermath {
            centre,
            reach: blast.max_radius,
            shove,
            blasted: Some(terrain.detonate(centre, &blast)),
        });

        let mut world = World::new();
        world.insert(queue);
        world.insert(stains);
        world.insert(PhysicsImpulseQueue::default());
        world.insert(RubbleQueue::default());
        world.insert(terrain);

        for stage in 0..3 {
            world.write_resource::<TerrainWorld>().update_in_stages();
            AftermathSystem.run_now(&world);
            let crater = world
                .read_resource::<TerrainWorld>()
                .mesh_surface_height_at(0.0, 29.0)
                .is_none_or(|surface| surface < y - 0.5);
            let shoves = world
                .write_resource::<PhysicsImpulseQueue>()
                .drain()
                .count();
            let cuts = world.write_resource::<RubbleQueue>().drain().count();
            let marks = world.read_resource::<Stains>().iter().count();
            let expected = if stage == 2 {
                (true, 1, 1, 0)
            } else {
                (false, 0, 0, 1)
            };
            assert_eq!((crater, shoves, cuts, marks), expected, "stage {stage}");
        }
    }
}
