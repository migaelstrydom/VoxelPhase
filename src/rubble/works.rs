//! Working out what a blast's rubble is while its crater is being meshed.
//!
//! ```text
//!   ExplosionSystem ──RubbleWorks::begin(cut)──▶ a job on the works' threads:
//!        │                                         Ejector::eject
//!        ▼                                         RubblePlanner::plan
//!   RubbleInMaking, waits with the blast's aftermath     │
//!        │                                               │
//!        └── RubbleSpawnSystem: RubbleInMaking::finish ◀─┘
//! ```
//!
//! None of it asks anything of the world, only of what was cut, so it needs
//! no frame of its own. The works have threads of their own: on the pool the
//! systems share, a system waiting on its own parallel work could pick a
//! blast's rubble up meanwhile, and hold its frame up by all of it.

use std::sync::mpsc::{channel, Receiver};
use std::sync::Mutex;

use rayon::{ThreadPool, ThreadPoolBuilder};

use super::ejecta::{Ejected, Ejector};
use super::spawn::{Cut, Piece, RubblePlanner};

/// Threads the works run on: a blast that cuts a good deal loose shapes its
/// pieces in parallel, and blasts close together are worked on side by side.
const THREADS: usize = 4;

/// What one blast makes: shaped, meshed and launched, not yet in the world.
pub struct Rubble {
    /// Chunks of what the crater dug out.
    pub ejecta: Vec<Ejected>,
    /// What became of the fragments cut loose.
    pub pieces: Vec<Piece>,
}

impl Rubble {
    /// The rubble of `cut`, the `nth` blast of its level: each blast throws
    /// its own way, and the same way whenever it is played again.
    fn of(cut: Cut, nth: u64) -> Self {
        Self {
            ejecta: Ejector::for_blast(nth).eject(&cut.excavation),
            pieces: RubblePlanner::for_blast(nth).plan(cut),
        }
    }
}

/// Rubble being worked out.
pub struct RubbleInMaking(Mutex<Receiver<Rubble>>);

impl RubbleInMaking {
    /// The rubble, waiting for what is left of the work.
    pub fn finish(self) -> Rubble {
        self.0
            .into_inner()
            .expect("nothing locks it")
            .recv()
            .expect("the works send what they make")
    }
}

/// Makes each blast's rubble off the frame.
pub struct RubbleWorks {
    threads: ThreadPool,
    /// Blasts begun.
    blasts: u64,
}

impl Default for RubbleWorks {
    fn default() -> Self {
        Self {
            threads: ThreadPoolBuilder::new()
                .num_threads(THREADS)
                .thread_name(|n| format!("rubble-{n}"))
                .build()
                .expect("threads for the rubble works"),
            blasts: 0,
        }
    }
}

impl RubbleWorks {
    /// Start on the rubble of `cut`; `None` if it cut nothing.
    pub fn begin(&mut self, cut: Cut) -> Option<RubbleInMaking> {
        if cut.is_empty() {
            return None;
        }
        let nth = self.blasts;
        self.blasts += 1;
        let (send, made) = channel();
        self.threads.spawn(move || {
            // Nobody is left to take it if the level has ended meanwhile.
            let _ = send.send(Rubble::of(cut, nth));
        });
        Some(RubbleInMaking(Mutex::new(made)))
    }
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use nalgebra::Point3;

    use super::*;
    use crate::perf::Ground;
    use crate::physics::PhysicsImpulse;
    use crate::terrain::BlastConfig;

    /// Blasts worked on side by side come to what each comes to alone, and
    /// two alike do not throw alike.
    #[test]
    fn blasts_worked_on_together_come_out_as_alone() {
        let ground = Ground::load(Path::new("levels/test_arena.level.ron"), (0.0, 29.0)).unwrap();
        let cut = || {
            let mut terrain = ground.fresh_terrain();
            let y = terrain.mesh_surface_height_at(0.0, 29.0).unwrap();
            let centre = Point3::new(0.0, y, 29.0);
            Cut::new(
                PhysicsImpulse::radial(centre, 6.0, 100.0),
                terrain.detonate(centre, &BlastConfig::default()),
            )
        };
        let throws = |rubble: Rubble| -> Vec<_> {
            rubble
                .ejecta
                .iter()
                .map(|chunk| (chunk.flight.position, chunk.flight.velocity))
                .collect()
        };
        let mut works = RubbleWorks::default();
        let making: Vec<_> = (0..4).map(|_| works.begin(cut()).unwrap()).collect();
        let made: Vec<_> = making.into_iter().map(|m| throws(m.finish())).collect();
        for (nth, together) in made.iter().enumerate() {
            assert!(!together.is_empty());
            assert_eq!(*together, throws(Rubble::of(cut(), nth as u64)));
        }
        assert_ne!(made[0], made[1]);
    }
}
