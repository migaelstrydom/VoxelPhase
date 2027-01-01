//! A fizzle under way.

use nalgebra::Point3;
use rand::Rng;
use specs::{Component, VecStorage};

use super::look;
use crate::particles::ParticlePool;

/// A charge going out at a place. It is only seen: it moves nothing and marks
/// nothing.
///
/// That is why no ripple spreads where its bubbles come up. Floating bodies
/// ride the ripples (`WaterQuery::sample`), so one would shove whatever floats
/// there.
#[derive(Component, Debug)]
#[storage(VecStorage)]
pub struct Fizzle {
    /// Where the charge lay.
    at: Point3<f32>,
    /// Seconds since it went out.
    age: f32,
    /// Bubbles let go so far.
    bubbles: u32,
    /// Flecks they have left on the surface so far.
    flecks: u32,
}

/// Whether a fizzle has more to show.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FizzleState {
    /// Bubbles are still to be let go, or to come up.
    Running,
    /// Its puff is up: nothing more comes of it.
    Finished,
}

impl Fizzle {
    /// A charge going out at `at`.
    pub fn new(at: Point3<f32>) -> Self {
        Self {
            at,
            age: 0.0,
            bubbles: 0,
            flecks: 0,
        }
    }

    /// Where the charge lay.
    pub fn at(&self) -> Point3<f32> {
        self.at
    }

    /// Show `dt` more seconds of it, under water whose surface over it is at
    /// `surface`; with no water over it, it goes out in a puff at once.
    pub fn step(
        &mut self,
        dt: f32,
        surface: Option<f32>,
        pool: &mut ParticlePool,
        rng: &mut impl Rng,
    ) -> FizzleState {
        self.age += dt;
        let Some(surface) = surface.filter(|&surface| surface > self.at.y) else {
            look::puff(self.at, pool, rng);
            return FizzleState::Finished;
        };
        let due = look::bubbles_by(self.age);
        for _ in self.bubbles..due {
            pool.spawn(look::rising(self.at, surface, rng));
        }
        self.bubbles = due;

        let depth = surface - self.at.y;
        let over = Point3::new(self.at.x, surface, self.at.z);
        // The surface moves, and with it how many are due: none is taken back.
        let broken = look::flecks_by(self.age, depth).max(self.flecks);
        for _ in self.flecks..broken {
            pool.spawn(look::breaking(over, rng));
        }
        self.flecks = broken;

        if self.age < look::puff_after(depth) {
            return FizzleState::Running;
        }
        look::puff(over, pool, rng);
        FizzleState::Finished
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 60.0;

    /// Run a fizzle at the origin to its end, and say how long it took and the
    /// highest any particle was while it ran.
    fn run(surface: Option<f32>, dt: f32) -> (f32, f32, ParticlePool) {
        let mut fizzle = Fizzle::new(Point3::origin());
        let mut pool = ParticlePool::new(1000);
        let mut rng = rand::thread_rng();
        let (mut seconds, mut highest) = (0.0, f32::NEG_INFINITY);
        loop {
            seconds += dt;
            assert!(seconds < 10.0, "it never ended");
            let state = fizzle.step(dt, surface, &mut pool, &mut rng);
            if state == FizzleState::Finished {
                return (seconds, highest, pool);
            }
            pool.update(dt, 9.81);
            highest = pool
                .particles()
                .iter()
                .map(|p| p.position.y)
                .fold(highest, f32::max);
        }
    }

    /// The bubbles stay under the surface, and the puff waits for them, but
    /// never long: out of deep water they come up faster.
    #[test]
    fn bubbles_come_up_to_the_surface_and_then_it_puffs() {
        for depth in [0.3, 2.0, 15.0] {
            let (seconds, highest, _) = run(Some(depth), DT);
            assert!(
                highest < depth + 0.15,
                "a bubble at {highest} m in {depth} m"
            );
            assert!(
                highest > 0.5 * depth,
                "none came up: {highest} m of {depth}"
            );
            assert!(seconds < 1.5, "{depth} m down it took {seconds} s");
        }
    }

    /// However long the frames are, it shows as much.
    #[test]
    fn a_slow_frame_shows_as_many_bubbles() {
        let (_, _, smooth) = run(Some(0.3), 1.0 / 144.0);
        let (_, _, slow) = run(Some(0.3), 0.5);
        assert!(slow.count() >= smooth.count(), "the slow frame lost some");
    }

    #[test]
    fn out_of_the_water_it_only_puffs() {
        let (seconds, _, pool) = run(None, DT);
        assert_eq!(seconds, DT);
        assert!(pool.count() > 0);
    }
}
