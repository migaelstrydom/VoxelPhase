//! Threads that work through several queues of tiny jobs together.
//!
//! A job is a fraction of a microsecond, far less than handing one to the
//! thread pool costs. A team is handed to the pool once and stays awake until
//! the last job, each thread with a queue of its own:
//!
//! ```text
//!   thread 0 ── holds queue 0 ──▶ job, job, (not ready: do a later one), job, ...
//!   thread 1 ── holds queue 1 ──▶ job, job, ...
//!   thread 2 ── not started yet:  queue 2 is free, and whoever next has to
//!                                 wait goes and works on it instead
//! ```
//!
//! A thread the pool is slow to send, or never sends, holds nobody up: one
//! thread alone gets through every queue.

use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};

/// How many jobs past the first one left a thread looks through for one that
/// is ready. At most the bits of a `u64`, less one.
const AHEAD: usize = 63;

/// Looks through a queue with no job ready before looking for a free queue.
const LOOKS_BEFORE_LEAVING: u32 = 4;

/// Looks through it before offering the core to something else each time.
const LOOKS_BEFORE_YIELDING: u32 = 1 << 10;

/// The jobs a team does: every job of every queue once in each of a number of
/// rounds. A thread takes a queue's jobs in order while they are ready and
/// skips past one that is not, so only [`Jobs::is_ready`] says what must come
/// before what, a job's own earlier rounds included.
pub(crate) trait Jobs: Sync {
    /// How many jobs `queue` has in a round.
    fn len(&self, queue: usize) -> usize;
    /// How many rounds there are.
    fn rounds(&self) -> u32;
    /// Whether job `index` of `queue` may be done yet in `round`. Among the
    /// first jobs left in each queue there must always be one that may.
    fn is_ready(&self, queue: usize, index: usize, round: u32) -> bool;
    fn run(&self, queue: usize, index: usize, round: u32);
}

/// Do every job of `queues` queues, on up to a thread of the pool for each,
/// this one among them.
pub(crate) fn run_queues(queues: usize, jobs: &impl Jobs) {
    let team = Team {
        queues: (0..queues).map(|_| Queue::default()).collect(),
        panicked: AtomicBool::new(false),
        jobs,
    };
    rayon::scope(|scope| {
        for own in 1..queues.min(rayon::current_num_threads()) {
            let team = &team;
            scope.spawn(move |_| team.take_part(own));
        }
        team.take_part(0);
    });
}

/// How far a queue has got. Alone on its cache lines, because its holder
/// writes to it after every job.
#[derive(Debug, Default)]
#[repr(align(128))]
struct Queue {
    /// Whether a thread is working on it.
    held: AtomicBool,
    /// The first job not done, counted through every round. Only the thread
    /// holding the queue changes it.
    next: AtomicUsize,
    /// Which of the jobs from there on are done, a bit each. As `next`.
    done_ahead: AtomicU64,
}

/// What the threads of a team share.
struct Team<'a, J> {
    queues: Vec<Queue>,
    /// Whether a thread panicked, whose jobs will never be done.
    panicked: AtomicBool,
    jobs: &'a J,
}

impl<J: Jobs> Team<'_, J> {
    /// Work until every queue is done or held by another thread. A queue let
    /// go of unfinished is let go of by a thread that is still looking.
    fn take_part(&self, own: usize) {
        let _panic = TellIfPanicking(&self.panicked);
        let mut held = self.take_free(own);
        while let Some(queue) = held {
            held = self.work_on(queue).or_else(|| self.take_free(own));
        }
    }

    /// Hold a free queue with jobs left, if there is one, `first` for choice.
    fn take_free(&self, first: usize) -> Option<usize> {
        let count = self.queues.len();
        (0..count)
            .map(|k| (first + k) % count)
            .find(|queue| self.take(*queue))
    }

    /// How many jobs a queue has, through every round.
    fn jobs_of(&self, queue: usize) -> usize {
        self.jobs.len(queue) * self.jobs.rounds() as usize
    }

    fn take(&self, queue: usize) -> bool {
        let Queue { held, next, .. } = &self.queues[queue];
        let left = || next.load(Ordering::Relaxed) < self.jobs_of(queue);
        if held.load(Ordering::Relaxed) || !left() || held.swap(true, Ordering::Acquire) {
            return false;
        }
        // It may have been finished between the look and the taking.
        if !left() {
            held.store(false, Ordering::Release);
            return false;
        }
        true
    }

    /// Do the jobs of a queue this thread holds, then let go of it. Returns
    /// the queue it holds instead, if it left this one waiting for that.
    fn work_on(&self, queue: usize) -> Option<usize> {
        let Queue {
            held,
            next,
            done_ahead,
        } = &self.queues[queue];
        let (len, count) = (self.jobs.len(queue), self.jobs_of(queue));
        let mut first = next.load(Ordering::Relaxed);
        let mut done = done_ahead.load(Ordering::Relaxed);
        // The same place as `first`: which of the queue's jobs, and the round.
        let (mut index, mut round) = (first % len, (first / len) as u32);
        let mut looks = 0;
        while first < count {
            let place = |ahead: usize| {
                let (mut index, mut round) = (index + ahead, round);
                while index >= len {
                    index -= len;
                    round += 1;
                }
                (index, round)
            };
            let ready = (0..=AHEAD.min(count - 1 - first)).find(|ahead| {
                let (index, round) = place(*ahead);
                done & (1 << ahead) == 0 && self.jobs.is_ready(queue, index, round)
            });
            if let Some(ahead) = ready {
                let (at, in_round) = place(ahead);
                self.jobs.run(queue, at, in_round);
                done |= 1 << ahead;
                let finished = done.trailing_ones();
                first += finished as usize;
                (index, round) = place(finished as usize);
                done = done.checked_shr(finished).unwrap_or(0);
                looks = 0;
                continue;
            }

            if self.panicked.load(Ordering::Relaxed) {
                return None;
            }
            looks += 1;
            if looks % LOOKS_BEFORE_LEAVING == 0 {
                if let Some(other) = self.take_free(queue) {
                    next.store(first, Ordering::Relaxed);
                    done_ahead.store(done, Ordering::Relaxed);
                    held.store(false, Ordering::Release);
                    return Some(other);
                }
            }
            if looks < LOOKS_BEFORE_YIELDING {
                std::hint::spin_loop();
            } else {
                std::thread::yield_now();
            }
        }
        next.store(first, Ordering::Relaxed);
        held.store(false, Ordering::Release);
        None
    }
}

/// Sends the rest of the team home if this thread panics: they may be waiting
/// for a job it was to do.
struct TellIfPanicking<'a>(&'a AtomicBool);

impl Drop for TellIfPanicking<'_> {
    fn drop(&mut self) {
        if std::thread::panicking() {
            self.0.store(true, Ordering::Relaxed);
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::AtomicU32;

    use super::*;

    const QUEUES: usize = 4;
    const LEN: usize = 100;
    const ROUNDS: u32 = 50;

    /// Queues in which each job waits for the one before it in the next queue
    /// round, so that threads are for ever waiting for each other.
    struct Ring {
        /// How often each job of each queue has been done.
        done: Vec<Vec<AtomicU32>>,
        /// The queue, job and round to panic at.
        panics_at: Option<(usize, usize, u32)>,
    }

    impl Ring {
        fn new(panics_at: Option<(usize, usize, u32)>) -> Self {
            let queue = || (0..LEN).map(|_| AtomicU32::new(0)).collect();
            Self {
                done: (0..QUEUES).map(|_| queue()).collect(),
                panics_at,
            }
        }

        fn times(&self, queue: usize, index: usize) -> u32 {
            self.done[queue % QUEUES][index].load(Ordering::Acquire)
        }
    }

    impl Jobs for Ring {
        fn len(&self, _: usize) -> usize {
            LEN
        }

        fn rounds(&self) -> u32 {
            ROUNDS
        }

        fn is_ready(&self, queue: usize, index: usize, round: u32) -> bool {
            let before = match index {
                0 => round == 0 || self.times(queue + 1, LEN - 1) >= round,
                _ => self.times(queue + 1, index - 1) > round,
            };
            before && self.times(queue, index) == round
        }

        fn run(&self, queue: usize, index: usize, round: u32) {
            assert!(self.panics_at != Some((queue, index, round)), "a bad job");
            assert_eq!(self.times(queue, index), round, "out of turn");
            self.done[queue][index].store(round + 1, Ordering::Release);
        }
    }

    fn assert_all_done(ring: &Ring) {
        let mut times = ring.done.iter().flatten();
        assert!(times.all(|times| times.load(Ordering::Relaxed) == ROUNDS));
    }

    #[test]
    fn queues_that_wait_for_each_other_all_get_done() {
        let ring = Ring::new(None);
        run_queues(QUEUES, &ring);
        assert_all_done(&ring);
    }

    #[test]
    fn one_thread_alone_does_every_queue() {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(1).build();
        let ring = Ring::new(None);
        pool.unwrap().install(|| run_queues(QUEUES, &ring));
        assert_all_done(&ring);
    }

    #[test]
    #[should_panic]
    fn a_panic_ends_the_work_for_everyone() {
        run_queues(QUEUES, &Ring::new(Some((2, 70, 7))));
    }
}
