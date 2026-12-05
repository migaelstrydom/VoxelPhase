//! How much sculpting a run has done: how many sculptures and how long they
//! took, summed over every thread, so a caller can tell what a stretch of
//! work spent sculpting; and how many were sculpted on the thread asking.

use std::cell::Cell;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

static SCULPTED: AtomicU64 = AtomicU64::new(0);
static NANOS: AtomicU64 = AtomicU64::new(0);

thread_local! {
    static ON_THIS_THREAD: Cell<u64> = const { Cell::new(0) };
}

/// Sculpting done since the run began.
#[derive(Clone, Copy, Debug, Default)]
pub struct SculptTally {
    /// Sculptures sculpted.
    pub sculpted: u64,
    /// Their time summed, each from start to finish.
    pub took: Duration,
}

impl SculptTally {
    /// The run's sculpting so far.
    pub fn now() -> Self {
        Self {
            sculpted: SCULPTED.load(Ordering::Relaxed),
            took: Duration::from_nanos(NANOS.load(Ordering::Relaxed)),
        }
    }

    /// How many sculptures this thread has sculpted, whatever else others
    /// sculpt meanwhile.
    pub fn on_this_thread() -> u64 {
        ON_THIS_THREAD.get()
    }

    /// What was sculpted between `earlier` and this.
    pub fn since(self, earlier: Self) -> Self {
        Self {
            sculpted: self.sculpted - earlier.sculpted,
            took: self.took.saturating_sub(earlier.took),
        }
    }
}

/// Counts one sculpture that took `took`.
pub(super) fn count(took: Duration) {
    SCULPTED.fetch_add(1, Ordering::Relaxed);
    NANOS.fetch_add(took.as_nanos() as u64, Ordering::Relaxed);
    ON_THIS_THREAD.set(ON_THIS_THREAD.get() + 1);
}
