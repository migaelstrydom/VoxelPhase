//! Sculptures made once a run and shared: one per key, for a look that
//! depends on a level's parameters (a size, a variant). A look that does
//! not is a `static OnceLock<Sculpted>`.

use std::hash::Hash;
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};

use rustc_hash::FxHashMap;

use super::describe::Sculpture;
use super::sculpted::Sculpted;

/// Sculptures made, by key.
pub type SculptCache<K> = MadeOnce<K, Sculpted>;

impl<K: Eq + Hash + Clone> SculptCache<K> {
    /// The sculpture kept for `key`, described with `describe` and sculpted
    /// the first time it is asked for.
    pub fn get(&self, key: K, describe: impl FnOnce() -> Sculpture) -> Arc<Sculpted> {
        self.get_or_make(key, || describe().sculpt())
    }
}

/// Things made once a run and shared, by key: sculptures, and what is worked
/// out from one.
pub struct MadeOnce<K, V> {
    /// Each key's, made or being made.
    made: Mutex<Kept<K, V>>,
}

/// What each key has, or will have once made.
type Kept<K, V> = FxHashMap<K, Arc<OnceLock<Arc<V>>>>;

impl<K: Eq + Hash, V> MadeOnce<K, V> {
    pub fn new() -> Self {
        Self {
            made: Mutex::new(FxHashMap::default()),
        }
    }

    /// What is kept for `key`, made with `make` the first time it is asked
    /// for. Made outside the map's lock, so two keys are made at once; a
    /// thread asking for a key another is making waits for it.
    ///
    /// Not so a rayon worker, which neither waits for another nor has another
    /// wait for it: `make` may itself run in parallel, and a worker waiting
    /// inside it may take up a job that asks for the same key. Workers that
    /// ask at once each make their own, and the first kept is the one shared.
    pub fn get_or_make(&self, key: K, make: impl FnOnce() -> V) -> Arc<V>
    where
        K: Clone,
    {
        let cell = self.lock().entry(key.clone()).or_default().clone();
        if rayon::current_thread_index().is_none() {
            return cell.get_or_init(|| Arc::new(make())).clone();
        }
        if let Some(made) = cell.get() {
            return made.clone();
        }
        let made = Arc::new(make());
        let mut kept = self.lock();
        if let Some(first) = kept.get(&key).and_then(|cell| cell.get()) {
            return first.clone();
        }
        // A new cell: another thread may be at work inside the old one.
        kept.insert(key, Arc::new(OnceLock::from(made.clone())));
        made
    }

    fn lock(&self) -> MutexGuard<'_, Kept<K, V>> {
        self.made
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }
}

impl<K: Eq + Hash, V> Default for MadeOnce<K, V> {
    fn default() -> Self {
        Self::new()
    }
}

/// `metres` to the nearest millimetre: a length as part of a cache key, so
/// sizes a hair apart share a sculpture and a float never has to be hashed.
pub fn millimetres(metres: f32) -> i32 {
    (metres * 1000.0).round() as i32
}

#[cfg(test)]
mod tests {
    use std::sync::mpsc;
    use std::time::Duration;

    use super::*;

    /// A worker making a key's value in parallel, while the other half of it
    /// is with a second worker, takes up a job that asks for the same key.
    #[test]
    fn a_worker_asked_again_for_what_it_is_making_does_not_wait_on_itself() {
        let (done, finished) = mpsc::channel();
        std::thread::spawn(move || {
            let kept: Arc<MadeOnce<u32, u32>> = Arc::default();
            let asked_again = kept.clone();
            let halves = move || {
                let (taken, other_half) = mpsc::channel();
                rayon::join(
                    move || {
                        other_half.recv().expect("the other half is taken up");
                        rayon::spawn(move || {
                            asked_again.get_or_make(7, || 1);
                        });
                    },
                    move || {
                        taken.send(()).expect("this half is waited for");
                        std::thread::sleep(Duration::from_millis(100));
                    },
                );
                1
            };
            let pool = rayon::ThreadPoolBuilder::new().num_threads(2).build();
            let made = pool.unwrap().install(|| kept.get_or_make(7, halves));
            let _ = done.send(*made);
        });
        let made = finished.recv_timeout(Duration::from_secs(10));
        assert_eq!(made, Ok(1), "the worker waited on itself");
    }
}
