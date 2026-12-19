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

impl<K: Eq + Hash> SculptCache<K> {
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
    pub fn get_or_make(&self, key: K, make: impl FnOnce() -> V) -> Arc<V> {
        let cell = self.lock().entry(key).or_default().clone();
        cell.get_or_init(|| Arc::new(make())).clone()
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
