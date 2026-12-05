//! Sculptures made once a run and shared: one per key, for a look that
//! depends on a level's parameters (a size, a variant). A look that does
//! not is a `static OnceLock<Sculpted>`.

use std::hash::Hash;
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};

use rustc_hash::FxHashMap;

use super::describe::Sculpture;
use super::sculpted::Sculpted;

/// Sculptures made, by key.
pub struct SculptCache<K> {
    /// Each key's sculpture, made or being made.
    made: Mutex<FxHashMap<K, Arc<OnceLock<Arc<Sculpted>>>>>,
}

impl<K: Eq + Hash> SculptCache<K> {
    pub fn new() -> Self {
        Self {
            made: Mutex::new(FxHashMap::default()),
        }
    }

    /// The sculpture made for `key`, describing and sculpting it with
    /// `describe` the first time it is asked for. Sculpted outside the
    /// map's lock, so two keys sculpt at once; a thread asking for a key
    /// another is sculpting waits for it.
    pub fn get(&self, key: K, describe: impl FnOnce() -> Sculpture) -> Arc<Sculpted> {
        let cell = self.lock().entry(key).or_default().clone();
        cell.get_or_init(|| Arc::new(describe().sculpt())).clone()
    }

    fn lock(&self) -> MutexGuard<'_, FxHashMap<K, Arc<OnceLock<Arc<Sculpted>>>>> {
        self.made
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }
}

impl<K: Eq + Hash> Default for SculptCache<K> {
    fn default() -> Self {
        Self::new()
    }
}

/// `metres` to the nearest millimetre: a length as part of a cache key, so
/// sizes a hair apart share a sculpture and a float never has to be hashed.
pub fn millimetres(metres: f32) -> i32 {
    (metres * 1000.0).round() as i32
}
