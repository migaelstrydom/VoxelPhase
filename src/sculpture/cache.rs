//! Sculptures made once a run and shared: one per key, for a look that
//! depends on a level's parameters (a size, a variant). A look that does
//! not is a `static OnceLock<Sculpted>`.

use std::hash::Hash;
use std::sync::{Arc, Mutex};

use rustc_hash::FxHashMap;

use super::describe::Sculpture;
use super::sculpted::Sculpted;

/// Sculptures made, by key.
pub struct SculptCache<K> {
    made: Mutex<FxHashMap<K, Arc<Sculpted>>>,
}

impl<K: Eq + Hash> SculptCache<K> {
    pub fn new() -> Self {
        Self {
            made: Mutex::new(FxHashMap::default()),
        }
    }

    /// The sculpture made for `key`, describing and sculpting it with
    /// `describe` the first time it is asked for. Sculpted outside the
    /// lock, so two keys sculpt at once; two threads asking for one new
    /// key may both sculpt it, and the first to finish is kept.
    pub fn get(&self, key: K, describe: impl FnOnce() -> Sculpture) -> Arc<Sculpted> {
        if let Some(made) = self.lock().get(&key) {
            return made.clone();
        }
        let sculpted = Arc::new(describe().sculpt());
        self.lock().entry(key).or_insert(sculpted).clone()
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, FxHashMap<K, Arc<Sculpted>>> {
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
