//! A sculpture's surfaces for colliding as triangles, made once per part
//! and tolerance and kept with the sculpture: reducing a big look takes
//! seconds (`fit::SurfaceReducer`).

use std::sync::{Arc, Mutex, MutexGuard, OnceLock};

use rustc_hash::FxHashMap;

use super::cache::millimetres;
use crate::collision::Triangle;
use crate::fit::{ReducedSurface, SurfaceReducer, Tolerance};

/// A part and a tolerance in millimetres, proud then sunk.
type Key = (usize, i32, i32);

/// Surfaces reduced, by part and tolerance.
#[derive(Default)]
pub(super) struct CollisionSurfaces {
    /// Each one's surface, made or being made.
    made: Mutex<FxHashMap<Key, Arc<OnceLock<Arc<ReducedSurface>>>>>,
}

impl CollisionSurfaces {
    /// `part`'s surface within `tolerance`, reducing `drawn`, its finest
    /// triangles, the first time it is asked for. Reduced outside the map's
    /// lock, so two parts reduce at once; a thread asking for one another
    /// is reducing waits for it.
    pub(super) fn get(
        &self,
        part: usize,
        tolerance: Tolerance,
        drawn: impl FnOnce() -> Vec<Triangle>,
    ) -> Arc<ReducedSurface> {
        let key = (
            part,
            millimetres(tolerance.proud),
            millimetres(tolerance.sunk),
        );
        let cell = self.lock().entry(key).or_default().clone();
        cell.get_or_init(|| Arc::new(SurfaceReducer::new(tolerance).reduce(&drawn())))
            .clone()
    }

    fn lock(&self) -> MutexGuard<'_, FxHashMap<Key, Arc<OnceLock<Arc<ReducedSurface>>>>> {
        self.made
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }
}
