//! A sculpture's surfaces for colliding as triangles, made once per part
//! and tolerance and kept with the sculpture: reducing a big look takes
//! seconds (`fit::SurfaceReducer`).

use std::sync::Arc;

use super::cache::{millimetres, MadeOnce};
use crate::collision::Triangle;
use crate::fit::{ReducedSurface, SurfaceReducer, Tolerance};

/// A part and a tolerance in millimetres, proud then sunk.
type Key = (usize, i32, i32);

/// Surfaces reduced, by part and tolerance.
#[derive(Default)]
pub(super) struct CollisionSurfaces {
    reduced: MadeOnce<Key, ReducedSurface>,
}

impl CollisionSurfaces {
    /// `part`'s surface within `tolerance`, reducing `drawn`, its finest
    /// triangles, the first time it is asked for.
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
        self.reduced
            .get_or_make(key, || SurfaceReducer::new(tolerance).reduce(&drawn()))
    }
}
