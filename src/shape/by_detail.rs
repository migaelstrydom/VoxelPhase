//! The one escape hatch: a shape made by a closure from the detail asked
//! for, with the deviation and coarsest its maker declares.
//!
//! For what reshapes geometry by detail (a wall thickened as its grain
//! coarsens) and for what is laid on another shape's surface, which is made
//! in the same closure as its host so the two coarsen together. Its
//! deviation is measured by the catalogue's tests like any other shape's.

use std::sync::Arc;

use super::meshing::Shape;
use crate::model::{Detail, Mesh};

/// A shape made by a closure from the detail asked for.
#[derive(Clone)]
pub struct ByDetail {
    make: Arc<dyn Fn(Detail) -> Mesh + Send + Sync>,
    deviation: Arc<dyn Fn(Detail) -> f32 + Send + Sync>,
    coarsest: Detail,
}

impl ByDetail {
    /// Made by `make`, straying from its finest by at most `deviation` at
    /// each detail, down to `coarsest`.
    pub fn new(
        coarsest: Detail,
        deviation: impl Fn(Detail) -> f32 + Send + Sync + 'static,
        make: impl Fn(Detail) -> Mesh + Send + Sync + 'static,
    ) -> Self {
        Self {
            make: Arc::new(make),
            deviation: Arc::new(deviation),
            coarsest,
        }
    }
}

impl Shape for ByDetail {
    fn mesh(&self, detail: Detail) -> Mesh {
        (self.make)(detail)
    }

    fn deviation(&self, detail: Detail) -> f32 {
        if detail == Detail::FINEST {
            0.0
        } else {
            (self.deviation)(detail)
        }
    }

    fn coarsest(&self) -> Detail {
        self.coarsest
    }

    fn makes_own_levels(&self) -> bool {
        true
    }
}
