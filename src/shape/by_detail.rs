//! The override: a shape made by a closure from the detail asked for, drawn
//! at each level as it makes it rather than simplified from its finest.
//!
//! For what reshapes geometry by detail (a wall thickened as its grain
//! coarsens) and for what is laid on another shape's surface, which is made
//! in the same closure as its host so the two coarsen together. How far
//! each level strays is measured by the sculpture, as for any other.

use std::sync::Arc;

use super::meshing::{OwnLevels, Shape};
use crate::model::{Detail, Mesh};

/// A shape made by a closure from the detail asked for.
#[derive(Clone)]
pub struct ByDetail {
    make: Arc<dyn Fn(Detail) -> Mesh + Send + Sync>,
    coarsest: Detail,
}

impl ByDetail {
    /// Made by `make` at each detail, down to `coarsest`.
    pub fn new(coarsest: Detail, make: impl Fn(Detail) -> Mesh + Send + Sync + 'static) -> Self {
        Self {
            make: Arc::new(make),
            coarsest,
        }
    }
}

impl Shape for ByDetail {
    fn mesh(&self) -> Mesh {
        self.mesh_at(Detail::FINEST)
    }

    fn own_levels(&self) -> Option<&dyn OwnLevels> {
        Some(self)
    }
}

impl OwnLevels for ByDetail {
    fn mesh_at(&self, detail: Detail) -> Mesh {
        (self.make)(detail)
    }

    fn coarsest(&self) -> Detail {
        self.coarsest
    }
}
