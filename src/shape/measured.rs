//! A shape whose deviation is measured rather than taken from what it
//! declares: for a shape bent so freely (a warped ovoid's scalloped lobes,
//! aliased by a coarser ring of sides) that no formula it knows bounds how
//! far a coarser level strays.
//!
//! ```text
//!   inner shape ── mesh(Detail) ──────────────▶ as it is
//!               ── deviation(Detail) ─ measured against its finest (cached)
//! ```

use std::sync::{Arc, OnceLock};

use nalgebra::Vector3;

use super::measure::measured_deviation;
use super::meshing::Shape;
use crate::model::{Detail, Mesh};

/// `S`, its deviation at each detail measured against its finest mesh.
#[derive(Clone)]
pub struct Measured<S> {
    inner: S,
    /// The inner shape's finest mesh, made once.
    finest: Arc<OnceLock<Mesh>>,
}

impl<S: Shape> Measured<S> {
    pub fn new(inner: S) -> Self {
        Self {
            inner,
            finest: Arc::new(OnceLock::new()),
        }
    }

    fn finest(&self) -> &Mesh {
        self.finest.get_or_init(|| self.inner.mesh(Detail::FINEST))
    }
}

impl<S: Shape> Shape for Measured<S> {
    fn mesh(&self, detail: Detail) -> Mesh {
        if detail == Detail::FINEST {
            return self.finest().clone();
        }
        self.inner.mesh(detail)
    }

    /// Measured, starting from what the inner shape declares.
    fn deviation(&self, detail: Detail) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        let declared = self.inner.deviation(detail);
        measured_deviation(&self.inner.mesh(detail), self.finest(), declared)
    }

    fn coarsest(&self) -> Detail {
        self.inner.coarsest()
    }

    fn topology_slack(&self) -> i64 {
        self.inner.topology_slack()
    }

    fn distance_outside(&self, point: Vector3<f32>) -> Option<f32> {
        self.inner.distance_outside(point)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rendering::colour::Colour;
    use crate::shape::measure::assert_honest;
    use crate::shape::{Ellipsoid, Ovoid, Warp};

    /// A basin's scalloped rim: twelve lobes, which a coarser ring of sides
    /// aliases by more than the ovoid declares.
    #[test]
    fn a_scalloped_rim_is_honest_once_measured() {
        let rim = Ovoid::new(
            Ellipsoid::new((1.3, 0.2, 1.3), (0.0, 0.0, 0.0)),
            Colour::WHITE,
        )
        .warped(Warp::Scallop {
            lobes: 12,
            bulge: 0.06,
            lift: 0.25,
        });
        assert_honest(&Measured::new(rim));
    }
}
