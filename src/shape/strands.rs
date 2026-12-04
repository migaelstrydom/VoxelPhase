//! Strands: sweeps (`Sweep`) gathered as one shape, each coloured and
//! shaded along its length: a pod's thorns dark at the root and pale at
//! the tip, a fringe of feelers, a hank of threads.
//!
//! ```text
//!   strand: path (points, each with a radius) + look(along) ─▶ (colour, openness)
//!   at each detail: every strand swept with fewer sides and rings, laid
//!   with its look ──▶ one mesh
//! ```
//!
//! A sweep laid as a shape takes one colour; a strand's look rides on its
//! vertices by how far along it they are, which nothing that reads only
//! where a vertex is (a tint) can know.

use std::sync::Arc;

use nalgebra::Vector3;

use super::measure::measured_deviation;
use super::meshing::{sagitta, Divisions, Shape};
use super::sweep::Sweep;
use crate::model::{Detail, Mesh};

/// The fewest sides round a strand at its coarsest, as round a sweep.
const LEAST_SIDES: u32 = 4;

/// A strand's colour (linear) and how open to the light it is, for a share
/// of the way along it, 0 at its first point and 1 at its last.
pub type Along = dyn Fn(f32) -> (Vector3<f32>, f32) + Send + Sync;

/// One strand: the points it runs through with its radius at each, and its
/// look along it.
#[derive(Clone)]
struct Strand {
    path: Vec<(Vector3<f32>, f32)>,
    look: Arc<Along>,
}

/// Sweeps of one make, each with its look along its length.
#[derive(Clone)]
pub struct Strands {
    /// Divisions round each strand.
    sides: Divisions,
    /// Rings of vertices from one point of a path to the next, at the
    /// finest.
    rings: u32,
    strands: Vec<Strand>,
}

impl Strands {
    /// None yet; each swept with `sides` sides round it and `rings` rings
    /// from one point of its path to the next, at the finest.
    pub fn new(sides: u32, rings: u32) -> Self {
        Self {
            sides: Divisions::new(sides.max(3), LEAST_SIDES),
            rings: rings.max(1),
            strands: Vec::new(),
        }
    }

    /// With a strand through `path` (points, each with its radius there),
    /// looking as `look` gives for each share of the way along it.
    pub fn strand(
        mut self,
        path: Vec<(Vector3<f32>, f32)>,
        look: impl Fn(f32) -> (Vector3<f32>, f32) + Send + Sync + 'static,
    ) -> Self {
        self.strands.push(Strand {
            path,
            look: Arc::new(look),
        });
        self
    }

    /// The rings from one point of a path to the next at `detail`.
    fn rings_at(&self, detail: Detail) -> u32 {
        detail.count(self.rings, 1)
    }
}

impl Shape for Strands {
    fn mesh(&self, detail: Detail) -> Mesh {
        let mut mesh = Mesh::default();
        for strand in &self.strands {
            Sweep::through(strand.path.clone())
                .sides(self.sides.at(detail))
                .rings(self.rings_at(detail))
                .lay(&mut mesh, |along| (strand.look)(along));
        }
        mesh
    }

    /// Measured on its meshes, starting from the sag of the sides round the
    /// widest strand.
    fn deviation(&self, detail: Detail) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        let widest = self
            .strands
            .iter()
            .flat_map(|strand| strand.path.iter().map(|point| point.1))
            .fold(0.0, f32::max);
        let estimate = sagitta(widest, self.sides.at(detail));
        measured_deviation(&self.mesh(detail), &self.mesh(Detail::FINEST), estimate)
    }

    fn coarsest(&self) -> Detail {
        let mut rings = Detail::FINEST;
        while self.rings_at(rings) > 1 {
            rings = rings.coarser();
        }
        self.sides.coarsest().max(rings)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shape::measure::assert_honest;

    /// Three hooked thorns, dark at the root and pale at the tip.
    fn thorns() -> Strands {
        (0..3).fold(Strands::new(8, 3), |strands, index| {
            let x = index as f32 * 0.1;
            let path = vec![
                (Vector3::new(x, 0.0, 0.0), 0.02),
                (Vector3::new(x, 0.08, 0.01), 0.01),
                (Vector3::new(x, 0.15, 0.04), 0.0),
            ];
            strands.strand(path, |along| {
                (Vector3::repeat(0.1 + 0.8 * along), 0.5 + 0.5 * along)
            })
        })
    }

    #[test]
    fn a_strand_is_coloured_along_its_length() {
        let mesh = thorns().mesh(Detail::FINEST);
        let (low, high) = mesh
            .vertices
            .iter()
            .fold((f32::MAX, f32::MIN), |(lo, hi), v| {
                (lo.min(v.color.x), hi.max(v.color.x))
            });
        assert!((low - 0.1).abs() < 1e-5 && (high - 0.9).abs() < 1e-5);
        // Each a tube and the cap at its root, which has its own vertices.
        assert_eq!(mesh.pieces(), 3 * 2);
    }

    #[test]
    fn strands_are_honest_about_their_levels() {
        assert_honest(&thorns());
    }
}
