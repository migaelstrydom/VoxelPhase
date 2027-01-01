//! The falling water in view, as something to stand behind.
//!
//! A fall is a standing sheet, which no level divides (`divide.rs`): smoke
//! may be over the pool and still be seen through the fall before it. What is
//! behind falling water is what a line from the eye meets a fall on the way
//! to, tried against the triangles the falls are drawn from, so the answer is
//! the same whichever way a fall is thrown and from whichever side it is seen:
//!
//! ```text
//!           ┃ fall
//!   eye ────╂──────● behind it: drawn before the falls
//!     └──●  ┃        before it: drawn after them
//!  ~~~~~~~~~┃~~~~~~~~~~~~~~~ pool
//! ```
//!
//! A puff of smoke is wide, and stays behind a fall until all of it is out past
//! the fall's edge. So where no fall lies along the line to its middle, before
//! it or past it, its two sides are tried.
//!
//! Lines are tried against boxes first: all of a surface's falling water, then
//! each body of it, and then only against those of its triangles at the
//! heights the line has inside that box.

use std::ops::Range;

use nalgebra::{Point3, Vector3};
use rustc_hash::FxHashSet;

use crate::collision::ray_triangle::first_ray_hit;
use crate::collision::{Triangle, AABB};
use crate::water::ids::SurfaceId;

use super::river_mesh::{RiverMesh, Sheet};

/// One surface's falling water.
#[derive(Debug, Clone)]
struct SurfaceFalls {
    bounds: AABB,
    /// Its bodies, in `RiverMesh::sheets`.
    sheets: Range<usize>,
}

/// The falling water of every surface in view.
#[derive(Debug, Clone, Default)]
pub struct FallsInView {
    surfaces: Vec<SurfaceFalls>,
}

impl FallsInView {
    /// The falling water in `mesh` of the surfaces `seen`.
    pub fn of(mesh: &RiverMesh, seen: &FxHashSet<SurfaceId>) -> Self {
        let mut surfaces = Vec::new();
        let mut start = 0;
        for sheets in mesh.sheets.chunk_by(|a, b| a.surface == b.surface) {
            let range = start..start + sheets.len();
            start = range.end;
            if seen.contains(&sheets[0].surface) {
                let bounds = (sheets.iter())
                    .map(|sheet| sheet.bounds)
                    .reduce(|a, b| a.merged(&b));
                surfaces.extend(bounds.map(|bounds| SurfaceFalls {
                    bounds,
                    sheets: range,
                }));
            }
        }
        Self { surfaces }
    }

    /// Whether any of them, in the `mesh` they were found in, hides from `eye`
    /// some of what is at `point` and reaches `side` from there either way.
    pub fn hide(
        &self,
        mesh: &RiverMesh,
        eye: Point3<f32>,
        point: Point3<f32>,
        side: Vector3<f32>,
    ) -> bool {
        let hides = |at: Point3<f32>| self.first_along(mesh, eye, at - eye).map(|t| t < 1.0);
        hides(point).unwrap_or_else(|| {
            [side, -side]
                .into_iter()
                .any(|side| hides(point + side).unwrap_or(false))
        })
    }

    /// How far along the line from `eye` the first falling water lies, in
    /// lengths of `along`, however far that is.
    fn first_along(&self, mesh: &RiverMesh, eye: Point3<f32>, along: Vector3<f32>) -> Option<f32> {
        let inverse = along.map(f32::recip);
        let inside = |bounds: &AABB| bounds.ray_interval(eye, inverse);
        (self.surfaces.iter())
            .filter(|falls| inside(&falls.bounds).is_some())
            .flat_map(|falls| &mesh.sheets[falls.sheets.clone()])
            .filter_map(|sheet| {
                let (enters, leaves) = inside(&sheet.bounds)?;
                let heights = [enters, leaves].map(|t| eye.y + along.y * t);
                let crossed = triangles(mesh, sheet).filter(|t| lies_among(t, heights));
                first_ray_hit(eye, along, crossed, f32::INFINITY)
            })
            .map(|hit| hit.t)
            .min_by(f32::total_cmp)
    }
}

/// Whether any of `triangle` may lie between two `heights`, given in either
/// order.
fn lies_among(triangle: &Triangle, heights: [f32; 2]) -> bool {
    /// How far rounding may put a height out, m.
    const SLACK: f32 = 0.01;
    let low = heights[0].min(heights[1]) - SLACK;
    let high = heights[0].max(heights[1]) + SLACK;
    let corners = [triangle.v0.y, triangle.v1.y, triangle.v2.y];
    corners.iter().any(|&y| y >= low) && corners.iter().any(|&y| y <= high)
}

/// The triangles `sheet` is drawn from.
fn triangles<'a>(mesh: &'a RiverMesh, sheet: &Sheet) -> impl Iterator<Item = Triangle> + 'a {
    let at = |index: u32| mesh.falls[index as usize].position;
    mesh.fall_indices[sheet.first_index as usize..][..sheet.index_count as usize]
        .chunks_exact(3)
        .map(move |t| Triangle::new(at(t[0]), at(t[1]), at(t[2])))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rendering::water::FallVertex;

    const LEFT: SurfaceId = SurfaceId(1);
    const RIGHT: SurfaceId = SurfaceId(2);

    /// Two falls 4 m tall standing across z = 0, each from a surface of its
    /// own: one from x = 0 to 1, one from x = 5 to 6.
    fn falls() -> RiverMesh {
        let mut mesh = RiverMesh::default();
        for (surface, x) in [(LEFT, 0.0), (RIGHT, 5.0)] {
            let first = mesh.falls.len() as u32;
            let corners = [(x, 0.0), (x + 1.0, 0.0), (x + 1.0, 4.0), (x, 4.0)];
            mesh.falls.extend(corners.map(|(x, y)| FallVertex {
                position: Point3::new(x, y, 0.0),
                ..FallVertex::default()
            }));
            let first_index = mesh.fall_indices.len() as u32;
            (mesh.fall_indices).extend([0, 1, 2, 0, 2, 3].map(|i| first + i));
            mesh.add_sheet(surface, first_index, first);
        }
        mesh
    }

    fn hidden(seen: &[SurfaceId], eye: [f32; 3], point: [f32; 3]) -> bool {
        hidden_wide(seen, eye, point, 0.0)
    }

    /// Whether what reaches `width` either way along x from `point` is hidden.
    fn hidden_wide(seen: &[SurfaceId], eye: [f32; 3], point: [f32; 3], width: f32) -> bool {
        let mesh = falls();
        let falls = FallsInView::of(&mesh, &seen.iter().copied().collect());
        let side = Vector3::x() * width;
        falls.hide(&mesh, Point3::from(eye), Point3::from(point), side)
    }

    #[test]
    fn what_is_past_a_fall_is_behind_it_from_either_side() {
        let (out, back) = ([0.4, 2.0, 5.0], [0.6, 1.0, -3.0]);
        assert!(hidden(&[LEFT, RIGHT], out, back));
        assert!(hidden(&[LEFT, RIGHT], back, out));
    }

    #[test]
    fn what_is_before_a_fall_or_beside_or_over_it_is_not() {
        let eye = [0.5, 2.0, 5.0];
        assert!(!hidden(&[LEFT, RIGHT], eye, [0.5, 2.0, 0.1]), "before");
        assert!(!hidden(&[LEFT, RIGHT], eye, [3.0, 2.0, -1.0]), "beside");
        assert!(!hidden(&[LEFT, RIGHT], eye, [0.5, 9.0, -2.0]), "over");
    }

    #[test]
    fn a_puff_stays_behind_a_fall_until_all_of_it_is_past_its_edge() {
        let eye = [0.5, 2.0, 5.0];
        let puff = |x: f32, z: f32| hidden_wide(&[LEFT], eye, [x, 2.0, z], 1.0);
        assert!(puff(1.5, -1.0), "its middle beside the fall, a side behind");
        assert!(!puff(3.0, -1.0), "all of it beside the fall");
        assert!(!puff(1.5, 1.0), "before it");
    }

    #[test]
    fn each_surface_in_view_hides_with_its_own_falls() {
        let (eye, point) = ([5.5, 2.0, 5.0], [5.5, 2.0, -3.0]);
        assert!(hidden(&[RIGHT], eye, point));
        assert!(!hidden(&[LEFT], eye, point), "out of view");
    }
}
