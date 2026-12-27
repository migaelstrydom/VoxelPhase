//! A drawn surface reduced to what collides as its triangles: positions
//! only, as few triangles as the simplifier leaves within a tolerance, the
//! tolerance then measured by the gauge both ways against what is drawn.
//!
//! ```text
//!   drawn triangles ── corners welded ──▶ simplify, to each of a run of
//!                                         bounds, each half the last
//!                                                │ coarsest first
//!                                                ▼
//!                            the first the gauge measures within the
//!                            tolerance both ways
//! ```
//!
//! The simplifier's error is an estimate, not a bound (`mesh_simplify`),
//! so it only says what to try: what is kept is what the gauge measured
//! within the tolerance.

use mesh_simplify::{simplify_to_errors, Mesh, Options};
use nalgebra::Point3;
use rustc_hash::FxHashMap;

use super::corners::compacted;
use super::drawn::Drawn;
use super::fitter::Tolerance;
use super::gauge::{gauge_within, Fit};
use super::triangles::Triangles;
use crate::baked::{self, write_triangles, Reader, Words};
use crate::collision::{SurfaceId, Triangle, TriangleSurface};

/// How many bounds the simplifier is tried at, each half the last, before
/// what is drawn is kept whole.
const TRIES: usize = 6;

/// Corners this near one another are one, m. A shape laid round an axis ends
/// its turn, and meets at its poles, a rounding error from where it began:
/// taken as drawn those are slits, whose sides the simplifier would move
/// apart.
const WELD: f32 = 1e-5;

/// Reduces drawn surfaces to collide as their triangles, within a
/// tolerance.
#[derive(Debug, Clone, Copy)]
pub struct SurfaceReducer {
    /// How far the reduced surface may stray from what is drawn, each way.
    tolerance: Tolerance,
}

/// A drawn surface reduced, and how far it was measured to stray.
#[derive(Debug, Clone)]
pub struct ReducedSurface {
    /// The corners the triangles use, each once.
    vertices: Vec<Point3<f32>>,
    /// The triangles, as corners wound as what was drawn.
    indices: Vec<[u32; 3]>,
    /// How far it strays from what was drawn, as the gauge measured it.
    fit: Fit,
}

impl SurfaceReducer {
    pub fn new(tolerance: Tolerance) -> Self {
        Self { tolerance }
    }

    /// `drawn`, a closed surface wound anticlockwise seen from outside,
    /// reduced to stray from it no further than the tolerance either way:
    /// what is drawn itself, welded, if no reduction tried holds to it. As
    /// kept on disk, if it is.
    pub fn reduce(&self, drawn: &[Triangle]) -> ReducedSurface {
        baked::kept(
            "surface",
            |words| {
                self.tolerance.write(words);
                write_triangles(drawn, words);
            },
            || self.reduced(drawn),
        )
    }

    fn reduced(&self, drawn: &[Triangle]) -> ReducedSurface {
        let (vertices, indices) = welded(drawn);
        let positions: Vec<[f32; 3]> = vertices.iter().map(|v| [v.x, v.y, v.z]).collect();
        let flat: Vec<u32> = indices.iter().flatten().copied().collect();
        let measured = Drawn::new(drawn.to_vec());

        let coarsest = self.tolerance.proud.min(self.tolerance.sunk);
        let rising: [f32; TRIES] =
            std::array::from_fn(|k| coarsest * 0.5f32.powi((TRIES - 1 - k) as i32));
        let reductions = simplify_to_errors(
            &Mesh {
                positions: &positions,
                attributes: &[],
                indices: &flat,
            },
            &Options::to_triangles(0),
            rising,
        );
        for simplified in reductions.iter().rev() {
            let kept: Vec<[u32; 3]> = simplified
                .indices
                .chunks_exact(3)
                .map(|c| [c[0], c[1], c[2]])
                .collect();
            let fit = gauge_within(
                &measured,
                &Triangles::new(triangles_of(&vertices, &kept).collect()),
                self.tolerance.spacing(),
                self.tolerance,
            );
            if let Some(fit) = fit {
                return ReducedSurface::new(&vertices, &kept, fit);
            }
        }
        let whole = Fit {
            proud: 0.0,
            sunk: 0.0,
            worst_proud: Point3::origin(),
            worst_sunk: Point3::origin(),
        };
        ReducedSurface::new(&vertices, &indices, whole)
    }
}

impl ReducedSurface {
    /// The triangles `indices` names among `vertices`, which stray by `fit`.
    fn new(vertices: &[Point3<f32>], indices: &[[u32; 3]], fit: Fit) -> Self {
        let (vertices, indices) = compacted(vertices, indices);
        Self {
            vertices,
            indices,
            fit,
        }
    }

    /// The corners its triangles use, each once.
    pub(super) fn vertices(&self) -> &[Point3<f32>] {
        &self.vertices
    }

    /// Its triangles, as corners.
    pub(super) fn indices(&self) -> &[[u32; 3]] {
        &self.indices
    }

    /// How many triangles it has.
    pub fn len(&self) -> usize {
        self.indices.len()
    }

    /// Whether it has no triangles.
    pub fn is_empty(&self) -> bool {
        self.indices.is_empty()
    }

    /// Its triangles.
    pub fn triangles(&self) -> impl Iterator<Item = Triangle> + '_ {
        triangles_of(&self.vertices, &self.indices)
    }

    /// How far it strays from what was drawn, each way.
    pub fn fit(&self) -> &Fit {
        &self.fit
    }

    /// It as a collider's surface, made of `surface`.
    pub fn surface(&self, surface: SurfaceId) -> TriangleSurface {
        TriangleSurface::new(&self.vertices, &self.indices, surface)
    }
}

impl Words for ReducedSurface {
    fn write(&self, out: &mut Vec<u32>) {
        self.vertices.write(out);
        self.indices.write(out);
        self.fit.write(out);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        Some(Self {
            vertices: Vec::read(from)?,
            indices: Vec::read(from)?,
            fit: Fit::read(from)?,
        })
    }
}

/// `triangles`' corners, those within [`WELD`] of one another as one, and the
/// triangles as corners, without any that keeps fewer than three.
fn welded(triangles: &[Triangle]) -> (Vec<Point3<f32>>, Vec<[u32; 3]>) {
    let mut welder = Welder::default();
    let indices = triangles
        .iter()
        .map(|t| [t.v0, t.v1, t.v2].map(|corner| welder.weld(corner)))
        .filter(|[a, b, c]| a != b && b != c && c != a)
        .collect();
    (welder.vertices, indices)
}

/// Gathers corners, giving those within [`WELD`] of one another one vertex.
#[derive(Default)]
struct Welder {
    vertices: Vec<Point3<f32>>,
    /// The vertices in each cell of a grid [`WELD`] a side.
    cells: FxHashMap<[i32; 3], Vec<u32>>,
}

impl Welder {
    /// The vertex `corner` is: the nearest of those within [`WELD`] of it, or
    /// a new one.
    fn weld(&mut self, corner: Point3<f32>) -> u32 {
        let [x, y, z] = [corner.x, corner.y, corner.z].map(|c| (c / WELD).floor() as i32);
        let near = (-1..=1)
            .flat_map(|i| (-1..=1).flat_map(move |j| (-1..=1).map(move |k| [x + i, y + j, z + k])))
            .filter_map(|cell| self.cells.get(&cell))
            .flatten()
            .map(|&vertex| (vertex, (self.vertices[vertex as usize] - corner).norm()))
            .filter(|&(_, apart)| apart <= WELD)
            .min_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((vertex, _)) = near {
            return vertex;
        }
        let vertex = self.vertices.len() as u32;
        self.vertices.push(corner);
        self.cells.entry([x, y, z]).or_default().push(vertex);
        vertex
    }
}

fn triangles_of<'a>(
    vertices: &'a [Point3<f32>],
    indices: &'a [[u32; 3]],
) -> impl Iterator<Item = Triangle> + 'a {
    indices.iter().map(|corners| {
        let [a, b, c] = corners.map(|i| vertices[i as usize]);
        Triangle::new(a, b, c)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fit::box_triangles;

    /// How many edges of `reduced` have no triangle across them.
    fn open_edges(reduced: &ReducedSurface) -> usize {
        reduced
            .surface(SurfaceId::UNSPECIFIED)
            .neighbours()
            .iter()
            .flatten()
            .filter(|across| across.is_none())
            .count()
    }

    #[test]
    fn corners_a_rounding_error_apart_are_one() {
        let mut drawn = box_triangles(Point3::origin(), Point3::new(1.0, 1.0, 1.0));
        for (index, triangle) in drawn.iter_mut().enumerate() {
            triangle.v0.x += 1e-7 * index as f32;
        }
        let reduced = SurfaceReducer::new(Tolerance::HELD).reduce(&drawn);
        assert_eq!(reduced.len(), 12);
        assert_eq!(open_edges(&reduced), 0);
    }

    #[test]
    fn corners_further_apart_than_the_weld_stay_open() {
        let mut drawn = box_triangles(Point3::origin(), Point3::new(1.0, 1.0, 1.0));
        drawn[0].v0.x += 10.0 * WELD;
        let reduced = SurfaceReducer::new(Tolerance::HELD).reduce(&drawn);
        assert!(open_edges(&reduced) > 0);
    }
}
