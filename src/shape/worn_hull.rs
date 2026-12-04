//! A convex hull worn down to a surface something else describes: each face
//! cut into a fine grid, every grid point moved onto that surface and shaded
//! there. Old stone is one (`app::spawnables::stone`): the collider stays the
//! few-faced hull, and only the drawing is worn.
//!
//! ```text
//!   hull ──▶ each face fanned and cut into a grid ──▶ every point worn ──▶ position,
//!            (one count for every edge, at most        (Weathering)        normal, open;
//!             a budget of vertices; halved coarser)                        UV per face
//! ```
//!
//! Faces are cut separately, so each keeps its own texture layout, but a
//! point on an edge two faces share is computed from that edge alone, and a
//! weathering is a function of position, so the faces meet without a crack.

use std::collections::HashMap;
use std::sync::{Arc, OnceLock};

use nalgebra::{Vector2, Vector3, Vector4};
use rayon::prelude::*;

use super::hull::SurfaceUvs;
use super::measure::measured_deviation;
use super::meshing::{Divisions, Shape};
use crate::collision::convex_hull::ConvexHull;
use crate::model::{Detail, Mesh};
use crate::rendering::vertex::Vertex;

/// Most corners a face may have and still be fanned from its first corner.
const FAN_FROM_CORNER: usize = 4;

/// Where a point of a hull's face ends up once worn, in the frame the
/// weathering was described in.
#[derive(Clone, Copy, Debug)]
pub struct WornPoint {
    /// On the worn surface.
    pub pos: Vector3<f32>,
    /// The worn surface's outward normal there.
    pub normal: Vector3<f32>,
    /// How open it is to the light, 0 to 1: its baked occlusion.
    pub open: f32,
}

/// The surface a hull is worn down to.
pub trait Weathering: Send + Sync {
    /// Where `on_hull`, a point of a face of the hull whose corners centre
    /// on `face_centre`, lies once worn. A function of position alone but
    /// for `face_centre`, which may only be used to read which face a point
    /// on a crease belongs to.
    fn wear(&self, on_hull: Vector3<f32>, face_centre: Vector3<f32>) -> WornPoint;
}

/// How finely a worn hull's faces are cut.
#[derive(Clone, Copy, Debug)]
pub struct WearGrid {
    /// Spacing of the finest grid along the hull's longest edge, m.
    pub spacing: f32,
    /// Most vertices the finest may have: the count along an edge is
    /// brought down until it fits.
    pub most_vertices: usize,
    /// Fewest pieces any edge is ever cut into, at any detail.
    pub least: u32,
}

/// A convex hull worn down to a [`Weathering`]'s surface, in its own frame,
/// white but for its baked occlusion.
#[derive(Clone)]
pub struct WornHull {
    hull: ConvexHull,
    /// Where the hull's origin sits in the frame the weathering and the
    /// texture are laid in.
    offset: Vector3<f32>,
    weathering: Arc<dyn Weathering>,
    uvs: SurfaceUvs,
    /// How many pieces every edge is cut into, by detail.
    divisions: Divisions,
    /// The finest mesh, made once: every coarser level's deviation is
    /// measured against it.
    finest: Arc<OnceLock<Mesh>>,
}

impl WornHull {
    /// `hull` worn by `weathering`, cut as `grid` says, its texture laid by
    /// `uvs`, its origin at the weathering's origin.
    pub fn new(
        hull: ConvexHull,
        weathering: Arc<dyn Weathering>,
        uvs: SurfaceUvs,
        grid: WearGrid,
    ) -> Self {
        let finest = finest_divisions(&hull, grid);
        Self {
            hull,
            offset: Vector3::zeros(),
            weathering,
            uvs,
            divisions: Divisions::new(finest, grid.least),
            finest: Arc::new(OnceLock::new()),
        }
    }

    /// With its origin at `offset` in the weathering's frame: a piece of
    /// something bigger, worn and textured as it was there.
    pub fn offset(mut self, offset: Vector3<f32>) -> Self {
        self.offset = offset;
        self
    }

    /// The mesh at `divisions` to an edge.
    fn made(&self, divisions: u32) -> Mesh {
        let framed = self.hull.translated(self.offset);
        let faces: Vec<FaceGrid> = framed
            .faces
            .iter()
            .filter(|face| face.vertex_indices.len() >= 3)
            .map(|face| {
                let corners: Vec<Vector3<f32>> = face
                    .vertex_indices
                    .iter()
                    .map(|&i| framed.vertices[i as usize])
                    .collect();
                tessellate(&corners, face.normal, divisions as usize)
            })
            .collect();

        // Wearing a point is the expensive part, and independent of every
        // other point, so it is done side by side.
        let worn: Vec<Vec<WornPoint>> = faces
            .par_iter()
            .map(|face| {
                face.points
                    .iter()
                    .map(|&on_hull| self.weathering.wear(on_hull, face.centre))
                    .collect()
            })
            .collect();

        let white = Vector4::repeat(1.0);
        let mut mesh = Mesh::default();
        for (face, points) in faces.iter().zip(worn) {
            let base = mesh.vertices.len() as u32;
            let positions: Vec<Vector3<f32>> = points.iter().map(|p| p.pos).collect();
            let face_uvs: Vec<Vector2<f32>> = self.uvs.face_uvs(&positions, face.normal);
            for (point, uv) in points.into_iter().zip(face_uvs) {
                mesh.vertices.push(Vertex {
                    pos: point.pos - self.offset,
                    color: white,
                    tex_coords: uv,
                    normal: point.normal,
                    ao: point.open,
                });
            }
            for triangle in &face.triangles {
                mesh.indices.extend(triangle.iter().map(|i| base + i));
            }
        }
        mesh
    }

    /// The finest mesh, made the first time it is asked for.
    fn finest(&self) -> &Mesh {
        self.finest
            .get_or_init(|| self.made(self.divisions.at(Detail::FINEST)))
    }
}

impl Shape for WornHull {
    fn mesh(&self, detail: Detail) -> Mesh {
        if detail == Detail::FINEST {
            return self.finest().clone();
        }
        self.made(self.divisions.at(detail))
    }

    fn deviation(&self, detail: Detail) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        self.strays(detail, &self.mesh(detail), &self.mesh(Detail::FINEST))
    }

    /// Measured: how far a coarser grid's chords cut across rounded arrises
    /// and chips depends on the weathering, which says nothing of its shape.
    fn strays(&self, detail: Detail, mesh: &Mesh, finest: &Mesh) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        measured_deviation(mesh, finest)
    }

    fn coarsest(&self) -> Detail {
        self.divisions.coarsest()
    }
}

/// One face cut into a grid: its points on the hull and the triangles over
/// them.
struct FaceGrid {
    normal: Vector3<f32>,
    centre: Vector3<f32>,
    /// Points on the hull face, in the weathering's frame.
    points: Vec<Vector3<f32>>,
    triangles: Vec<[u32; 3]>,
}

/// How many pieces every edge is cut into at the finest.
///
/// One number for the whole hull, because an edge is shared by two faces and
/// both must cut it the same way. Set by the longest edge at the grid's
/// spacing, then brought down if that would spend more than its budget.
fn finest_divisions(hull: &ConvexHull, grid: WearGrid) -> u32 {
    let least = grid.least.max(1) as usize;
    let wanted = (longest_edge(hull) / grid.spacing.max(1e-6)).ceil() as usize;
    let fan_triangles: usize = hull
        .faces
        .iter()
        .map(|face| fan_size(face.vertex_indices.len()))
        .sum();
    let points_per_triangle = |n: usize| (n + 1) * (n + 2) / 2;
    let mut divisions = wanted.max(least);
    while divisions > least && fan_triangles * points_per_triangle(divisions) > grid.most_vertices {
        divisions -= 1;
    }
    divisions as u32
}

/// The longest edge of any face of `hull`, m.
fn longest_edge(hull: &ConvexHull) -> f32 {
    hull.faces
        .iter()
        .flat_map(|face| {
            let n = face.vertex_indices.len();
            (0..n).map(move |i| (face.vertex_indices[i], face.vertex_indices[(i + 1) % n]))
        })
        .map(|(a, b)| (hull.vertices[a as usize] - hull.vertices[b as usize]).magnitude())
        .fold(0.0f32, f32::max)
}

/// How many triangles [`tessellate`] fans a face of `corners` corners into.
fn fan_size(corners: usize) -> usize {
    if corners <= FAN_FROM_CORNER {
        corners.saturating_sub(2)
    } else {
        corners
    }
}

/// A face cut into a fan of triangles, each triangle cut into a grid
/// `divisions` to a side.
///
/// A triangle or a quad is fanned from its first corner. A face of more
/// corners is fanned from its centre instead: fanned from a corner, it is cut
/// into slivers whose finest cells crowd into that corner, on the arris,
/// where wear moves points furthest and cells that small fold over.
fn tessellate(corners: &[Vector3<f32>], normal: Vector3<f32>, divisions: usize) -> FaceGrid {
    let n = divisions;
    let centre = corners.iter().sum::<Vector3<f32>>() / corners.len() as f32;
    let fan: Vec<(Vector3<f32>, Vector3<f32>, Vector3<f32>)> = if corners.len() <= FAN_FROM_CORNER {
        (1..corners.len() - 1)
            .map(|k| (corners[0], corners[k], corners[k + 1]))
            .collect()
    } else {
        (0..corners.len())
            .map(|k| (centre, corners[k], corners[(k + 1) % corners.len()]))
            .collect()
    };
    let mut points: Vec<Vector3<f32>> = Vec::new();
    let mut index_of: HashMap<[u32; 3], u32> = HashMap::new();
    let mut triangles = Vec::new();

    let mut point = |p: Vector3<f32>| -> u32 {
        let key = [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
        *index_of.entry(key).or_insert_with(|| {
            points.push(p);
            points.len() as u32 - 1
        })
    };

    for (a, b, c) in fan {
        // `grid[i][j]` is the point `i` steps towards `b` and `j` towards `c`.
        let grid: Vec<Vec<u32>> = (0..=n)
            .map(|i| {
                (0..=n - i)
                    .map(|j| {
                        point(if j == 0 {
                            edge_point(a, b, i, n)
                        } else if i == 0 {
                            edge_point(a, c, j, n)
                        } else if i + j == n {
                            edge_point(b, c, j, n)
                        } else {
                            a + (b - a) * (i as f32 / n as f32) + (c - a) * (j as f32 / n as f32)
                        })
                    })
                    .collect()
            })
            .collect();
        for (i, row) in grid.iter().enumerate().take(n) {
            let next = &grid[i + 1];
            for j in 0..n - i {
                triangles.push([row[j], next[j], row[j + 1]]);
                if i + j + 1 < n {
                    triangles.push([next[j], next[j + 1], row[j + 1]]);
                }
            }
        }
    }

    FaceGrid {
        normal,
        centre,
        points,
        triangles,
    }
}

/// The `step`th of `n` points along the edge from `from` to `to`, computed the
/// same way whichever end it is walked from.
///
/// The two faces sharing an edge walk it in opposite directions; interpolating
/// from whichever end each started at would put their points a rounding error
/// apart, and a rounding error is a crack a pixel wide.
fn edge_point(from: Vector3<f32>, to: Vector3<f32>, step: usize, n: usize) -> Vector3<f32> {
    // The ends exactly, not by interpolation: `b + (a - b)` need not be `a`.
    if step == 0 {
        return from;
    }
    if step == n {
        return to;
    }
    let forward = (from.x, from.y, from.z) <= (to.x, to.y, to.z);
    let (start, end, step) = if forward {
        (from, to, step)
    } else {
        (to, from, n - step)
    };
    start + (end - start) * (step as f32 / n as f32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::convex_hull::cube_hull;
    use crate::shape::measure::assert_honest;

    /// Corners and edges rounded over: every point pulled in towards the
    /// middle by a share of how far it lies off the nearest face's middle.
    struct Rounded;

    impl Weathering for Rounded {
        fn wear(&self, on_hull: Vector3<f32>, _face_centre: Vector3<f32>) -> WornPoint {
            let pos = on_hull * (1.0 - 0.05 * on_hull.norm_squared());
            WornPoint {
                pos,
                normal: pos.normalize(),
                open: 1.0,
            }
        }
    }

    fn block() -> WornHull {
        WornHull::new(
            cube_hull(Vector3::new(0.6, 0.25, 0.3)),
            Arc::new(Rounded),
            SurfaceUvs::PerMetre(1.0),
            WearGrid {
                spacing: 0.02,
                most_vertices: 4500,
                least: 3,
            },
        )
    }

    #[test]
    fn a_worn_hull_is_honest() {
        let block = block();
        assert!(block.coarsest() > Detail::FINEST);
        assert_honest(&block);
    }

    #[test]
    fn the_finest_keeps_to_its_budget() {
        assert!(block().mesh(Detail::FINEST).vertices.len() <= 4500);
    }

    #[test]
    fn faces_meet_without_a_crack() {
        let mesh = block().mesh(Detail::coarsened(1));
        let key = |v: &Vertex| [v.pos.x.to_bits(), v.pos.y.to_bits(), v.pos.z.to_bits()];
        let mut edges: HashMap<([u32; 3], [u32; 3]), i32> = HashMap::new();
        for tri in mesh.indices.chunks(3) {
            for e in 0..3 {
                let a = key(&mesh.vertices[tri[e] as usize]);
                let b = key(&mesh.vertices[tri[(e + 1) % 3] as usize]);
                let (lo, hi, sign) = if a < b { (a, b, 1) } else { (b, a, -1) };
                *edges.entry((lo, hi)).or_insert(0) += sign;
            }
        }
        assert!(edges.values().all(|&count| count == 0));
    }
}
