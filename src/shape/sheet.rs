//! A sheet: a surface given by a function over the unit square, meshed as
//! a grid. A scroll's paper, a leaf, a sail, a ribbon of cloth.
//!
//! ```text
//!   (u, v) in 0..1 × 0..1 ──surface──▶ point and outward normal
//!   columns × rows of quads, each turned to face the way its normal does
//! ```
//!
//! Its deviation is not guessed: at each detail it is measured on the
//! surface itself, at every point of the finest grid, against the coarser
//! grid's triangles at the same place.

use std::sync::Arc;

use nalgebra::{Vector2, Vector3};

use super::meshing::{Divisions, Shape};
use crate::model::{Detail, Mesh};
use crate::rendering::colour::Colour;
use crate::rendering::vertex::Vertex;

/// The fewest columns or rows across a sheet at its coarsest.
const LEAST_DIVISIONS: u32 = 2;

/// A surface over the unit square: a point on it and its outward normal
/// there.
pub type Surface = dyn Fn(Vector2<f32>) -> (Vector3<f32>, Vector3<f32>) + Send + Sync;

/// A surface over the unit square, meshed as a grid.
#[derive(Clone)]
pub struct Sheet {
    surface: Arc<Surface>,
    columns: Divisions,
    rows: Divisions,
    /// Texture coordinates across the whole sheet in `u` and in `v`.
    uv_scale: Vector2<f32>,
    colour: Colour,
}

impl Sheet {
    /// `surface`, cut into `columns` across `u` and `rows` across `v` at
    /// the finest, its texture once across, in white.
    pub fn new(
        columns: u32,
        rows: u32,
        surface: impl Fn(Vector2<f32>) -> (Vector3<f32>, Vector3<f32>) + Send + Sync + 'static,
    ) -> Self {
        Self {
            surface: Arc::new(surface),
            columns: Divisions::new(columns, LEAST_DIVISIONS),
            rows: Divisions::new(rows, LEAST_DIVISIONS),
            uv_scale: Vector2::new(1.0, 1.0),
            colour: Colour::WHITE,
        }
    }

    /// With its texture repeating `scale.x` times across `u` and `scale.y`
    /// times across `v`.
    pub fn uv_scale(mut self, scale: Vector2<f32>) -> Self {
        self.uv_scale = scale;
        self
    }

    /// In `colour`.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }

    fn grid(&self, detail: Detail) -> (u32, u32) {
        (self.columns.at(detail), self.rows.at(detail))
    }

    /// The point of its mesh cut into `grid` at `at` on the unit square:
    /// on whichever of its quad's two triangles `at` falls in.
    fn meshed_at(&self, grid: (u32, u32), at: Vector2<f32>) -> Vector3<f32> {
        let (columns, rows) = (grid.0 as f32, grid.1 as f32);
        let column = ((at.x * columns).floor()).min(columns - 1.0);
        let row = ((at.y * rows).floor()).min(rows - 1.0);
        let corner = |dc: f32, dr: f32| {
            (self.surface)(Vector2::new((column + dc) / columns, (row + dr) / rows)).0
        };
        let (s, t) = (at.x * columns - column, at.y * rows - row);
        if s + t <= 1.0 {
            let origin = corner(0.0, 0.0);
            origin + (corner(1.0, 0.0) - origin) * s + (corner(0.0, 1.0) - origin) * t
        } else {
            let far = corner(1.0, 1.0);
            far + (corner(0.0, 1.0) - far) * (1.0 - s) + (corner(1.0, 0.0) - far) * (1.0 - t)
        }
    }
}

impl Shape for Sheet {
    fn mesh(&self, detail: Detail) -> Mesh {
        let (columns, rows) = self.grid(detail);
        let colour = self.colour.to_vec4();
        let stride = columns + 1;
        let mut vertices = Vec::with_capacity((stride * (rows + 1)) as usize);
        for row in 0..=rows {
            for column in 0..=columns {
                let at = Vector2::new(column as f32 / columns as f32, row as f32 / rows as f32);
                let (pos, normal) = (self.surface)(at);
                vertices.push(Vertex {
                    pos,
                    color: colour,
                    tex_coords: at.component_mul(&self.uv_scale),
                    normal,
                    ao: 1.0,
                });
            }
        }
        let mut indices = Vec::with_capacity((columns * rows * 6) as usize);
        for row in 0..rows {
            for column in 0..columns {
                let a = row * stride + column;
                let (b, c, d) = (a + 1, a + stride, a + stride + 1);
                let [pa, pb, pc] = [a, b, c].map(|i| vertices[i as usize].pos);
                let facing = (pb - pa)
                    .cross(&(pc - pa))
                    .dot(&vertices[a as usize].normal);
                if facing >= 0.0 {
                    indices.extend([a, b, c, b, d, c]);
                } else {
                    indices.extend([a, c, b, b, c, d]);
                }
            }
        }
        Mesh::new(vertices, indices)
    }

    fn deviation(&self, detail: Detail) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        let (columns, rows) = self.grid(Detail::FINEST);
        let coarse = self.grid(detail);
        let mut farthest = 0.0f32;
        for row in 0..=rows {
            for column in 0..=columns {
                let at = Vector2::new(column as f32 / columns as f32, row as f32 / rows as f32);
                let on_surface = (self.surface)(at).0;
                farthest = farthest.max((on_surface - self.meshed_at(coarse, at)).norm());
            }
        }
        farthest
    }

    fn coarsest(&self) -> Detail {
        self.columns.coarsest().max(self.rows.coarsest())
    }
}

#[cfg(test)]
mod tests {
    use std::f32::consts::PI;

    use super::*;
    use crate::shape::measure::assert_honest;

    /// Half a cylinder of paper, curling up from the ground.
    fn curl() -> Sheet {
        Sheet::new(32, 8, |at| {
            let angle = at.x * PI;
            let out = Vector3::new(-angle.cos(), angle.sin(), 0.0);
            (out * 0.2 + Vector3::z() * at.y * 0.5, out)
        })
    }

    #[test]
    fn a_sheet_faces_the_way_its_surface_says() {
        let mesh = curl().mesh(Detail::FINEST);
        for triangle in mesh.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[triangle[i] as usize]);
            let facing = (b.pos - a.pos).cross(&(c.pos - a.pos));
            assert!(facing.dot(&a.normal) > 0.0);
        }
    }

    #[test]
    fn a_curled_sheet_is_honest_about_its_levels() {
        assert_honest(&curl());
    }

    /// A flat ring, finely ringed: a scroll's rolled end.
    #[test]
    fn a_flat_ring_is_honest_about_its_levels() {
        let ring = Sheet::new(48, 8, |at| {
            let angle = at.x * std::f32::consts::TAU;
            let radius = 0.004 + at.y * 0.02;
            (
                Vector3::new(angle.cos() * radius, 0.0, angle.sin() * radius),
                Vector3::y(),
            )
        });
        assert_honest(&ring);
    }
}
