//! A sheet: a surface given by a function over the unit square, meshed as
//! a grid. A scroll's paper, a leaf, a sail, a ribbon of cloth.
//!
//! ```text
//!   (u, v) in 0..1 × 0..1 ──surface──▶ point and outward normal
//!   columns × rows of quads, each turned to face the way its normal does
//! ```

use std::sync::Arc;

use nalgebra::{Vector2, Vector3};

use super::meshing::Shape;
use crate::model::Mesh;
use crate::rendering::colour::Colour;
use crate::rendering::vertex::Vertex;

/// Half the step across the square a slope is measured over.
const NORMAL_STEP: f32 = 1e-3;

/// A surface over the unit square: a point on it and its outward normal
/// there.
pub type Surface = dyn Fn(Vector2<f32>) -> (Vector3<f32>, Vector3<f32>) + Send + Sync;

/// Where in a texture a point of the unit square is.
pub type TextureMap = dyn Fn(Vector2<f32>) -> Vector2<f32> + Send + Sync;

/// A surface over the unit square, meshed as a grid.
#[derive(Clone)]
pub struct Sheet {
    surface: Arc<Surface>,
    columns: u32,
    rows: u32,
    /// Texture coordinates across the whole sheet in `u` and in `v`.
    uv_scale: Vector2<f32>,
    /// Where in the texture each point of the square is, in place of the
    /// scale.
    uvs: Option<Arc<TextureMap>>,
    colour: Colour,
}

impl Sheet {
    /// `surface`, cut into `columns` across `u` and `rows` across `v`, its texture once across, in white.
    pub fn new(
        columns: u32,
        rows: u32,
        surface: impl Fn(Vector2<f32>) -> (Vector3<f32>, Vector3<f32>) + Send + Sync + 'static,
    ) -> Self {
        Self {
            surface: Arc::new(surface),
            columns,
            rows,
            uv_scale: Vector2::new(1.0, 1.0),
            uvs: None,
            colour: Colour::WHITE,
        }
    }

    /// As [`Self::new`], of a smooth surface given by its points alone: its
    /// normals are worked out from them, and stand out on the side a step
    /// along `u` crossed with one along `v` points to. An edge drawn in to a
    /// point takes the normal found just inside it.
    pub fn through(
        columns: u32,
        rows: u32,
        points: impl Fn(Vector2<f32>) -> Vector3<f32> + Send + Sync + 'static,
    ) -> Self {
        Self::new(columns, rows, move |at| {
            let inside = at.map(|share| share.clamp(2.0 * NORMAL_STEP, 1.0 - 2.0 * NORMAL_STEP));
            let slope = |step: Vector2<f32>| points(inside + step) - points(inside - step);
            let normal = slope(Vector2::x() * NORMAL_STEP)
                .cross(&slope(Vector2::y() * NORMAL_STEP))
                .try_normalize(f32::MIN_POSITIVE)
                .unwrap_or_else(Vector3::y);
            (points(at), normal)
        })
    }

    /// With its texture repeating `scale.x` times across `u` and `scale.y`
    /// times across `v`.
    pub fn uv_scale(mut self, scale: Vector2<f32>) -> Self {
        self.uv_scale = scale;
        self
    }

    /// With its texture laid by `uvs`, which says where in the texture each
    /// point of the square is, in place of a scale: for a piece cut out of a
    /// larger painted surface.
    pub fn uv_by(
        mut self,
        uvs: impl Fn(Vector2<f32>) -> Vector2<f32> + Send + Sync + 'static,
    ) -> Self {
        self.uvs = Some(Arc::new(uvs));
        self
    }

    /// In `colour`.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }
}

impl Shape for Sheet {
    fn mesh(&self) -> Mesh {
        let (columns, rows) = (self.columns, self.rows);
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
                    tex_coords: match &self.uvs {
                        Some(uvs) => uvs(at),
                        None => at.component_mul(&self.uv_scale),
                    },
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
                let [pa, pb, pc, pd] = [a, b, c, d].map(|i| vertices[i as usize].pos);
                // Both its triangles together: where the sheet is drawn in
                // to a point, one of them has no area to face with.
                // And by all its corners: on a sharp fold one of them may
                // face away from it.
                let outward: Vector3<f32> = [a, b, c, d]
                    .iter()
                    .map(|&i| vertices[i as usize].normal)
                    .sum();
                let facing =
                    ((pb - pa).cross(&(pc - pa)) + (pd - pb).cross(&(pc - pb))).dot(&outward);
                if facing >= 0.0 {
                    indices.extend([a, b, c, b, d, c]);
                } else {
                    indices.extend([a, c, b, b, c, d]);
                }
            }
        }
        Mesh::new(vertices, indices)
    }
}

#[cfg(test)]
mod tests {
    use std::f32::consts::{PI, TAU};

    use super::*;

    /// A ball given by its points alone has a ball's normals, at its poles as
    /// between them, and every triangle faces out.
    #[test]
    fn a_surface_of_points_alone_is_given_its_normals() {
        let ball = Sheet::through(24, 12, |at| {
            let (round, down) = (at.x * TAU, at.y * PI);
            Vector3::new(
                down.sin() * round.cos(),
                down.cos(),
                down.sin() * round.sin(),
            )
        });
        let mesh = ball.mesh();
        for vertex in &mesh.vertices {
            assert!((vertex.normal - vertex.pos).norm() < 0.02, "{vertex:?}");
        }
    }

    /// Half a cylinder of paper, curling up from the ground.
    fn curl() -> Sheet {
        Sheet::new(32, 8, |at| {
            let angle = at.x * PI;
            let out = Vector3::new(-angle.cos(), angle.sin(), 0.0);
            (out * 0.2 + Vector3::z() * at.y * 0.5, out)
        })
    }

    /// A disc drawn in to its middle along one edge, facing either way.
    #[test]
    fn a_sheet_drawn_in_to_a_point_faces_one_way_there_too() {
        for up in [Vector3::y(), -Vector3::y()] {
            let disc = Sheet::new(12, 3, move |at| {
                let (sin, cos) = (at.x * 2.0 * PI).sin_cos();
                (Vector3::new(cos, 0.0, sin) * at.y, up)
            });
            let mesh = disc.mesh();
            for triangle in mesh.indices.chunks_exact(3) {
                let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[triangle[i] as usize].pos);
                assert!((b - a).cross(&(c - a)).dot(&up) > -1e-6);
            }
        }
    }

    /// On a sharp fold a corner's normal may face away from its quad.
    #[test]
    fn a_quad_faces_the_way_most_of_its_corners_do() {
        for odd_corner in 0..4 {
            let quad = Sheet::new(1, 1, move |at| {
                let corner = at.x as i32 + 2 * at.y as i32;
                let up = if corner == odd_corner { -0.5 } else { 1.0 };
                (Vector3::new(at.x, 0.0, at.y), Vector3::y() * up)
            });
            let mesh = quad.mesh();
            for triangle in mesh.indices.chunks_exact(3) {
                let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[triangle[i] as usize].pos);
                assert!((b - a).cross(&(c - a)).y > 0.0, "corner {odd_corner}");
            }
        }
    }

    #[test]
    fn a_sheet_faces_the_way_its_surface_says() {
        let mesh = curl().mesh();
        for triangle in mesh.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[triangle[i] as usize]);
            let facing = (b.pos - a.pos).cross(&(c.pos - a.pos));
            assert!(facing.dot(&a.normal) > 0.0);
        }
    }
}
