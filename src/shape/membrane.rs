//! A membrane: a thin sheet with two faces, over a grid of points each
//! with its own colour and openness. A frill, a dead leaf, a fin's web:
//! something seen from both sides, too thin for clay's grid.
//!
//! ```text
//!   (u, v) in 0..1 × 0..1 ──fold──▶ point, colour, openness of each face,
//!                                   and its normal (or square to its
//!                                   neighbours in the grid)
//!   both faces, half its thickness out each way along the normal; `u`
//!   joined back to its start for a ring
//! ```

use std::sync::Arc;

use nalgebra::{Vector2, Vector3, Vector4};

use super::meshing::Shape;
use crate::model::Mesh;
use crate::rendering::vertex::Vertex;

/// One point of a membrane.
#[derive(Clone, Copy, Debug)]
pub struct Fold {
    /// Where its middle is.
    pub at: Vector3<f32>,
    /// The way its front face faces, or `None` for square to the grid
    /// round it.
    pub normal: Option<Vector3<f32>>,
    /// Its colour (linear).
    pub colour: Vector3<f32>,
    /// How open to the light its front and its back face are, 1 in the
    /// open.
    pub open: [f32; 2],
}

/// A membrane's points over the unit square.
pub type Folds = dyn Fn(Vector2<f32>) -> Fold + Send + Sync;

/// A thin sheet with two faces.
#[derive(Clone)]
pub struct Membrane {
    fold: Arc<Folds>,
    /// Divisions along `u`.
    rows: u32,
    /// Divisions along `v`.
    columns: u32,
    /// Whether `u` runs round and back to its start.
    ring: bool,
    /// Half how thick it is, m.
    half_thick: f32,
}

impl Membrane {
    /// `fold` over the unit square, cut into `rows` along `u` and
    /// `columns` along `v`, `half_thick` metres out each way.
    pub fn new(
        rows: u32,
        columns: u32,
        half_thick: f32,
        fold: impl Fn(Vector2<f32>) -> Fold + Send + Sync + 'static,
    ) -> Self {
        Self {
            fold: Arc::new(fold),
            rows,
            columns,
            ring: false,
            half_thick,
        }
    }

    /// With `u` running round, its last row joined back to its first: `u`
    /// of 1 is where 0 is.
    pub fn ring(mut self) -> Self {
        self.ring = true;
        self
    }
}

impl Shape for Membrane {
    fn mesh(&self) -> Mesh {
        let (rows, columns) = (self.rows, self.columns);
        let points_along = if self.ring { rows } else { rows + 1 } as usize;
        let across = columns as usize + 1;
        let folds: Vec<Fold> = (0..points_along * across)
            .map(|index| {
                let (row, column) = (index / across, index % across);
                (self.fold)(Vector2::new(
                    row as f32 / rows as f32,
                    column as f32 / columns as f32,
                ))
            })
            .collect();
        let at = |row: usize, column: usize| folds[row * across + column].at;
        let facing = |row: usize, column: usize| {
            if let Some(normal) = folds[row * across + column].normal {
                return normal;
            }
            let (before, after) = if self.ring {
                (
                    (row + points_along - 1) % points_along,
                    (row + 1) % points_along,
                )
            } else {
                (row.saturating_sub(1), (row + 1).min(points_along - 1))
            };
            let along = at(after, column) - at(before, column);
            let aside = at(row, (column + 1).min(across - 1)) - at(row, column.saturating_sub(1));
            along
                .cross(&aside)
                .try_normalize(1e-9)
                .unwrap_or_else(Vector3::y)
        };
        let normals: Vec<Vector3<f32>> = (0..folds.len())
            .map(|index| facing(index / across, index % across))
            .collect();

        let mut mesh = Mesh::default();
        let joined = if self.ring {
            points_along
        } else {
            points_along - 1
        };
        for (side, face) in [1.0f32, -1.0].into_iter().enumerate() {
            let first = mesh.vertices.len() as u32;
            for (fold, normal) in folds.iter().zip(&normals) {
                let normal = normal * face;
                mesh.vertices.push(Vertex {
                    pos: fold.at + normal * self.half_thick,
                    color: Vector4::new(fold.colour.x, fold.colour.y, fold.colour.z, 1.0),
                    tex_coords: Vector2::zeros(),
                    normal,
                    ao: fold.open[side],
                });
            }
            for row in 0..joined {
                let next = (row + 1) % points_along;
                for column in 0..across - 1 {
                    let corner = |row: usize, column: usize| (row * across + column) as u32;
                    let (a, b) = (corner(row, column), corner(row, column + 1));
                    let (c, d) = (corner(next, column + 1), corner(next, column));
                    // Wound to face the way its first corner does.
                    let [pa, pb, pd] = [a, b, d].map(|i| folds[i as usize].at);
                    let facing = (pb - pa).cross(&(pd - pa)).dot(&normals[a as usize]) * face;
                    let [a, b, c, d] = [a, b, c, d].map(|i| first + i);
                    if facing >= 0.0 {
                        mesh.indices.extend([a, b, d, b, c, d]);
                    } else {
                        mesh.indices.extend([a, d, b, b, d, c]);
                    }
                }
            }
        }
        mesh
    }
}

#[cfg(test)]
mod tests {
    use std::f32::consts::TAU;

    use super::*;

    /// A ruffled collar standing up round a ring, darker at its rim.
    fn collar() -> Membrane {
        Membrane::new(96, 4, 0.0015, |at| {
            let round = at.x * TAU;
            let out = Vector3::new(round.sin(), 0.0, round.cos());
            Fold {
                at: out * (0.3 + 0.02 * at.y * (round * 12.0).sin()) + Vector3::y() * 0.08 * at.y,
                normal: None,
                colour: Vector3::repeat(0.8 - 0.5 * at.y),
                open: [0.5 + 0.5 * at.y, 0.5 + 0.5 * at.y],
            }
        })
        .ring()
    }

    #[test]
    fn both_faces_face_away_from_each_other() {
        let mesh = collar().mesh();
        let half = mesh.indices.len() / 2;
        for (index, triangle) in mesh.indices.chunks_exact(3).enumerate() {
            let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[triangle[i] as usize]);
            let facing = (b.pos - a.pos).cross(&(c.pos - a.pos));
            assert!(
                facing.dot(&a.normal) > 0.0,
                "triangle {index} of {}",
                2 * half / 3
            );
        }
        assert_eq!(mesh.pieces(), 2);
    }
}
