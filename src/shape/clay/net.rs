//! The surface as a net drawn through a grid of distances.

use nalgebra::Vector3;
use rayon::prelude::*;
use rustc_hash::FxHashMap;

use super::grid::Cell;
use super::samples::Samples;

/// The corners of a cell, from its low one.
const CORNERS: [(usize, usize, usize); 8] = [
    (0, 0, 0),
    (1, 0, 0),
    (0, 1, 0),
    (1, 1, 0),
    (0, 0, 1),
    (1, 0, 1),
    (0, 1, 1),
    (1, 1, 1),
];

/// The edges of a cell, each by the two corners it joins.
const EDGES: [(usize, usize); 12] = [
    (0, 1),
    (2, 3),
    (4, 5),
    (6, 7),
    (0, 2),
    (1, 3),
    (4, 6),
    (5, 7),
    (0, 4),
    (1, 5),
    (2, 6),
    (3, 7),
];

/// The surface as a net: a vertex in every cell the surface crosses, where
/// its crossings of the cell's edges average, and a quad round every edge of
/// the grid it crosses.
pub(super) struct Net {
    /// Each with the cell it is in.
    pub vertices: Vec<(Cell, Vector3<f32>)>,
    /// Three to a triangle, wound to face out of the solid.
    pub indices: Vec<u32>,
}

impl Net {
    /// The net through `samples`.
    pub fn through(samples: &Samples) -> Self {
        let grid = samples.grid;
        let at = |x: usize, y: usize, z: usize| samples.at((x, y, z));

        // Vertices, a slab of cells to a core.
        let found: Vec<Vec<(Cell, Vector3<f32>)>> = (0..grid.cells.z)
            .into_par_iter()
            .map(|z| {
                let mut slab_vertices = Vec::new();
                for (x, y, z) in samples.cells_at(z) {
                    let corner = CORNERS.map(|(dx, dy, dz)| at(x + dx, y + dy, z + dz));
                    let inside = corner.iter().filter(|d| **d < 0.0).count();
                    if inside == 0 || inside == 8 {
                        continue;
                    }
                    let (mut sum, mut crossings) = (Vector3::zeros(), 0.0);
                    for (a, b) in EDGES {
                        let (da, db) = (corner[a], corner[b]);
                        if (da < 0.0) == (db < 0.0) {
                            continue;
                        }
                        let t = da / (da - db);
                        let (pa, pb) = (CORNERS[a], CORNERS[b]);
                        let from = Vector3::new(pa.0 as f32, pa.1 as f32, pa.2 as f32);
                        let to = Vector3::new(pb.0 as f32, pb.1 as f32, pb.2 as f32);
                        sum += from + (to - from) * t;
                        crossings += 1.0;
                    }
                    let within = sum / crossings;
                    let cell = (x, y, z);
                    slab_vertices.push((cell, grid.point(cell) + within * grid.h));
                }
                slab_vertices
            })
            .collect();

        let vertices: Vec<(Cell, Vector3<f32>)> = found.into_iter().flatten().collect();
        let vertex_of: FxHashMap<Cell, u32> = vertices
            .iter()
            .enumerate()
            .map(|(index, (cell, _))| (*cell, index as u32))
            .collect();

        // A quad round each crossed edge, joining the four cells that share
        // it, wound to face out of the solid.
        let mut indices = Vec::new();
        let mut quad = |cells: [Cell; 4], flipped: bool| {
            let Some(corners) = cells
                .iter()
                .map(|cell| vertex_of.get(cell).copied())
                .collect::<Option<Vec<u32>>>()
            else {
                return;
            };
            let [a, b, c, d] = [corners[0], corners[1], corners[2], corners[3]];
            if flipped {
                indices.extend([a, c, b, a, d, c]);
            } else {
                indices.extend([a, b, c, a, c, d]);
            }
        };
        for (x, y, z) in (1..grid.cells.z).flat_map(|z| samples.cells_at(z)) {
            if x == 0 || y == 0 {
                continue;
            }
            let here = at(x, y, z) < 0.0;
            if here != (at(x + 1, y, z) < 0.0) {
                quad(
                    [(x, y - 1, z - 1), (x, y, z - 1), (x, y, z), (x, y - 1, z)],
                    !here,
                );
            }
            if here != (at(x, y + 1, z) < 0.0) {
                quad(
                    [(x - 1, y, z - 1), (x - 1, y, z), (x, y, z), (x, y, z - 1)],
                    !here,
                );
            }
            if here != (at(x, y, z + 1) < 0.0) {
                quad(
                    [(x - 1, y - 1, z), (x, y - 1, z), (x, y, z), (x - 1, y, z)],
                    !here,
                );
            }
        }
        Self { vertices, indices }
    }
}
