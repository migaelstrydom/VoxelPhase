//! How a burning body's surface is charred between its burn points: a
//! coarse grid of cells over the body, which the surface shader reads at
//! each fragment (`shader/burn.glsl`), so a look of any mesh chars without a
//! vertex of it changing.

use nalgebra::{Matrix4, Point3, Vector3};

use super::burn_points::BurnPoint;

/// Cells along each side of the grid.
pub const BURN_MAP_SIDE: usize = 12;
/// Cells in the grid.
pub const BURN_MAP_CELLS: usize = BURN_MAP_SIDE * BURN_MAP_SIDE * BURN_MAP_SIDE;

/// How many of the nearest points a cell takes its state from.
const NEAREST: usize = 4;
/// The span of ages a cell can hold (`AGE_FROM` and `AGE_SPAN` in
/// `shader/burn.glsl`).
const AGE_FROM: f32 = -0.5;
const AGE_SPAN: f32 = 2.0;
/// The age of what has crumbled away, the oldest there is: past 1, that of what
/// has only burnt out.
pub const CRUMBLED_AGE: f32 = AGE_FROM + AGE_SPAN;

/// The burning in one cell.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BurnCell {
    /// How far through its burning it is: 0 as it catches, 1 burnt out.
    pub age: f32,
    /// How hot it burns, in 0..1.
    pub heat: f32,
    /// Whether what is charred there glows as its age has it, 1, or is dark and
    /// cold, 0.
    pub live: f32,
}

impl BurnCell {
    /// What no fire has come near.
    pub const UNBURNT: Self = Self {
        age: AGE_FROM,
        heat: 0.0,
        live: 0.0,
    };

    /// With its age kept to what a cell can hold, so that one point far from
    /// catching does not outweigh those by it that burn.
    fn held(self) -> Self {
        Self {
            age: self.age.clamp(AGE_FROM, AGE_FROM + AGE_SPAN),
            ..self
        }
    }

    fn packed(self) -> PackedCell {
        let fraction = |v: f32, most: f32| (v.clamp(0.0, 1.0) * most).round() as u32;
        let age = fraction((self.age - AGE_FROM) / AGE_SPAN, 65535.0);
        let (heat, live) = (fraction(self.heat, 255.0), fraction(self.live, 255.0));
        PackedCell(age | (heat << 16) | (live << 24))
    }
}

/// A cell as the shader unpacks it, from the lowest bit: 16 of its age, as a
/// fraction of the way from `AGE_FROM` over `AGE_SPAN`, 8 of its heat and 8 of
/// how live it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(transparent)]
pub struct PackedCell(u32);

/// A grid over a body's burn points, and which of them each cell lies near.
#[derive(Debug)]
pub struct BurnMap {
    /// The middle of the grid's first cell, in the body's frame.
    origin: Point3<f32>,
    /// From each cell's middle to the next, m.
    step: Vector3<f32>,
    /// For each cell, the points it takes its state from and their shares.
    near: Vec<[(u32, f32); NEAREST]>,
}

impl BurnMap {
    /// A grid over the box round `points`, with room to spare for the surface
    /// between them.
    pub fn over(points: &[BurnPoint]) -> Self {
        let (low, high) = points.iter().fold(
            (Vector3::repeat(f32::MAX), Vector3::repeat(f32::MIN)),
            |(low, high), p| (low.inf(&p.position.coords), high.sup(&p.position.coords)),
        );
        let (low, high) = if points.is_empty() {
            (Vector3::zeros(), Vector3::zeros())
        } else {
            (low, high)
        };
        let widest = points.iter().map(|p| p.spacing).fold(0.0, f32::max);
        let margin = Vector3::repeat(widest);
        let origin = Point3::from(low - margin);
        let step = (high - low + 2.0 * margin) / (BURN_MAP_SIDE - 1) as f32;
        let near = (0..BURN_MAP_CELLS)
            .map(|cell| {
                let along = Vector3::new(
                    (cell % BURN_MAP_SIDE) as f32,
                    (cell / BURN_MAP_SIDE % BURN_MAP_SIDE) as f32,
                    (cell / (BURN_MAP_SIDE * BURN_MAP_SIDE)) as f32,
                );
                nearest(points, origin + step.component_mul(&along))
            })
            .collect();
        Self { origin, step, near }
    }

    /// The cells, x fastest and z slowest, given how each point burns.
    pub fn cells(&self, points: &[BurnCell]) -> Vec<PackedCell> {
        if points.is_empty() {
            return vec![BurnCell::UNBURNT.packed(); self.near.len()];
        }
        let points: Vec<BurnCell> = points.iter().map(|point| point.held()).collect();
        self.near
            .iter()
            .map(|near| {
                let between = near
                    .iter()
                    .fold(BurnCell::default(), |sum, &(point, share)| {
                        let point = points[point as usize];
                        BurnCell {
                            age: sum.age + share * point.age,
                            heat: sum.heat + share * point.heat,
                            live: sum.live + share * point.live,
                        }
                    });
                between.packed()
            })
            .collect()
    }

    /// From the world to the grid, where the middle of the first cell is at
    /// 0 and the next at 1, for a body standing at `body_to_world`.
    pub fn world_to_grid(&self, body_to_world: &Matrix4<f32>) -> Matrix4<f32> {
        let grid_to_body = Matrix4::new_translation(&self.origin.coords)
            * Matrix4::new_nonuniform_scaling(&self.step);
        (body_to_world * grid_to_body)
            .try_inverse()
            .unwrap_or_else(Matrix4::identity)
    }
}

/// The points nearest `at`, each with its share by how near it is.
fn nearest(points: &[BurnPoint], at: Point3<f32>) -> [(u32, f32); NEAREST] {
    let mut best = [(0u32, f32::INFINITY); NEAREST];
    for (i, point) in points.iter().enumerate() {
        let off = (point.position - at).norm_squared();
        if off < best[NEAREST - 1].1 {
            best[NEAREST - 1] = (i as u32, off);
            best.sort_unstable_by(|a, b| a.1.total_cmp(&b.1));
        }
    }
    let shares = best.map(|(i, off)| (i, 1.0 / (off + 1e-5)));
    let whole: f32 = shares.iter().map(|(_, share)| share).sum();
    shares.map(|(i, share)| (i, if whole > 0.0 { share / whole } else { 0.0 }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fire::testing::point;
    use crate::rendering::glsl;

    /// The age the shader reads from a cell.
    fn age(cell: PackedCell) -> f32 {
        (cell.0 & 0xffff) as f32 / 65535.0 * AGE_SPAN + AGE_FROM
    }

    #[test]
    fn a_cell_burns_as_the_points_by_it_do() {
        let points: Vec<_> = (0..11)
            .map(|i| point(Point3::new(i as f32, 0.0, 0.0)))
            .collect();
        let map = BurnMap::over(&points);
        // The low end burnt out, the high end yet to catch.
        let burning: Vec<_> = (0..points.len())
            .map(|i| BurnCell {
                age: if i < 5 { 1.0 } else { -0.2 },
                heat: 0.0,
                live: 1.0,
            })
            .collect();
        let cells = map.cells(&burning);
        assert!(age(cells[0]) > 0.8, "{}", age(cells[0]));
        assert!(age(cells[BURN_MAP_SIDE - 1]) < 0.0);
    }

    #[test]
    fn the_grid_moves_with_its_body() {
        let corners = [-1.0, 1.0].map(|c| point(Point3::new(c, c, c)));
        let spare = corners[0].spacing;
        let map = BurnMap::over(&corners);
        let moved = Matrix4::new_translation(&Vector3::new(5.0, 0.0, 0.0));
        let grid = map.world_to_grid(&moved);
        let at = |x: f32, y: f32, z: f32| grid.transform_point(&Point3::new(x, y, z));
        let low = -1.0 - spare;
        assert!((at(5.0 + low, low, low) - Point3::origin()).norm() < 1e-4);
        let last = (BURN_MAP_SIDE - 1) as f32;
        assert!((at(5.0 - low, -low, -low) - Point3::new(last, last, last)).norm() < 1e-3);
    }

    #[test]
    fn the_shader_unpacks_cells_as_they_are_packed() {
        let source = include_str!("../../shader/burn.glsl");
        assert_eq!(glsl::constant(source, "BURN_SIDE"), BURN_MAP_SIDE as f32);
        assert_eq!(glsl::constant(source, "AGE_FROM"), AGE_FROM);
        assert_eq!(glsl::constant(source, "AGE_SPAN"), AGE_SPAN);
    }
}
