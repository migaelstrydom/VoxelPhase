//! Each cell's depth-averaged velocity, read off its faces once a step for
//! the chunks whose water moved, so that queries and the mesher look it up.
//!
//! On each axis, a cell's velocity is the mean over its faces of the
//! discharge over the mean depth either side (its own, at the map's edge),
//! taken as at least
//! `MEASURED_DEPTH`: dividing by a film's own depth would make a trickle a
//! torrent, and a film that moves still reads as moving.

use nalgebra::Vector2;

use super::cells::FieldCells;
use super::faces::Axis;
use super::field::WET_DEPTH;

/// Least depth a face's discharge is divided by, m.
const MEASURED_DEPTH: f64 = 0.01;

/// Per cell: the sum of its faces' velocities, and how many faces, by axis.
#[derive(Debug, Clone, Copy, Default)]
struct Tally {
    sum: Vector2<f32>,
    count: Vector2<f32>,
}

impl Tally {
    fn add(&mut self, axis: Axis, u: f32) {
        match axis {
            Axis::X => {
                self.sum.x += u;
                self.count.x += 1.0;
            }
            Axis::Z => {
                self.sum.y += u;
                self.count.y += 1.0;
            }
        }
    }

    fn mean(&self) -> Vector2<f32> {
        let mean = |s: f32, n: f32| if n > 0.0 { s / n } else { 0.0 };
        Vector2::new(
            mean(self.sum.x, self.count.x),
            mean(self.sum.y, self.count.y),
        )
    }
}

/// Reads currents. Holds only scratch space between calls.
#[derive(Debug, Default)]
pub(super) struct Currents {
    /// Per cell of the chunk being read.
    tally: Vec<Tally>,
}

impl Currents {
    /// Read the velocity of every cell in `slots` off its faces: those its
    /// chunk owns, and those that reach into it.
    pub fn refresh(&mut self, cells: &mut FieldCells, slots: &[usize]) {
        for &slot in slots {
            self.read(cells, slot);
            let water = &mut cells.water[slot];
            for ((velocity, tally), &depth) in
                (water.velocity.iter_mut().zip(&self.tally)).zip(&water.depth)
            {
                *velocity = if depth > WET_DEPTH {
                    tally.mean()
                } else {
                    Vector2::zeros()
                };
            }
        }
    }

    /// Tally the faces round the cells of chunk `slot`.
    fn read(&mut self, cells: &FieldCells, slot: usize) {
        let (ground, flow) = (&cells.ground[slot], &cells.flow[slot]);
        let depth = &cells.water[slot].depth;
        self.tally.clear();
        self.tally.resize(ground.len(), Tally::default());
        let speed = |q: f32, depth: f64| q / depth.max(MEASURED_DEPTH) as f32;
        for inbound in &ground.inbound {
            let face = cells.face(inbound.face);
            let mean = 0.5 * (cells.depth(cells.owner(inbound.face)) + cells.depth(face.b));
            let u = speed(cells.q(inbound.face), mean);
            self.tally[inbound.cell as usize].add(face.axis, u);
        }
        for (face, &q) in ground.faces.iter().zip(&flow.q) {
            let u = speed(q, 0.5 * (depth[face.a as usize] + cells.depth(face.b)));
            self.tally[face.a as usize].add(face.axis, u);
            if face.b.slot as usize == slot {
                self.tally[face.b.flat as usize].add(face.axis, u);
            }
        }
        for (face, &q) in ground.boundary.iter().zip(&flow.out) {
            let u = speed(face.outward * q, depth[face.cell as usize]);
            self.tally[face.cell as usize].add(face.axis, u);
        }
    }
}
