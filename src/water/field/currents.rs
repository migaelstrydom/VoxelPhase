//! Each cell's depth-averaged velocity, read off its faces once a step for
//! the chunks whose water moved, so that queries and the mesher look it up.
//!
//! On each axis, a cell's velocity is the mean over its faces of the
//! discharge over the mean depth either side (its own, at the map's edge),
//! taken as at least
//! `MEASURED_DEPTH`: dividing by a film's own depth would make a trickle a
//! torrent, and a film that moves still reads as moving.

use nalgebra::Vector2;
use rayon::prelude::*;

use super::cells::FieldCells;
use super::faces::Axis;
use super::field::WET_DEPTH;
use super::solver::CHUNKS_A_TASK;

/// Least depth a face's discharge is divided by for its current, m.
pub(super) const MEASURED_DEPTH: f64 = 0.01;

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

/// Read the velocity of every cell in `slots` off its faces: those its chunk
/// owns, and those that reach into it.
pub(super) fn refresh(cells: &mut FieldCells, slots: &[usize]) {
    let mut read: Vec<(usize, Vec<Vector2<f32>>)> = (slots.iter())
        .map(|&slot| (slot, std::mem::take(&mut cells.water[slot].velocity)))
        .collect();
    let running: &FieldCells = cells;
    (read.par_iter_mut())
        .with_min_len(CHUNKS_A_TASK)
        .for_each_init(Vec::new, |tally, (slot, velocity)| {
            read_chunk(running, *slot, tally, velocity);
        });
    for (slot, velocity) in read {
        cells.water[slot].velocity = velocity;
    }
}

/// Read the velocity of every cell of chunk `slot`. `tally` is room to work
/// in.
fn read_chunk(
    cells: &FieldCells,
    slot: usize,
    tally: &mut Vec<Tally>,
    velocity: &mut [Vector2<f32>],
) {
    let (ground, flow) = (&cells.ground[slot], &cells.flow[slot]);
    let depth = &cells.water[slot].depth;
    tally.clear();
    tally.resize(ground.len(), Tally::default());
    let speed = |q: f32, depth: f64| q / depth.max(MEASURED_DEPTH) as f32;
    for inbound in &ground.inbound {
        let face = cells.face(inbound.face);
        let mean = 0.5 * (cells.depth(cells.owner(inbound.face)) + cells.depth(face.b));
        let u = speed(cells.q(inbound.face), mean);
        tally[inbound.cell as usize].add(face.axis, u);
    }
    for (face, &q) in ground.faces.iter().zip(&flow.q) {
        let u = speed(q, 0.5 * (depth[face.a as usize] + cells.depth(face.b)));
        tally[face.a as usize].add(face.axis, u);
        if face.b.slot as usize == slot {
            tally[face.b.flat as usize].add(face.axis, u);
        }
    }
    for (face, &q) in ground.boundary.iter().zip(&flow.out) {
        let u = speed(face.outward * q, depth[face.cell as usize]);
        tally[face.cell as usize].add(face.axis, u);
    }
    for ((velocity, tally), &depth) in velocity.iter_mut().zip(&*tally).zip(depth) {
        *velocity = if depth > WET_DEPTH {
            tally.mean()
        } else {
            Vector2::zeros()
        };
    }
}
