//! The flow law: shallow water on the span cells, by the local inertial
//! scheme (Bates, Horritt & Fewtrell 2010).
//!
//! ```text
//!   faces  q ← (q − g·h_f·dt·∂η/∂x) / (1 + g·dt·n²·|q| / h_f^(7/3))    momentum
//!          |q| ≤ Fr_max · h_f · √(g·h_f)                             a brink's limit
//!          q ← its conduit's, where it runs full under a roof        (`conduits`)
//!          q ← what its cells can give and take of it                (`limits`)
//!   cells  h += dt · Σ q·w / A                                       volume
//! ```
//!
//! Volume moves only across faces, and each face moves the same amount out
//! of one cell as into another, so water is conserved exactly up to
//! rounding.
//!
//! The cell that takes a face's water is the one across it, unless the
//! water falls there (`ChunkFlow::flight`): then it goes into the air, the
//! cell at the foot of the cliff gets none of it, and its fall brings it down
//! where its arc does (`falls`), with the momentum it lands with
//! (`FieldCells::pushes`).
//!
//! Each pass of a substep writes only its chunk's own faces or cells, and
//! reads whatever it needs of the others' as the pass before left it.

use super::cells::{FieldCells, CELL_AREA};
use super::conduits;
use super::conduits::is_pressed;
use super::faces::{Face, FaceRef};
use super::flows::{Flows, Taker};
use super::foam::{BREAKING_SPEED, MEASURED_DEPTH};
use super::limits::Limits;
use crate::water::geometry::COLUMN_SIZE;

/// Gravity, m/s².
const G: f32 = 9.81;

/// Least step between two cells' surfaces at which their face is noted as
/// a brink, m: a little under the least water falls across
/// (`falls::LEAST_STEP`), since the water moves on before falls are found.
pub(super) const BRINK_STEP: f32 = 0.2;

/// Steepest slope of the surface whose pull a push on a face may match:
/// landing water tilts the pool away from its foot by no more.
const PUSH_SLOPE: f32 = 0.05;

/// Face width and the distance between cell centres, m.
const DX: f32 = COLUMN_SIZE;

/// Depth a flux must change a sleeping chunk's cell by to wake the chunk, m.
const WAKE_DEPTH: f64 = 1.0e-5;

/// The constants of the flow law.
#[derive(Debug, Clone, Copy)]
pub struct FlowParams {
    /// Manning's roughness, s/m^(1/3): a natural channel's.
    pub manning_n: f32,
    /// The fastest flow a face carries, as a Froude number over its depth.
    /// The local inertial scheme has no upwinding and grows unstable above
    /// about 1; over a cliff's edge the cap stands in for critical flow.
    pub froude_limit: f32,
    /// Flow depth at a face below which it carries nothing, m.
    pub dry_depth: f32,
    /// Share of the stable step `dx / (√(g·h) + |u|)` a substep takes.
    pub courant: f32,
    /// How quickly a face's water evens out its speed with that of the faces
    /// behind and ahead of it on its axis, 1/s (after the θ of de Almeida et
    /// al. 2012): it damps the grid-scale oscillation the scheme shows over
    /// deep, slow water. A rate, so that water runs the same however short
    /// its steps are.
    pub mixing: f32,
    /// Linear drag on slow, deep water, 1/s, scaled by
    /// `exp(−|u| / still_speed) · h / (h + still_depth)`. It stands in for
    /// the turbulence and wind that stop a pond sloshing, which the scheme
    /// has no term for: without it a seiche of a centimetre runs for minutes
    /// and keeps its water awake. Where Manning friction is strong, in a
    /// river metres a second or a sheet centimetres deep, it fades away.
    pub still_drag: f32,
    /// Speed over which `still_drag` fades, m/s.
    pub still_speed: f32,
    /// Depth at which `still_drag` is half on, m.
    pub still_depth: f32,
}

impl Default for FlowParams {
    fn default() -> Self {
        Self {
            manning_n: 0.035,
            froude_limit: 1.0,
            dry_depth: 1.0e-3,
            courant: 0.7,
            mixing: 6.3,
            still_drag: 0.3,
            still_speed: 0.1,
            still_depth: 0.5,
        }
    }
}

/// What one frame's stepping did.
#[derive(Debug, Clone, Copy, Default)]
pub struct StepStats {
    pub substeps: u32,
    /// Chunks stepped, and faces evaluated over all substeps.
    pub chunks: u32,
    pub faces: u64,
    /// Volume let out through boundary faces, m³: positive to the void or
    /// the sea, negative when the sea flowed in.
    pub boundary_out: f64,
}

/// What came of stepping the field: what it did, and the faces it met that
/// others look at, each list by chunk and then by face.
#[derive(Debug, Clone, Default)]
pub struct Stepped {
    pub stats: StepStats,
    /// The faces whose cells' surfaces stood `BRINK_STEP` apart as the last
    /// substep began: the only ones water may be falling over.
    pub brinks: Vec<FaceRef>,
    /// The faces whose water stood against their roofs as the step ended:
    /// every conduit runs through at least one.
    pub pressed: Vec<FaceRef>,
    /// The faces whose water ran at `foam::BREAKING_SPEED` or more as the
    /// step ended: the only ones whose water may be breaking into foam.
    pub fast: Vec<FaceRef>,
}

/// A face as a substep begins, so that every face's update reads its
/// neighbours' old values.
#[derive(Debug, Clone, Copy, Default)]
struct Carried {
    /// Its discharge, m²/s.
    q: f32,
    /// The depth it carries it at, m: how deep the water flows through it, or
    /// none in a conduit, whose water is driven by its ends and stands to the
    /// open water beside it as a wall does.
    depth: f32,
    /// How far the surface across it stands over its owner's, m.
    step: f32,
}

/// Steps the field. Holds only scratch space between calls.
#[derive(Debug, Default)]
pub struct FieldSolver {
    pub params: FlowParams,
    /// Chunks stepped this frame: the awake ones and those owning faces into
    /// them.
    stepped: Vec<usize>,
    /// Chunks with a cell a stepped face gives to or takes from: the
    /// stepped ones and their +x and +z neighbours.
    touched: Vec<usize>,
    /// Per chunk: whether it is stepped this frame.
    is_stepped: Vec<bool>,
    /// Per stepped chunk, per face.
    carried: Vec<Vec<Carried>>,
    /// Per stepped chunk: the brinks it met last, by face.
    brinks: Vec<Vec<u32>>,
    limits: Limits,
}

impl FieldSolver {
    pub fn new(params: FlowParams) -> Self {
        Self {
            params,
            ..Self::default()
        }
    }

    /// The longest stable substep over the stepped chunks.
    fn stable_step(&self, cells: &FieldCells) -> f32 {
        let deepest = (self.stepped.iter())
            .flat_map(|&slot| &cells.water[slot].depth)
            .fold(0.0f64, |deepest, &h| deepest.max(h));
        let wave = (G * deepest as f32).sqrt() * (1.0 + self.params.froude_limit);
        if wave <= 0.0 {
            f32::INFINITY
        } else {
            self.params.courant * DX / wave
        }
    }

    /// Choose this frame's chunks: every awake chunk, and every chunk whose
    /// faces reach into one.
    fn choose_chunks(&mut self, cells: &FieldCells) {
        let count = cells.len();
        let width = cells.width().max(1) as usize;
        // The chunks a chunk's own faces reach into: to its +x and its +z.
        let beyond = |slot: usize| {
            let east = (slot % width + 1 < width).then_some(slot + 1);
            let north = Some(slot + width).filter(|&s| s < count);
            [east, north].into_iter().flatten()
        };
        self.stepped.clear();
        self.stepped.extend(
            (0..count).filter(|&slot| {
                cells.awake(slot) || beyond(slot).any(|across| cells.awake(across))
            }),
        );
        self.touched.clear();
        for &slot in &self.stepped {
            self.touched.push(slot);
            self.touched.extend(beyond(slot));
        }
        self.touched.sort_unstable();
        self.touched.dedup();
        self.is_stepped.clear();
        self.is_stepped.resize(count, false);
        for &slot in &self.stepped {
            self.is_stepped[slot] = true;
        }
        self.carried.resize_with(count, Vec::new);
        self.brinks.resize_with(count, Vec::new);
        self.limits.lay_out(cells, &self.touched);
    }

    /// Advance the field by `dt` seconds, in as many substeps as stability
    /// needs.
    pub fn step(&mut self, cells: &mut FieldCells, dt: f32) -> Stepped {
        self.choose_chunks(cells);
        let mut stats = StepStats {
            chunks: self.stepped.len() as u32,
            ..StepStats::default()
        };
        if self.stepped.is_empty() {
            return Stepped {
                stats,
                ..Stepped::default()
            };
        }
        stats.substeps = (dt / self.stable_step(cells)).ceil().max(1.0) as u32;
        let h = dt / stats.substeps as f32;
        for _ in 0..stats.substeps {
            push_faces(cells, &self.params, h);
            self.update_faces(cells, h);
            conduits::drive(cells, &self.params, h);
            let flows = Flows {
                cells,
                stepped: &self.is_stepped,
                dt: h,
            };
            self.limits.fit(flows, &self.touched);
            stats.boundary_out += self.move_water(cells, h);
        }
        let faces: usize = (self.stepped.iter())
            .map(|&slot| cells.ground[slot].faces.len())
            .sum();
        stats.faces = faces as u64 * stats.substeps as u64;
        self.note_faces(cells, stats)
    }

    /// The momentum update on every stepped face.
    fn update_faces(&mut self, cells: &mut FieldCells, dt: f32) {
        for &slot in &self.stepped {
            carry(cells, slot, &mut self.carried[slot]);
        }
        let share = 1.0 - (-self.params.mixing * dt).exp();
        for &slot in &self.stepped {
            let mut flow = std::mem::take(&mut cells.flow[slot]);
            let mut brinks = std::mem::take(&mut self.brinks[slot]);
            brinks.clear();
            let p = &self.params;
            let ground = &cells.ground[slot];
            for (index, face) in ground.faces.iter().enumerate() {
                let was = self.carried[slot][index];
                let in_conduit = flow.conduit[index].is_some();
                if !in_conduit && was.depth <= p.dry_depth {
                    flow.q[index] = 0.0;
                    continue;
                }
                if was.step.abs() >= BRINK_STEP {
                    brinks.push(index as u32);
                }
                if !in_conduit {
                    let mixed = self.mixed(cells, face, was, share);
                    flow.q[index] = inertial(mixed, was.depth, was.step / DX, dt, p);
                }
            }
            let depth = &cells.water[slot].depth;
            for (face, out) in ground.boundary.iter().zip(&mut flow.out) {
                let bed = ground.bed[face.cell as usize];
                let surface = (bed as f64 + depth[face.cell as usize]) as f32;
                *out = boundary_discharge(bed, surface, face.outside, p);
            }
            cells.flow[slot] = flow;
            self.brinks[slot] = brinks;
        }
    }

    /// A face's discharge at the start of the substep, `was`, once its water
    /// has evened out `share` of its speed with that of the faces behind and
    /// ahead of it, half with each. Two faces trade speed over the shallower
    /// of their depths, so that what the one gains the other loses. Over a
    /// face's own depth, a thin fast film would lend its speed to all the deep
    /// water beside it, and drive it from nothing; and traded as discharge, a
    /// river's flow would run up into the films on its banks. With a missing
    /// or dry neighbour a face trades nothing, as with a wall: evened out with
    /// a dry face's nothing, every face of a river running diagonally, each
    /// with dry bank ahead of it, would drag and hold the river 20 cm high.
    /// A face in a chunk not stepped this frame has not moved, so what it
    /// carries now is what it carried then.
    fn mixed(&self, cells: &FieldCells, face: &Face, was: Carried, share: f32) -> f32 {
        let speed = was.q / was.depth;
        let gained = |beside: Option<FaceRef>| {
            let Some(at) = beside else {
                return 0.0;
            };
            let slot = at.slot as usize;
            let (q, depth) = if self.is_stepped[slot] {
                let there = &self.carried[slot][at.index as usize];
                (there.q, there.depth)
            } else {
                (cells.q(at), carried_depth(cells, at))
            };
            if depth > self.params.dry_depth {
                (q / depth - speed) * was.depth.min(depth)
            } else {
                0.0
            }
        };
        was.q + 0.5 * share * (gained(face.behind) + gained(face.ahead))
    }

    /// Move the water of every stepped flow, as limited: out of the cell that
    /// gives it, and into the one across or into the air where it falls.
    /// Returns the volume that left the field through boundary faces.
    fn move_water(&self, cells: &mut FieldCells, dt: f32) -> f64 {
        let mut boundary_out = 0.0;
        for &slot in &self.touched {
            let mut depth = std::mem::take(&mut cells.water[slot].depth);
            let flows = Flows {
                cells,
                stepped: &self.is_stepped,
                dt,
            };
            let mut most = 0.0f64;
            flows.round(slot, |flow| {
                let moved = self.limits.moved(&flows, &flow);
                if let Taker::Across(taker) = flow.taker {
                    if taker.slot as usize == slot {
                        depth[taker.flat as usize] += moved / CELL_AREA;
                        most = most.max(moved);
                    }
                }
                if flow.giver.slot as usize == slot {
                    depth[flow.giver.flat as usize] -= moved / CELL_AREA;
                    most = most.max(moved);
                }
            });
            for (cell, volume) in flows.past_edge(slot) {
                let moved = volume * self.limits.past_edge(slot, cell, volume < 0.0);
                depth[cell] -= moved / CELL_AREA;
                boundary_out += moved;
            }
            cells.water[slot].depth = depth;
            if most / CELL_AREA > WAKE_DEPTH && !cells.awake(slot) {
                cells.wake(slot);
            }
        }
        // What moved over each face is its discharge from here on.
        let (mut cut, mut sent) = (Vec::new(), Vec::new());
        for &slot in &self.stepped {
            let flows = Flows {
                cells,
                stepped: &self.is_stepped,
                dt,
            };
            flows.own(slot, |flow| {
                let moved = self.limits.moved(&flows, &flow);
                if let Taker::Air(flight) = flow.taker {
                    sent.push((flight, moved));
                }
                if moved < flow.volume {
                    cut.push((flow.face.index, (moved / flow.volume) as f32));
                }
            });
            let flow = &mut cells.flow[slot];
            for (flight, moved) in sent.drain(..) {
                flow.flights[flight as usize].aloft += moved;
            }
            for (index, share) in cut.drain(..) {
                flow.q[index as usize] *= share;
            }
            for (face, out) in cells.ground[slot].boundary.iter().zip(&mut flow.out) {
                let share = (self.limits).past_edge(slot, face.cell as usize, *out < 0.0);
                if share < 1.0 {
                    *out *= share as f32;
                }
            }
        }
        boundary_out
    }

    /// Note, as the step ends, the brinks the last substep met, and the
    /// stepped faces whose water stands against their roofs and whose water
    /// runs fast.
    fn note_faces(&self, cells: &FieldCells, stats: StepStats) -> Stepped {
        let mut stepped = Stepped {
            stats,
            ..Stepped::default()
        };
        for &slot in &self.stepped {
            let brinks = self.brinks[slot].iter().map(|&index| FaceRef {
                slot: slot as u32,
                index,
            });
            stepped.brinks.extend(brinks);
            let flow = &cells.flow[slot];
            for (at, was) in cells.faces(slot).zip(&self.carried[slot]) {
                if is_pressed(cells, at) {
                    stepped.pressed.push(at);
                }
                let running = flow.conduit[at.index as usize].is_none()
                    && cells.q(at).abs() >= BREAKING_SPEED * was.depth.max(MEASURED_DEPTH);
                if running {
                    stepped.fast.push(at);
                }
            }
        }
        // A conduit's water runs into whatever stands where it comes out.
        for conduit in &cells.conduits {
            let (first, last) = (conduit.faces[0], conduit.faces[conduit.faces.len() - 1]);
            let q = cells.q(first);
            if q.abs() >= BREAKING_SPEED * conduit.throat {
                stepped.fast.push(if q > 0.0 { last } else { first });
            }
        }
        stepped
    }
}

/// Take down what each face of chunk `slot` carries, as a substep begins.
fn carry(cells: &FieldCells, slot: usize, carried: &mut Vec<Carried>) {
    let (ground, depth) = (&cells.ground[slot], &cells.water[slot].depth);
    let flow = &cells.flow[slot];
    carried.clear();
    carried.extend(ground.faces.iter().enumerate().map(|(index, face)| {
        let own = ground.bed[face.a as usize] as f64 + depth[face.a as usize];
        let across = cells.surface(face.b);
        Carried {
            q: flow.q[index],
            depth: if flow.conduit[index].is_some() {
                0.0
            } else {
                face.flow_depth(own, across)
            },
            step: (across - own) as f32,
        }
    }));
}

/// The depth the face `at` carries its water at (`Carried::depth`).
fn carried_depth(cells: &FieldCells, at: FaceRef) -> f32 {
    if cells.flow[at.slot as usize].conduit[at.index as usize].is_some() {
        0.0
    } else {
        cells.flow_depth(at)
    }
}

/// Have landing water shove the faces beside it (`FieldCells::pushes`),
/// before they are read: each towards the speed its push drives it to
/// and no faster, and no harder than gravity down `PUSH_SLOPE` would
/// push back. The scheme carries no momentum downstream, so what a
/// torrent lands with would otherwise heap the pool up at its foot.
fn push_faces(cells: &mut FieldCells, p: &FlowParams, dt: f32) {
    for i in 0..cells.pushes.len() {
        let push = cells.pushes[i];
        let depth = cells.flow_depth(push.face);
        if depth <= p.dry_depth {
            continue;
        }
        let q = cells.q(push.face);
        let most = G * depth * PUSH_SLOPE;
        let pushed = q + push.rate.clamp(-most, most) * dt;
        let driven = push.speed * depth;
        *cells.q_mut(push.face) = if push.speed >= 0.0 {
            pushed.min(driven.max(q))
        } else {
            pushed.max(driven.min(q))
        };
    }
}

/// The update of a boundary face. To the void, a free overfall. To the sea,
/// a radiating edge (Flather 1976): the outflow is the long-wave speed times
/// the surface's height over sea level, so a wave reaching the edge leaves
/// the map instead of reflecting off a wall of water held at one level.
fn boundary_discharge(bed: f32, surface: f32, outside: Option<f32>, p: &FlowParams) -> f32 {
    match outside {
        None => {
            let depth = surface - bed;
            if depth <= p.dry_depth {
                0.0
            } else {
                p.froude_limit * depth * (G * depth).sqrt()
            }
        }
        Some(sea) => {
            let depth = surface.max(sea) - bed;
            if depth <= p.dry_depth {
                return 0.0;
            }
            let limit = p.froude_limit * depth * (G * depth).sqrt();
            ((G * depth).sqrt() * (surface - sea)).clamp(-limit, limit)
        }
    }
}

/// What holds back a discharge `q` flowing `depth` deep over `dt` seconds,
/// as the share of itself it loses: Manning friction and the still drag.
pub(super) fn friction(q: f32, depth: f32, dt: f32, p: &FlowParams) -> f32 {
    let still = p.still_drag * dt * (-(q.abs() / depth) / p.still_speed).exp() * depth
        / (depth + p.still_depth);
    still + G * dt * p.manning_n * p.manning_n * q.abs() / depth.powf(7.0 / 3.0)
}

/// One face's momentum: gravity down the surface's slope against Manning
/// friction and the still drag, treated implicitly so they never reverse the
/// flow, then capped.
fn inertial(q: f32, depth: f32, slope: f32, dt: f32, p: &FlowParams) -> f32 {
    let q = (q - G * depth * dt * slope) / (1.0 + friction(q, depth, dt, p));
    let limit = p.froude_limit * depth * (G * depth).sqrt();
    q.clamp(-limit, limit)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::water::field::limits::CUT_VOLUME;
    use crate::water::field::testing::{basin, cell, open, roofed};
    use crate::water::geometry::CHUNK_COLUMNS;

    #[test]
    fn a_cave_whose_way_on_is_shut_fills_no_fuller_than_its_roof() {
        // Deep water over columns 1 to 5 beside a cave 1 m high over
        // columns 6 to 11 that ends blind.
        let (_, mut cells) = basin(false, |i, _| match i {
            6..=11 => roofed(0.0, 1.0),
            12.. => open(50.0),
            _ => open(0.0),
        });
        for k in 1..CHUNK_COLUMNS - 1 {
            for i in 1..6 {
                *cells.depth_mut(cell(i, k)) = 4.0;
            }
        }
        let before = cells.volume();
        let mut solver = FieldSolver::default();
        let mut over = 0.0f64;
        for frame in 0..180 {
            // One long frame, as a blast's is.
            solver.step(&mut cells, if frame == 30 { 0.1 } else { 1.0 / 60.0 });
            for i in 6..=11 {
                over = over.max(-cells.room(cell(i, 5)));
            }
        }
        assert!(
            over < CUT_VOLUME / CELL_AREA,
            "{over} m over its roof, more than a cut not worth fitting again for"
        );
        assert!(cells.full(cell(11, 5)), "it has filled to its end");
        assert!((cells.volume() - before).abs() < 1.0e-9 * before);
    }
}
