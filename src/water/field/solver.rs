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

use rayon::prelude::*;

use super::cells::{ChunkFlow, FieldCells, CELL_AREA};
use super::conduits;
use super::conduits::is_pressed;
use super::faces::{Face, FaceRef, Standing};
use super::flows::{Flows, Taker};
use super::foam::{BREAKING_SPEED, MEASURED_DEPTH};
use super::limits::Limits;
use super::open_sea;
use crate::water::geometry::COLUMN_SIZE;
use crate::water::GRAVITY;

/// Least step between two cells' surfaces at which their face is noted as
/// a brink, m: a little under the least water falls across
/// (`falls::LEAST_STEP`), since the water moves on before falls are found.
pub(super) const BRINK_STEP: f32 = 0.2;

/// Steepest slope of the surface whose pull a push on a face may match:
/// landing water tilts the pool away from its foot by no more.
const PUSH_SLOPE: f32 = 0.05;

/// Face width and the distance between cell centres, m.
const DX: f32 = COLUMN_SIZE;

/// Fewest chunks worth handing a thread: some 10 to 30 µs of work.
pub(super) const CHUNKS_A_TASK: usize = 4;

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
    /// Volume let out through boundary faces, and to open sea asleep, m³:
    /// positive to the void or the sea, negative when the sea flowed in.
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

/// One chunk's momentum update: what it writes, held apart from the cells
/// while it reads them.
struct Update {
    slot: usize,
    flow: ChunkFlow,
    /// The brinks it meets, by face.
    brinks: Vec<u32>,
}

/// Steps the field. Holds only scratch space between calls.
#[derive(Debug, Default)]
pub struct FieldSolver {
    pub params: FlowParams,
    /// Chunks with a face that runs this frame (`FieldCells::runs`): the
    /// awake ones, those with a face into one, and those a conduit runs
    /// through.
    stepped: Vec<usize>,
    /// Chunks with a cell such a face gives to or takes from: the stepped
    /// ones and their +x and +z neighbours.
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
        let wave = (GRAVITY * deepest as f32).sqrt() * (1.0 + self.params.froude_limit);
        if wave <= 0.0 {
            f32::INFINITY
        } else {
            self.params.courant * DX / wave
        }
    }

    /// Choose this frame's chunks.
    fn choose_chunks(&mut self, cells: &FieldCells) {
        let count = cells.len();
        self.is_stepped.clear();
        self.is_stepped.extend(
            (0..count).map(|slot| {
                cells.awake(slot) || cells.beyond(slot).any(|across| cells.awake(across))
            }),
        );
        for at in cells.conduits.iter().flat_map(|conduit| &conduit.faces) {
            self.is_stepped[at.slot as usize] = true;
        }
        self.stepped.clear();
        (self.stepped).extend((0..count).filter(|&slot| self.is_stepped[slot]));
        self.touched.clear();
        for &slot in &self.stepped {
            self.touched.push(slot);
            self.touched.extend(cells.beyond(slot));
        }
        self.touched.sort_unstable();
        self.touched.dedup();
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
            self.limits.fit(Flows { cells, dt: h }, &self.touched);
            stats.boundary_out += self.move_water(cells, h);
            self.cut_discharges(cells, h);
        }
        self.note_faces(cells, stats)
    }

    /// The momentum update on every face the flow law steps, on threads: most
    /// of what a step costs.
    fn update_faces(&mut self, cells: &mut FieldCells, dt: f32) {
        let is_stepped = &self.is_stepped;
        (self.carried.par_iter_mut().enumerate())
            .with_min_len(CHUNKS_A_TASK)
            .filter(|(slot, _)| is_stepped[*slot])
            .for_each(|(slot, carried)| carry(cells, slot, carried));
        let mut updates: Vec<Update> = (self.stepped.iter())
            .map(|&slot| Update {
                slot,
                flow: std::mem::take(&mut cells.flow[slot]),
                brinks: std::mem::take(&mut self.brinks[slot]),
            })
            .collect();
        let share = 1.0 - (-self.params.mixing * dt).exp();
        (updates.par_iter_mut())
            .with_min_len(CHUNKS_A_TASK)
            .for_each(|update| self.update_chunk(cells, update, share, dt));
        for Update { slot, flow, brinks } in updates {
            cells.flow[slot] = flow;
            self.brinks[slot] = brinks;
        }
    }

    /// The momentum update on the faces of one chunk, `share` of each one's
    /// speed evened out (`mixed`). One asleep steps only the faces it shares
    /// with a chunk awake.
    fn update_chunk(&self, cells: &FieldCells, update: &mut Update, share: f32, dt: f32) {
        let Update { slot, flow, brinks } = update;
        let (p, ground, awake) = (&self.params, &cells.ground[*slot], cells.awake(*slot));
        brinks.clear();
        for (index, (face, &was)) in ground.faces.iter().zip(&self.carried[*slot]).enumerate() {
            if !awake && !cells.awake(face.b.slot as usize) {
                continue;
            }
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
        if !awake {
            return;
        }
        let depth = &cells.water[*slot].depth;
        for (face, out) in ground.boundary.iter().zip(&mut flow.out) {
            let bed = ground.bed[face.cell as usize];
            let surface = (bed as f64 + depth[face.cell as usize]) as f32;
            *out = boundary_discharge(bed, surface, face.outside, p);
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
    /// A chunk with no face that runs is not written to, so what stands on its
    /// faces is still there to read.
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

    /// Move the water of every flow, as limited, out of the cell that gives it
    /// and into the one across. Returns the volume that left the field
    /// through boundary faces, and into open sea holding its level.
    fn move_water(&self, cells: &mut FieldCells, dt: f32) -> f64 {
        let mut boundary_out = 0.0;
        for &slot in &self.touched {
            let mut depth = std::mem::take(&mut cells.water[slot].depth);
            let before = (cells.activity[slot].holds_sea).then(|| depth.clone());
            let flows = Flows { cells, dt };
            flows.round(slot, |flow| {
                let moved = self.limits.moved(&flows, &flow);
                if let Taker::Across(taker) = flow.taker {
                    if taker.slot as usize == slot {
                        depth[taker.flat as usize] += moved / CELL_AREA;
                    }
                }
                if flow.giver.slot as usize == slot {
                    depth[flow.giver.flat as usize] -= moved / CELL_AREA;
                }
            });
            for (cell, volume) in flows.past_edge(slot) {
                let moved = volume * self.limits.past_edge(slot, cell, volume < 0.0);
                depth[cell] -= moved / CELL_AREA;
                boundary_out += moved;
            }
            cells.water[slot].depth = depth;
            if let Some(before) = before {
                boundary_out += open_sea::hold(cells, slot, &before);
            }
        }
        boundary_out
    }

    /// Have each face carry on only what moved over it, and each flight take
    /// up what fell.
    fn cut_discharges(&self, cells: &mut FieldCells, dt: f32) {
        let (mut cut, mut fell) = (Vec::new(), Vec::new());
        for &slot in &self.stepped {
            if self.limits.moves_all(cells, slot) {
                continue;
            }
            let flows = Flows { cells, dt };
            flows.own(slot, |flow| {
                let moved = self.limits.moved(&flows, &flow);
                if let Taker::Air(flight) = flow.taker {
                    fell.push((flight, moved));
                }
                if moved < flow.volume {
                    cut.push((flow.face.index, (moved / flow.volume) as f32));
                }
            });
            let flow = &mut cells.flow[slot];
            for (flight, moved) in fell.drain(..) {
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
    }

    /// Note, as the step ends, how many faces the flow law stepped, the brinks
    /// the last substep met, and the faces whose water stands against their
    /// roofs and whose water runs fast.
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
                if !cells.steps(at) {
                    continue;
                }
                stepped.stats.faces += stats.substeps as u64;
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
        let own = Standing {
            surface: ground.bed[face.a as usize] as f64 + depth[face.a as usize],
            depth: depth[face.a as usize],
        };
        let across = cells.standing(face.b);
        Carried {
            q: flow.q[index],
            depth: if flow.conduit[index].is_some() {
                0.0
            } else {
                face.flow_depth(own, across)
            },
            step: (across.surface - own.surface) as f32,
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
        if depth <= p.dry_depth || !cells.steps(push.face) {
            continue;
        }
        let q = cells.q(push.face);
        let most = GRAVITY * depth * PUSH_SLOPE;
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
                p.froude_limit * depth * (GRAVITY * depth).sqrt()
            }
        }
        Some(sea) => {
            let depth = surface.max(sea) - bed;
            if depth <= p.dry_depth {
                return 0.0;
            }
            let limit = p.froude_limit * depth * (GRAVITY * depth).sqrt();
            ((GRAVITY * depth).sqrt() * (surface - sea)).clamp(-limit, limit)
        }
    }
}

/// What holds back a discharge `q` flowing `depth` deep over `dt` seconds,
/// as the share of itself it loses: Manning friction and the still drag.
pub(super) fn friction(q: f32, depth: f32, dt: f32, p: &FlowParams) -> f32 {
    let still = p.still_drag * dt * (-(q.abs() / depth) / p.still_speed).exp() * depth
        / (depth + p.still_depth);
    still + GRAVITY * dt * p.manning_n * p.manning_n * q.abs() / depth.powf(7.0 / 3.0)
}

/// One face's momentum: gravity down the surface's slope against Manning
/// friction and the still drag, treated implicitly so they never reverse the
/// flow, then capped.
fn inertial(q: f32, depth: f32, slope: f32, dt: f32, p: &FlowParams) -> f32 {
    let q = (q - GRAVITY * depth * dt * slope) / (1.0 + friction(q, depth, dt, p));
    let limit = p.froude_limit * depth * (GRAVITY * depth).sqrt();
    q.clamp(-limit, limit)
}

#[cfg(test)]
mod tests {
    use super::super::currents;
    use super::*;
    use crate::water::field::limits::CUT_VOLUME;
    use crate::water::field::testing::{basin, cell, chunks_of, open, roofed};
    use crate::water::geometry::{Column, CHUNK_COLUMNS};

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

    /// Water that has run, to the bit, and the faces its last step noted.
    struct Ran {
        depths: Vec<u64>,
        discharges: Vec<u32>,
        velocities: Vec<u32>,
        noted: Vec<FaceRef>,
    }

    /// A heap of water let go over 6 × 5 chunks of rolling ground with caves
    /// under it here and there, stepped on `threads` threads.
    fn let_go(threads: usize) -> Ran {
        let ground = |i: i32, k: i32| (0.7 * i as f32).sin() + (0.4 * k as f32).cos();
        let (graph, mut cells) = chunks_of(6, 5, None, |i, k| {
            let ground = ground(i, k);
            let cave = (i % 7 < 3).then(|| roofed(ground - 2.0, ground - 1.2));
            cave.into_iter().chain([open(ground)]).collect()
        });
        for (i, k) in (20..60).flat_map(|i| (10..50).map(move |k| (i, k))) {
            for (ordinal, span) in graph.spans(Column::new(i, k)).iter().enumerate() {
                let at = (cells.index(&graph, Column::new(i, k), ordinal as u8)).unwrap();
                let room = (span.ceiling - span.bed) as f64;
                *cells.depth_mut(at) = (3.0 - 0.02 * (i - 20) as f64).min(room);
            }
        }
        let every: Vec<usize> = (0..cells.len()).collect();
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build();
        let noted = pool.unwrap().install(|| {
            let mut solver = FieldSolver::default();
            let mut noted = Vec::new();
            for _ in 0..90 {
                let stepped = solver.step(&mut cells, 1.0 / 60.0);
                conduits::find(&mut cells, &stepped.pressed);
                currents::refresh(&mut cells, &every);
                noted = [stepped.brinks, stepped.pressed, stepped.fast].concat();
            }
            noted
        });
        let depths = cells.water.iter().flat_map(|water| &water.depth);
        let discharges = (cells.flow.iter()).flat_map(|flow| flow.q.iter().chain(&flow.out));
        let velocities = (cells.water.iter()).flat_map(|water| water.velocity.iter().flatten());
        Ran {
            depths: depths.map(|depth| depth.to_bits()).collect(),
            discharges: discharges.map(|q| q.to_bits()).collect(),
            velocities: velocities.map(|v| v.to_bits()).collect(),
            noted,
        }
    }

    #[test]
    fn water_runs_the_same_to_the_bit_on_one_thread_and_on_many() {
        let (one, many) = (let_go(1), let_go(4));
        let runs = one.discharges.iter().filter(|&&q| f32::from_bits(q) != 0.0);
        assert!(
            runs.count() > 5000 && !one.noted.is_empty(),
            "it is running"
        );
        assert!(one.depths == many.depths, "the depths differ");
        assert!(one.discharges == many.discharges, "the discharges differ");
        assert!(one.velocities == many.velocities, "the velocities differ");
        assert!(one.noted == many.noted, "the faces noted differ");
    }
}
