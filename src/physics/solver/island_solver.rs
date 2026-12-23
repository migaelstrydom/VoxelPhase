//! The velocity phase of one island, self-contained so islands can run on
//! separate threads.
//!
//! ```text
//!   &Arena<RigidBody> ──gather──▶ IslandSolver ──▶ warm start ──▶ iterations
//!   (shared, read-only)            own SolverBodies,               │
//!                                  ContactRows, joint slots        ▼
//!                                                    velocities, scattered to
//!                                                    the arena after every
//!                                                    island is done
//! ```
//!
//! An island touches no movable body another island touches, so what it
//! reads from the arena is not changed by any other island's solve, and its
//! results do not depend on which island runs first or on which thread.
//!
//! A small island is swept by one thread, manifold after manifold. A
//! bigger one, a pile, is cut into slabs ([`Slabs`]) swept by a team, and comes out the same bit for bit: how many
//! threads take part, and where the line is drawn, change only the time taken.

use generational_arena::Arena;
use nalgebra::Point3;

use crate::physics::body::RigidBody;
use crate::physics::constraint::types::ConstraintRow;
use crate::physics::handle::RigidBodyHandle;
use crate::physics::pipeline::pair::SolverManifold;

use super::body_pair::LeverOrigins;
use super::conditioning::ManifoldConditions;
use super::constraint_row::{solve_constraint_row, warm_start_constraint_row, RowSlots};
use super::contact_row::{ContactRows, ManifoldPair, ManifoldRows};
use super::coupled_row::{
    resolve_coupled_slots, solve_coupled_row, warm_start_coupled_row, CoupledSlots,
};
use super::friction::{manifold_friction_projection, solve_friction_impulse};
use super::impulse_row::PairVector;
use super::iteration_budget::IterationBudget;
use super::normal::solve_normal_impulse;
use super::normal_block::solve_normal_block;
use super::pgs_ngs::PgsNgsConfig;
use super::shared_slice::SharedSlice;
use super::slabs::{Item, Slabs};
use super::solver_bodies::{SolverBodies, SolverBody};
use super::team::{run_queues, Jobs};
use super::torsional::solve_torsional_impulse;
use super::warm_start::warm_start_contact;

/// A manifold handed to an island, with its index in the substep's manifold
/// slice — the index its manifold conditions are kept under.
pub(crate) type IslandManifold<'a> = (usize, &'a mut SolverManifold);

/// When and how one island is shared between threads. Only the time a solve
/// takes depends on it, never the result.
#[derive(Debug, Clone, Copy)]
pub struct TeamConfig {
    /// The most threads that work on one island, each on a slab of it. A
    /// thread the system pauses holds up the slabs beside its own, so this is
    /// fewer than the machine's fast cores: the rest of the game needs some.
    pub threads: usize,
    /// The fewest manifolds worth a slab. An island too small for two slabs
    /// stays on one thread.
    pub min_slab: usize,
}

impl Default for TeamConfig {
    fn default() -> Self {
        Self {
            threads: 6,
            min_slab: 30,
        }
    }
}

impl TeamConfig {
    /// How many threads an island of `manifolds` is worth, when there are
    /// `in_piles` manifolds in all the islands big enough to be cut: those
    /// are solved at the same time, and share the threads by size.
    pub fn threads_for(&self, manifolds: usize, in_piles: usize) -> usize {
        let share = (self.threads * manifolds + in_piles / 2) / in_piles.max(1);
        share.min(manifolds / self.min_slab).max(1)
    }

    /// Whether an island of `manifolds` is big enough to be cut.
    pub fn is_pile(&self, manifolds: usize) -> bool {
        manifolds >= 2 * self.min_slab
    }
}

/// Working state for solving one island's velocities. Kept between substeps
/// so its buffers are reused.
#[derive(Debug, Default)]
pub(crate) struct IslandSolver {
    /// Velocities of every body the island's rows touch.
    solver_bodies: SolverBodies,
    /// The island's contact rows, in the order of its manifolds.
    contact_rows: ContactRows,
    /// Where each of the island's joint rows' bodies is in `joint_bodies`.
    constraint_slots: Vec<RowSlots>,
    /// Where each joint row's coupled siblings sit in the island's rows;
    /// `None` for a row bounded on its own.
    coupled_slots: Vec<Option<CoupledSlots>>,
    /// The island's contact measurements, which set its iteration count.
    budget: IterationBudget,
    /// The island in slabs, when a team solves it.
    slabs: Slabs,
    /// Slots of the bodies the joint rows act on, each once.
    joint_bodies: Vec<usize>,
    /// Those bodies' velocities while the joint rows are swept.
    joint_velocities: Vec<SolverBody>,
}

impl IslandSolver {
    /// Warm-start and iterate the island's rows, on up to `threads` threads. The resulting velocities stay
    /// in the island solver until [`IslandSolver::scatter`].
    pub fn solve(
        &mut self,
        bodies: &Arena<RigidBody>,
        manifolds: &mut [IslandManifold],
        constraint_rows: &mut [&mut ConstraintRow],
        conditions: &ManifoldConditions,
        origins: LeverOrigins,
        config: &PgsNgsConfig,
        threads: usize,
    ) {
        let shared = threads > 1;

        self.prepare(
            bodies,
            manifolds,
            constraint_rows,
            conditions,
            origins,
            shared,
        );
        self.note_approach(manifolds);
        self.budget.measure(
            manifolds.iter().map(|(_, m)| &**m),
            self.contact_rows.pairs(),
            self.solver_bodies.len(),
        );

        let sweeps = 1 + self.budget.iterations(config.solver_iterations);

        let rows = SweptRows {
            manifolds,
            joints: constraint_rows,
            config,
        };
        if shared {
            self.sweep_as_team(sweeps, rows, threads);
        } else {
            self.sweep_alone(sweeps, rows);
        }
    }

    /// Every sweep, manifold after manifold, on this thread.
    fn sweep_alone(&mut self, sweeps: u32, rows: SweptRows) {
        let sweeper = Sweeper {
            bodies: SharedSlice::new(self.solver_bodies.as_mut_slice()),
            manifolds: SharedSlice::new(rows.manifolds),
            joints: SharedSlice::new(rows.joints),
            contact_rows: &self.contact_rows,
            joint_bodies: &self.joint_bodies,
            joint_velocities: SharedSlice::new(&mut self.joint_velocities),
            joint_slots: &self.constraint_slots,
            coupled_slots: &self.coupled_slots,
            config: rows.config,
        };
        for sweep in 0..sweeps {
            // SAFETY: no other thread has the sweeper.
            unsafe {
                sweeper.joints(sweep);
                for manifold in 0..self.contact_rows.pairs().len() {
                    sweeper.manifold(sweep, manifold);
                }
            }
        }
    }

    /// Every sweep, slab beside slab, on several threads.
    fn sweep_as_team(&mut self, sweeps: u32, rows: SweptRows, threads: usize) {
        let points = rows.manifolds.iter().map(|(_, manifold)| {
            let first = manifold.contacts.first();
            first.map_or_else(Point3::origin, |contact| contact.point)
        });
        self.slabs.cut(
            threads,
            self.contact_rows.pairs(),
            points,
            &self.joint_bodies,
            self.solver_bodies.len(),
        );
        let slabs = &self.slabs;
        let sweeper = Sweeper {
            bodies: SharedSlice::new(self.solver_bodies.as_mut_slice()),
            manifolds: SharedSlice::new(rows.manifolds),
            joints: SharedSlice::new(rows.joints),
            contact_rows: &self.contact_rows,
            joint_bodies: &self.joint_bodies,
            joint_velocities: SharedSlice::new(&mut self.joint_velocities),
            joint_slots: &self.constraint_slots,
            coupled_slots: &self.coupled_slots,
            config: rows.config,
        };
        run_queues(
            threads,
            &SlabSweeps {
                slabs,
                sweeps,
                sweeper,
            },
        );
    }

    /// Write the island's velocities back to the arena.
    pub fn scatter(&self, bodies: &mut Arena<RigidBody>) {
        self.solver_bodies.scatter(bodies);
    }

    /// Gather the bodies every row touches, prepare every contact's rows, and
    /// capture the pre-solve normal velocities restitution and warm-starting
    /// are decided from.
    fn prepare(
        &mut self,
        bodies: &Arena<RigidBody>,
        manifolds: &[IslandManifold],
        constraint_rows: &[&mut ConstraintRow],
        conditions: &ManifoldConditions,
        origins: LeverOrigins,
        in_parallel: bool,
    ) {
        let solver_bodies = &mut self.solver_bodies;
        solver_bodies.clear();
        self.contact_rows.prepare(
            bodies,
            solver_bodies,
            manifolds.len(),
            |i| {
                let (index, manifold) = &manifolds[i];
                (
                    &manifold.header,
                    manifold.contacts.as_slice(),
                    conditions.shock_scales_for(*index),
                )
            },
            origins,
            in_parallel,
        );

        self.joint_bodies.clear();
        let joint_bodies = &mut self.joint_bodies;
        let mut place = |handle: Option<RigidBodyHandle>| {
            let slot = solver_bodies.gather(bodies, handle?.0)?;
            let known = joint_bodies.iter().rposition(|body| *body == slot);
            Some(known.unwrap_or_else(|| {
                joint_bodies.push(slot);
                joint_bodies.len() - 1
            }))
        };
        self.constraint_slots.clear();
        self.constraint_slots.extend(
            constraint_rows
                .iter()
                .map(|row| (place(row.body_a), place(row.body_b))),
        );
        self.joint_velocities.clear();
        self.joint_velocities
            .resize(self.joint_bodies.len(), SolverBody::default());
        self.coupled_slots.clear();
        self.coupled_slots
            .extend(resolve_coupled_slots(constraint_rows));
    }

    /// Write each contact's closing speed, as its row was prepared, onto the
    /// contact, where the impact ledger reads it after the solve.
    fn note_approach(&self, manifolds: &mut [IslandManifold]) {
        for (i, (_, manifold)) in manifolds.iter_mut().enumerate() {
            let pre_solve_vn = &self.contact_rows.manifold(i).pre_solve_normal_velocities;
            for (contact, vn) in manifold.contacts.iter_mut().zip(pre_solve_vn) {
                contact.approach_speed = (-vn).max(0.0);
            }
        }
    }
}

/// The rows an island sweeps, and what they are solved with.
struct SweptRows<'a, 'm, 'j> {
    manifolds: &'a mut [IslandManifold<'m>],
    joints: &'a mut [&'j mut ConstraintRow],
    config: &'a PgsNgsConfig,
}

/// Solves an island's rows, one manifold or all the joints at a time, for
/// whichever thread asks.
///
/// Sweep 0 is the warm start, which applies the impulses cached from the
/// previous frame; each one after it is a sequential-impulse iteration. Both
/// take the rows in the same order: joints first, so contacts get the last
/// word for penetration prevention, then manifolds.
struct Sweeper<'a, 'm, 'j> {
    bodies: SharedSlice<'a, SolverBody>,
    manifolds: SharedSlice<'a, IslandManifold<'m>>,
    joints: SharedSlice<'a, &'j mut ConstraintRow>,
    /// Each manifold's prepared rows.
    contact_rows: &'a ContactRows,
    /// As [`IslandSolver::joint_bodies`].
    joint_bodies: &'a [usize],
    /// As [`IslandSolver::joint_velocities`].
    joint_velocities: SharedSlice<'a, SolverBody>,
    /// As [`IslandSolver::constraint_slots`].
    joint_slots: &'a [RowSlots],
    /// As [`IslandSolver::coupled_slots`].
    coupled_slots: &'a [Option<CoupledSlots>],
    config: &'a PgsNgsConfig,
}

/// An island's slabs as a team's queues: a slab's items, sweep after sweep.
struct SlabSweeps<'a, 'm, 'j> {
    slabs: &'a Slabs,
    sweeps: u32,
    sweeper: Sweeper<'a, 'm, 'j>,
}

impl Jobs for SlabSweeps<'_, '_, '_> {
    fn len(&self, slab: usize) -> usize {
        self.slabs.len(slab)
    }

    fn rounds(&self) -> u32 {
        self.sweeps
    }

    fn is_ready(&self, slab: usize, item: usize, sweep: u32) -> bool {
        self.slabs.is_ready(slab, item, sweep)
    }

    fn run(&self, slab: usize, item: usize, sweep: u32) {
        // SAFETY: the team runs a job once, and only when it is ready: when it
        // is the item's turn at every body of it that anything moves. Until
        // the bodies serve the next, no other item uses them.
        unsafe {
            match self.slabs.item(slab, item) {
                Item::Joints => self.sweeper.joints(sweep),
                Item::Manifold(manifold) => self.sweeper.manifold(sweep, manifold),
            }
        }
        self.slabs.serve_next(slab, item, sweep);
    }
}

impl Sweeper<'_, '_, '_> {
    /// Sweep the joints, in slice order, so a load row is solved before the
    /// rows coupled to it are bounded by it.
    ///
    /// # Safety
    /// No other thread may meanwhile be sweeping the joints, or using a body
    /// they act on.
    unsafe fn joints(&self, sweep: u32) {
        let (bodies, rows) = (self.joint_velocities.all_mut(), self.joints.all_mut());
        for (body, slot) in bodies.iter_mut().zip(self.joint_bodies) {
            *body = *self.bodies.get(*slot);
        }
        let warm_start_scale = self.config.warm_start_scale;
        for index in 0..rows.len() {
            let slots = self.joint_slots;
            match (self.coupled_slots[index], sweep) {
                (None, 0) => {
                    warm_start_constraint_row(bodies, slots[index], rows[index], warm_start_scale)
                }
                (None, _) => solve_constraint_row(bodies, slots[index], rows[index]),
                (Some(coupled), 0) => {
                    warm_start_coupled_row(bodies, slots, rows, index, coupled, warm_start_scale)
                }
                (Some(coupled), _) => solve_coupled_row(bodies, slots, rows, index, coupled),
            }
        }
        for (body, slot) in bodies.iter().zip(self.joint_bodies) {
            let velocity = (body.linear_velocity, body.angular_velocity);
            self.bodies.get_mut(*slot).set_velocity(velocity);
        }
    }

    /// Sweep the contacts of manifold `index`.
    ///
    /// # Safety
    /// No other thread may meanwhile be using the manifold, moving a body of
    /// the manifold's, or using one it moves.
    unsafe fn manifold(&self, sweep: u32, index: usize) {
        let (_, manifold) = self.manifolds.get_mut(index);
        let rows = self.contact_rows.manifold(index);
        let pair = self.contact_rows.pairs()[index].as_ref();

        let mut velocities = pair.map_or_else(PairVector::default, |pair| {
            PairVector::velocities(
                pair.slots.0.map(|slot| self.bodies.get(slot)),
                self.bodies.get(pair.slots.1),
            )
        });
        if sweep == 0 {
            warm_start_manifold(&mut velocities, manifold, rows, self.config);
        } else {
            solve_manifold(&mut velocities, manifold, rows, self.config);
        }
        let Some(ManifoldPair { slots, moves }) = pair else {
            return;
        };
        if let (Some(slot), true) = (slots.0, moves.0) {
            self.bodies.get_mut(slot).set_velocity(velocities.a());
        }
        if moves.1 {
            self.bodies.get_mut(slots.1).set_velocity(velocities.b());
        }
    }
}

/// Apply the impulses a manifold cached in the previous frame.
fn warm_start_manifold(
    velocities: &mut PairVector,
    manifold: &mut SolverManifold,
    rows: &ManifoldRows,
    config: &PgsNgsConfig,
) {
    let header = &manifold.header;
    for (ci, contact) in manifold.contacts.iter_mut().enumerate() {
        let approach = rows.pre_solve_normal_velocities[ci].abs();
        let scale = if approach > config.restitution_velocity_threshold {
            0.0
        } else {
            config.warm_start_scale
        };
        warm_start_contact(velocities, rows.rows[ci].as_ref(), header, contact, scale);
    }
}

/// One sequential-impulse pass over a manifold's rows.
fn solve_manifold(
    velocities: &mut PairVector,
    manifold: &mut SolverManifold,
    prepared: &ManifoldRows,
    config: &PgsNgsConfig,
) {
    let SolverManifold { header, contacts } = manifold;
    let ManifoldRows {
        rows,
        pre_solve_normal_velocities: pre_solve_vn,
        coupling,
    } = prepared;

    // A manifold's contacts push on the same two bodies, so their normal rows
    // are solved together where they can be.
    let solved_as_block = coupling.as_ref().is_some_and(|coupling| {
        solve_normal_block(
            velocities,
            rows,
            coupling,
            header,
            contacts,
            config.restitution_velocity_threshold,
            pre_solve_vn,
        )
    });
    if !solved_as_block {
        for (ci, contact) in contacts.iter_mut().enumerate() {
            solve_normal_impulse(
                velocities,
                rows[ci].as_ref(),
                header,
                contact,
                config.restitution_velocity_threshold,
                pre_solve_vn[ci],
            );
        }
    }

    for (row, contact) in rows.iter().zip(contacts.iter_mut()) {
        solve_friction_impulse(velocities, row.as_ref(), header, contact);
    }

    // Inert unless a body driving through the contact declared a patch for it
    // to bear on.
    for (row, contact) in rows.iter().zip(contacts.iter_mut()) {
        solve_torsional_impulse(velocities, row.as_ref(), header, contact);
    }

    // Manifold-level friction budget projection
    if contacts.len() > 1 {
        manifold_friction_projection(velocities, rows, header, contacts);
    }
}
