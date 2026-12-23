//! Solver-ready contact rows, prepared once per substep.
//!
//! A contact's velocity rows are solved many times per substep, but
//! everything they need except the velocities is fixed while the velocity
//! phase runs: the bodies do not move or turn until integration. So each
//! direction a contact pushes in is worked out beforehand as an
//! [`ImpulseRow`].
//!
//! ```text
//!   SolverContact ─┐                          ┌─▶ warm start    ┐
//!   (geometry)     ├─prepare──▶ ContactRow ───┼─▶ normal block  │ read and write
//!   PairMasses ────┘  once per  (normal, two  ├─▶ tangent rows  ├─ the pair's
//!   (one per           substep   tangents,    ├─▶ torsional row │ PairVector of
//!    manifold)                   spin)        └─▶ friction proj ┘ velocities
//! ```

use generational_arena::Arena;
use nalgebra::Vector3;
use rayon::prelude::*;
use smallvec::SmallVec;

use crate::physics::body::RigidBody;
use crate::physics::handle::RigidBodyHandle;
use crate::physics::pipeline::pair::{PairHeader, SolverContact};

use super::body_pair::{is_kinematic_static, LeverOrigins, PairMasses};
use super::impulse::compute_tangent_basis;
use super::impulse_row::{ImpulseRow, PairVector};
use super::normal_block::NormalCoupling;
use super::solver_bodies::SolverBodies;

/// The fewest manifolds worth handing a thread to prepare.
const PREPARED_TOGETHER: usize = 16;

/// Solver slots of a manifold's bodies: the first, when it is a body rather
/// than static geometry, and the second.
pub(crate) type PairSlots = (Option<usize>, usize);

/// Everything about one contact that the velocity rows need and that does not
/// change until the bodies are integrated.
#[derive(Debug, Clone, Copy)]
pub(crate) struct ContactRow {
    pub normal: ImpulseRow,
    /// Orthonormal, perpendicular to the normal.
    pub tangents: [Vector3<f32>; 2],
    /// The rows along `tangents`.
    pub friction: [ImpulseRow; 2],
    /// About the normal, for a contact that stands for a patch.
    pub spin: Option<ImpulseRow>,
}

impl ContactRow {
    pub fn prepare(masses: &PairMasses, contact: &SolverContact) -> Self {
        let (t1, t2) = compute_tangent_basis(&contact.normal);
        Self {
            normal: masses.along_normal(contact.point, contact.normal),
            tangents: [t1, t2],
            friction: [t1, t2].map(|tangent| masses.along(contact.point, tangent)),
            spin: (contact.traction.patch_radius > 0.0).then(|| masses.about(contact.normal)),
        }
    }

    /// Apply an impulse, in world space, that lies in the contact's plane.
    pub fn push_sideways(&self, velocities: &mut PairVector, impulse: &Vector3<f32>) {
        for (row, tangent) in self.friction.iter().zip(&self.tangents) {
            row.push(velocities, impulse.dot(tangent));
        }
    }
}

/// The bodies a manifold's rows work on.
#[derive(Debug, Clone, Copy)]
pub(crate) struct ManifoldPair {
    /// Where the bodies are among the island's.
    pub slots: PairSlots,
    /// Which of the two the rows can move; the other is only read.
    pub moves: (bool, bool),
}

impl ManifoldPair {
    /// Gather a manifold's bodies into `solver_bodies`. `None` when either is
    /// gone.
    pub fn gather(
        bodies: &Arena<RigidBody>,
        solver_bodies: &mut SolverBodies,
        header: &PairHeader,
    ) -> Option<Self> {
        let moves = |handle: RigidBodyHandle| {
            bodies
                .get(handle.0)
                .is_some_and(|body| body.is_solved() || is_kinematic_static(body, header))
        };
        let slot_a = match header.body_a {
            Some(handle) => Some(solver_bodies.gather(bodies, handle.0)?),
            None => None,
        };
        let slot_b = solver_bodies.gather(bodies, header.body_b.0)?;
        Some(Self {
            slots: (slot_a, slot_b),
            moves: (header.body_a.is_some_and(moves), moves(header.body_b)),
        })
    }

    /// The slots of the bodies the rows can move.
    pub fn moved(&self) -> impl Iterator<Item = usize> {
        let (a, b) = self.slots;
        let a = a.filter(|_| self.moves.0);
        a.into_iter().chain(self.moves.1.then_some(b))
    }

    /// The slots of both bodies.
    pub fn both(&self) -> impl Iterator<Item = usize> {
        self.slots.0.into_iter().chain([self.slots.1])
    }
}

/// One manifold as the solver takes it: its pair, its contacts and its shock
/// scales.
pub(crate) type ManifoldInput<'a> = (&'a PairHeader, &'a [SolverContact], (f32, f32));

/// One manifold's rows, in contact order.
#[derive(Debug, Default)]
pub(crate) struct ManifoldRows {
    /// A row per contact, `None` when a body of the pair is gone.
    pub rows: SmallVec<[Option<ContactRow>; 4]>,
    /// Pre-solve relative normal velocity per contact, before any impulse this
    /// substep: what restitution is decided from.
    pub pre_solve_normal_velocities: SmallVec<[f32; 4]>,
    /// The manifold's normal coupling, for solving its normal rows as one
    /// block; `None` where they are solved one at a time.
    pub coupling: Option<NormalCoupling>,
}

impl ManifoldRows {
    /// Prepare the rows of a manifold in place of whichever were here.
    fn prepare(
        &mut self,
        bodies: &Arena<RigidBody>,
        solver_bodies: &SolverBodies,
        pair: Option<&ManifoldPair>,
        (header, contacts, shock_scales): ManifoldInput,
        origins: LeverOrigins,
    ) {
        let velocities =
            pair.map_or_else(PairVector::default, |pair| solver_bodies.pair(pair.slots));
        let masses = pair.and_then(|pair| {
            PairMasses::of(bodies, solver_bodies, pair, header, shock_scales, origins)
        });
        self.rows.clear();
        self.pre_solve_normal_velocities.clear();
        for contact in contacts {
            let row = masses.map(|masses| ContactRow::prepare(&masses, contact));
            let vn = row
                .as_ref()
                .map_or(0.0, |row| row.normal.speed(&velocities));
            self.rows.push(row);
            self.pre_solve_normal_velocities.push(vn);
        }
        self.coupling = NormalCoupling::measure(&self.rows);
    }
}

/// The contact rows of a whole manifold slice, manifold by manifold. Rebuilt
/// every substep; the buffers are kept to avoid reallocating.
#[derive(Debug, Default)]
pub(crate) struct ContactRows {
    /// Each manifold's bodies; `None` when one is gone.
    pairs: Vec<Option<ManifoldPair>>,
    /// Each manifold's rows, and any left over from a bigger slice.
    manifolds: Vec<ManifoldRows>,
}

impl ContactRows {
    /// Prepare every contact's rows, gathering their bodies into
    /// `solver_bodies`, and capture the pre-solve normal velocities. Each
    /// manifold's rows depend on nothing but its own bodies, so with
    /// `in_parallel` they are prepared on several threads.
    pub fn prepare<'a>(
        &mut self,
        bodies: &Arena<RigidBody>,
        solver_bodies: &mut SolverBodies,
        count: usize,
        manifold: impl Fn(usize) -> ManifoldInput<'a> + Sync,
        origins: LeverOrigins,
        in_parallel: bool,
    ) {
        self.pairs.clear();
        self.pairs
            .extend((0..count).map(|i| ManifoldPair::gather(bodies, solver_bodies, manifold(i).0)));

        let (pairs, solver_bodies) = (&self.pairs, &*solver_bodies);
        let prepare = |(i, rows): (usize, &mut ManifoldRows)| {
            rows.prepare(
                bodies,
                solver_bodies,
                pairs[i].as_ref(),
                manifold(i),
                origins,
            );
        };
        if self.manifolds.len() < count {
            self.manifolds.resize_with(count, ManifoldRows::default);
        }
        let manifolds = &mut self.manifolds[..count];
        if in_parallel {
            manifolds
                .par_iter_mut()
                .with_min_len(PREPARED_TOGETHER)
                .enumerate()
                .for_each(prepare);
        } else {
            manifolds.iter_mut().enumerate().for_each(prepare);
        }
    }

    /// Every manifold's bodies, `None` where one is gone.
    pub fn pairs(&self) -> &[Option<ManifoldPair>] {
        &self.pairs
    }

    /// The rows of manifold `manifold`.
    pub fn manifold(&self, manifold: usize) -> &ManifoldRows {
        &self.manifolds[manifold]
    }
}
