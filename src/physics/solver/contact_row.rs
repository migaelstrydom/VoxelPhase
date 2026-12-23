//! Solver-ready contact rows, prepared once per substep.
//!
//! A contact's velocity rows are solved many times per substep — every outer
//! iteration, and the normal row several times within each — but almost
//! everything they read is fixed while the velocity phase runs: the bodies do
//! not move or turn until integration, so the lever arms, the world-space
//! inverse inertias, the tangent basis and every effective mass are the same
//! on the last pass as on the first. Only the velocities change, and those
//! live in [`SolverBodies`], from which each manifold copies its own two
//! ([`PairBodies`]) while its rows are solved.
//!
//! ```text
//!   SolverContact ──prepare──▶ ContactRow ──┬─▶ warm start    ┐
//!   (geometry)       once per   (constant    ├─▶ normal row    │ read and write
//!                    substep     for the     ├─▶ tangent rows  ├─ the pair's
//!                                substep)    ├─▶ torsional row │ PairBodies
//!                                            └─▶ friction proj ┘
//! ```
//!
//! Each value is computed by the same expression the rows used to evaluate
//! inline, so preparing it once changes what the solver costs and nothing
//! about what it produces.

use generational_arena::Arena;
use nalgebra::{Matrix3, Vector3};
use rayon::prelude::*;
use smallvec::SmallVec;

use crate::physics::body::RigidBody;
use crate::physics::handle::RigidBodyHandle;
use crate::physics::pipeline::pair::{PairHeader, SolverContact};

use super::body_pair::{is_kinematic_static, BodyPairState, LeverOrigins};
use super::impulse::compute_tangent_basis;
use super::normal_block::NormalCoupling;
use super::pair_bodies::{PairBodies, PairSlots};
use super::solver_bodies::{SolverBodies, SolverBody};

/// The fewest manifolds worth handing a thread to prepare.
const PREPARED_TOGETHER: usize = 16;

/// How one side of a contact answers an impulse, fixed for the substep.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ImpulseResponse {
    /// Static, massless, or kinematic away from static geometry: impulses
    /// change nothing.
    Immovable,
    /// A dynamic body: linear and angular response, through its solver body.
    Dynamic,
    /// A kinematic body against static geometry: the normal row may push it
    /// out, linearly only. See `body_pair::is_kinematic_static`.
    KinematicOnStatic,
}

impl ImpulseResponse {
    fn of(body: &RigidBody, header: &PairHeader) -> Self {
        if body.is_solved() {
            Self::Dynamic
        } else if is_kinematic_static(body, header) {
            Self::KinematicOnStatic
        } else {
            Self::Immovable
        }
    }
}

/// One body of a contact pair as the rows see it.
#[derive(Debug, Clone, Copy)]
pub(crate) struct RowBody {
    /// Contact point minus the body's position.
    lever: Vector3<f32>,
    /// How impulses change its velocities.
    response: ImpulseResponse,
}

impl RowBody {
    fn new(body: &RigidBody, lever: Vector3<f32>, header: &PairHeader) -> Self {
        let response = ImpulseResponse::of(body, header);
        Self { lever, response }
    }

    pub fn lever(&self) -> Vector3<f32> {
        self.lever
    }

    /// Velocity of `body`'s material at the contact point, now.
    fn point_velocity(&self, body: &SolverBody) -> Vector3<f32> {
        body.linear_velocity + body.angular_velocity.cross(&self.lever)
    }

    /// Apply an impulse at the contact point: a dynamic body takes it at the
    /// lever, a kinematic body on static geometry linearly, anything else not
    /// at all.
    fn apply_impulse(&self, body: &mut SolverBody, impulse: Vector3<f32>) {
        match self.response {
            ImpulseResponse::Immovable => {}
            ImpulseResponse::Dynamic => body.apply_impulse_at(impulse, self.lever),
            ImpulseResponse::KinematicOnStatic => body.linear_velocity += impulse,
        }
    }

    /// Apply an angular impulse, which only a dynamic body answers.
    fn apply_angular_impulse(&self, body: &mut SolverBody, angular_impulse: Vector3<f32>) {
        if self.response == ImpulseResponse::Dynamic {
            body.apply_angular_impulse(angular_impulse);
        }
    }
}

/// Everything about one contact that the velocity rows need and that does not
/// change until the bodies are integrated.
///
/// Masses and inertias in the effective-mass terms carry the manifold's shock
/// scales; the impulse a row applies is scaled per side by the same factors.
#[derive(Debug, Clone, Copy)]
pub(crate) struct ContactRow {
    /// The static-or-dynamic first body; `None` for static geometry.
    pub body_a: Option<RowBody>,
    pub body_b: RowBody,
    /// Per-side shock propagation scale `(a, b)`.
    pub shock_scales: (f32, f32),
    /// Effective inverse mass along the normal, with the kinematic-on-static
    /// override applied.
    pub normal_inv_mass: f32,
    /// Orthonormal tangent basis perpendicular to the normal.
    pub tangents: (Vector3<f32>, Vector3<f32>),
    /// Effective inverse mass along each tangent. Real masses: friction never
    /// takes the kinematic override.
    pub tangent_inv_mass: (f32, f32),
    /// Effective inverse inertia about the normal, for the torsional row.
    pub torsional_inv_inertia: f32,
}

impl ContactRow {
    /// Prepare a contact's rows from the bodies' current pose, with lever arms
    /// measured from `origins`.
    ///
    /// `None` when either body is gone, in which case every row of the contact
    /// is a no-op beyond the bookkeeping its solve function does first.
    pub fn prepare(
        bodies: &Arena<RigidBody>,
        header: &PairHeader,
        contact: &SolverContact,
        shock_scales: (f32, f32),
        origins: LeverOrigins,
    ) -> Option<Self> {
        let state = BodyPairState::extract(bodies, header, contact.point, shock_scales, origins)?;
        let body_b = bodies.get(header.body_b.0)?;
        let point = contact.point;
        let normal = contact.normal;

        let body_a = match header.body_a {
            Some(handle) => {
                let body = bodies.get(handle.0)?;
                Some(RowBody::new(body, point - state.pos_a, header))
            }
            None => None,
        };

        let (normal_inv_mass_b, normal_inv_inertia_b) = if is_kinematic_static(body_b, header) {
            (1.0, Matrix3::zeros())
        } else {
            (state.inv_mass_b, state.inv_inertia_b)
        };
        let tangents = compute_tangent_basis(&normal);

        Some(Self {
            body_a,
            body_b: RowBody::new(body_b, point - state.pos_b, header),
            shock_scales,
            normal_inv_mass: state.effective_inv_mass_with_overrides(
                point,
                &normal,
                normal_inv_mass_b,
                normal_inv_inertia_b,
            ),
            tangents,
            tangent_inv_mass: (
                state.effective_inv_mass(point, &tangents.0),
                state.effective_inv_mass(point, &tangents.1),
            ),
            torsional_inv_inertia: normal
                .dot(&((state.inv_inertia_a + state.inv_inertia_b) * normal)),
        })
    }

    /// Relative velocity at the contact (B minus A), from the live velocities.
    pub fn relative_velocity(&self, bodies: &PairBodies) -> Vector3<f32> {
        let at_a = match (&self.body_a, &bodies.a) {
            (Some(row), Some(body)) => row.point_velocity(body),
            _ => Vector3::zeros(),
        };
        self.body_b.point_velocity(&bodies.b) - at_a
    }

    /// Relative angular velocity (B minus A), from the live velocities.
    pub fn relative_angular_velocity(&self, bodies: &PairBodies) -> Vector3<f32> {
        let of_a = bodies
            .a
            .map_or_else(Vector3::zeros, |body| body.angular_velocity);
        bodies.b.angular_velocity - of_a
    }

    /// Apply `impulse` to B and its opposite to A, each scaled by its shock
    /// factor.
    pub fn apply_impulse(&self, bodies: &mut PairBodies, impulse: Vector3<f32>) {
        if let (Some(row), Some(body)) = (&self.body_a, &mut bodies.a) {
            row.apply_impulse(body, -impulse * self.shock_scales.0);
        }
        self.body_b
            .apply_impulse(&mut bodies.b, impulse * self.shock_scales.1);
    }

    /// The angular counterpart of [`ContactRow::apply_impulse`].
    pub fn apply_angular_impulse(&self, bodies: &mut PairBodies, angular_impulse: Vector3<f32>) {
        if let (Some(row), Some(body)) = (&self.body_a, &mut bodies.a) {
            row.apply_angular_impulse(body, -angular_impulse * self.shock_scales.0);
        }
        self.body_b
            .apply_angular_impulse(&mut bodies.b, angular_impulse * self.shock_scales.1);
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
                .is_some_and(|body| ImpulseResponse::of(body, header) != ImpulseResponse::Immovable)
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
        let pair = pair.map_or_else(PairBodies::default, |pair| solver_bodies.pair(pair.slots));
        self.rows.clear();
        self.pre_solve_normal_velocities.clear();
        for contact in contacts {
            let row = ContactRow::prepare(bodies, header, contact, shock_scales, origins);
            let vn = row
                .as_ref()
                .map_or(0.0, |row| row.relative_velocity(&pair).dot(&contact.normal));
            self.rows.push(row);
            self.pre_solve_normal_velocities.push(vn);
        }
        self.coupling = NormalCoupling::measure(&self.rows, contacts, &pair);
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
