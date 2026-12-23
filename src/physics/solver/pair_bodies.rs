//! The two bodies of one manifold, copied out for its rows to work on.
//!
//! Every row of a manifold is between the same two bodies, so a manifold is
//! solved on a copy of just those and the result put back:
//!
//! ```text
//!   SolverBodies ──pair──▶ PairBodies ──▶ normal block, friction, torsion
//!        ▲                                          │
//!        └────────────────── put ◀──────────────────┘
//! ```
//!
//! The rows never see any other body, so manifolds that share no body the
//! rows can move may be solved at the same time.

use super::solver_bodies::SolverBody;

/// Solver slots of a manifold's bodies: the first, when it is a body rather
/// than static geometry, and the second.
pub(crate) type PairSlots = (Option<usize>, usize);

/// A manifold's own copy of its two bodies.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct PairBodies {
    /// The first body; `None` for static geometry.
    pub a: Option<SolverBody>,
    pub b: SolverBody,
}
