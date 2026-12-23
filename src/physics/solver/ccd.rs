//! Contact solving for transient CCD contacts (no warm-starting).

use crate::physics::body::RigidBody;
use crate::physics::pipeline::pair::SolverManifold;
use generational_arena::Arena;

use super::body_pair::LeverOrigins;
use super::contact_row::{ContactRow, ManifoldPair};
use super::friction::solve_friction_impulse;
use super::normal::solve_normal_impulse;
use super::pair_bodies::PairBodies;
use super::solver_bodies::SolverBodies;

/// Solve contacts without warm-starting (for transient contacts like CCD).
pub(crate) fn solve_contacts(
    bodies: &mut Arena<RigidBody>,
    manifolds: &mut [SolverManifold],
    restitution_velocity_threshold: f32,
) {
    let no_shock = (1.0, 1.0);
    let mut solver_bodies = SolverBodies::default();
    for manifold in manifolds.iter_mut() {
        let header = &manifold.header;
        for contact in manifold.contacts.iter_mut() {
            // Each contact sees the impulses of the ones before it, so each is
            // gathered from the arena, solved, and written back on its own.
            solver_bodies.clear();
            let gathered = ManifoldPair::gather(bodies, &mut solver_bodies, header);
            let mut pair =
                gathered.map_or_else(PairBodies::default, |pair| solver_bodies.pair(pair.slots));
            let row = ContactRow::prepare(bodies, header, contact, no_shock, LeverOrigins::Current);
            let pre_solve_vn =
                row.map_or(0.0, |row| row.relative_velocity(&pair).dot(&contact.normal));
            contact.approach_speed = (-pre_solve_vn).max(0.0);
            solve_normal_impulse(
                &mut pair,
                row.as_ref(),
                header,
                contact,
                restitution_velocity_threshold,
                pre_solve_vn,
            );
            // A swept contact is built mid-substep, after the frame's plan,
            // so its traction row is the default: hold still, honest budget.
            solve_friction_impulse(&mut pair, row.as_ref(), header, contact);
            if let Some(gathered) = gathered {
                solver_bodies.put(gathered.slots, &pair);
            }
            solver_bodies.scatter(bodies);
        }
    }
}
