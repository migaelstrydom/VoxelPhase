//! Contact solving for transient CCD contacts (no warm-starting).

use crate::physics::body::RigidBody;
use crate::physics::pipeline::pair::SolverManifold;
use generational_arena::Arena;

use super::body_pair::{LeverOrigins, PairMasses};
use super::contact_row::{ContactRow, ManifoldPair};
use super::friction::solve_friction_impulse;
use super::impulse_row::PairVector;
use super::normal::solve_normal_impulse;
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
            let masses = gathered.and_then(|pair| {
                let origins = LeverOrigins::Current;
                PairMasses::of(bodies, &solver_bodies, &pair, header, no_shock, origins)
            });
            let row = masses.map(|masses| ContactRow::prepare(&masses, contact));
            let mut velocities =
                gathered.map_or_else(PairVector::default, |pair| solver_bodies.pair(pair.slots));
            let pre_solve_vn = row
                .as_ref()
                .map_or(0.0, |row| row.normal.speed(&velocities));
            contact.approach_speed = (-pre_solve_vn).max(0.0);
            solve_normal_impulse(
                &mut velocities,
                row.as_ref(),
                header,
                contact,
                restitution_velocity_threshold,
                pre_solve_vn,
            );
            // A swept contact is built mid-substep, after the frame's plan,
            // so its traction row is the default: hold still, honest budget.
            solve_friction_impulse(&mut velocities, row.as_ref(), header, contact);
            if let Some(gathered) = gathered {
                solver_bodies.put(gathered.slots, &velocities);
            }
            solver_bodies.scatter(bodies);
        }
    }
}
