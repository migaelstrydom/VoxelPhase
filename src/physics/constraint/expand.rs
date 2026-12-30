//! Constraint expansion: converts persistent constraint definitions into solver-ready rows.

use rustc_hash::FxHashSet;

use generational_arena::Arena;

use super::ball_joint;
use super::fixed;
use super::follow_point;
use super::hinge;
use super::keep_attitude;
use super::keep_upright;
use super::suspension;
use super::types::{Constraint, ConstraintKind, ConstraintRow};
use crate::physics::body::RigidBody;
use crate::physics::drive::medium;
use crate::physics::handle::RigidBodyHandle;

/// Expand all active constraints into solver-ready rows, except those whose
/// bodies are all in `sleeping`, and those that hold no dynamic body: such a
/// constraint has nothing to move, and a rigid one between immovable ends
/// would divide by zero (a weld to the world on a static body). It stays
/// active, and makes rows again once a body it holds is dynamic.
///
/// Clears `rows` and refills it from the constraint arena. Warm-start
/// impulses are copied from each constraint's cached values.
///
/// `beta` is the position correction factor (from solver config).
pub fn expand_constraints(
    constraints: &Arena<Constraint>,
    bodies: &Arena<RigidBody>,
    sleeping: Option<&FxHashSet<RigidBodyHandle>>,
    dt: f32,
    beta: f32,
    rows: &mut Vec<ConstraintRow>,
) {
    rows.clear();

    for (index, constraint) in constraints.iter() {
        if !constraint.active {
            continue;
        }
        if sleeping.is_some_and(|sleeping| {
            constraint
                .kind
                .referenced_bodies()
                .iter()
                .all(|body| sleeping.contains(body))
        }) {
            continue;
        }
        if !holds_a_dynamic_body(constraint, bodies) {
            continue;
        }

        match &constraint.kind {
            ConstraintKind::KeepUpright {
                body,
                target_up,
                compliance,
                max_impulse,
            } => {
                let Some(rigid_body) = bodies.get(body.0) else {
                    continue;
                };
                let expanded = keep_upright::expand(
                    rigid_body,
                    *body,
                    target_up,
                    *compliance,
                    *max_impulse,
                    dt,
                    beta,
                    index,
                    &constraint.warm_impulses,
                );
                rows.extend(expanded);
            }

            ConstraintKind::KeepAttitude {
                body,
                pitch,
                compliance,
                max_impulse,
                righting_rate,
            } => {
                let Some(rigid_body) = bodies.get(body.0) else {
                    continue;
                };
                rows.extend(keep_attitude::expand(
                    rigid_body,
                    *body,
                    *pitch,
                    *compliance,
                    *max_impulse,
                    *righting_rate,
                    dt,
                    beta,
                    index,
                    &constraint.warm_impulses,
                ));
            }

            ConstraintKind::SpringSlider(slider) => {
                let Some(rigid_body_b) = bodies.get(slider.body_b.0) else {
                    continue;
                };
                let body_a_pair = slider
                    .body_a
                    .and_then(|ha| bodies.get(ha.0).map(|ba| (ba, ha)));
                if slider.body_a.is_some() && body_a_pair.is_none() {
                    continue;
                }
                rows.extend(slider.expand(
                    body_a_pair,
                    rigid_body_b,
                    dt,
                    beta,
                    index,
                    &constraint.warm_impulses,
                ));
            }

            ConstraintKind::BallJoint {
                body_a,
                body_b,
                local_anchor_a,
                anchor_velocity,
                local_anchor_b,
                compliance,
                max_impulse,
            } => {
                let Some(rigid_body_b) = bodies.get(body_b.0) else {
                    continue;
                };
                let body_a_pair = body_a.and_then(|ha| bodies.get(ha.0).map(|ba| (ba, ha)));
                if body_a.is_some() && body_a_pair.is_none() {
                    continue;
                }
                let expanded = ball_joint::expand(
                    body_a_pair,
                    rigid_body_b,
                    *body_b,
                    local_anchor_a,
                    anchor_velocity,
                    local_anchor_b,
                    *compliance,
                    *max_impulse,
                    dt,
                    beta,
                    index,
                    &constraint.warm_impulses,
                );
                rows.extend(expanded);
            }

            ConstraintKind::Fixed {
                body_a,
                body_b,
                local_anchor_a,
                local_anchor_b,
                reference,
                compliance,
                max_impulse,
            } => {
                let Some(rigid_body_b) = bodies.get(body_b.0) else {
                    continue;
                };
                let body_a_pair = body_a.and_then(|ha| bodies.get(ha.0).map(|ba| (ba, ha)));
                if body_a.is_some() && body_a_pair.is_none() {
                    continue;
                }
                let expanded = fixed::expand(
                    body_a_pair,
                    rigid_body_b,
                    *body_b,
                    local_anchor_a,
                    local_anchor_b,
                    reference,
                    *compliance,
                    *max_impulse,
                    dt,
                    beta,
                    index,
                    &constraint.warm_impulses,
                );
                rows.extend(expanded);
            }

            ConstraintKind::Hinge {
                body_a,
                body_b,
                local_anchor_a,
                local_anchor_b,
                local_axis_b,
                local_axis_a,
                local_ref_b,
                compliance,
                max_impulse,
            } => {
                let Some(rigid_body_b) = bodies.get(body_b.0) else {
                    continue;
                };
                let body_a_pair = body_a.and_then(|ha| bodies.get(ha.0).map(|ba| (ba, ha)));
                if body_a.is_some() && body_a_pair.is_none() {
                    continue;
                }
                let expanded = hinge::expand(
                    body_a_pair,
                    rigid_body_b,
                    *body_b,
                    local_anchor_a,
                    local_anchor_b,
                    local_axis_a,
                    local_axis_b,
                    local_ref_b,
                    *compliance,
                    *max_impulse,
                    dt,
                    beta,
                    index,
                    &constraint.warm_impulses,
                );
                rows.extend(expanded);
            }

            ConstraintKind::FollowPoint {
                body_a,
                local_anchor_a,
                body_b,
                local_anchor_b,
                compliance,
                max_impulse,
                relative_orientation,
                angular_compliance,
                angular_max_impulse,
            } => {
                let Some(rigid_body_a) = bodies.get(body_a.0) else {
                    continue;
                };
                let Some(rigid_body_b) = bodies.get(body_b.0) else {
                    continue;
                };
                let expanded = follow_point::expand(
                    rigid_body_a,
                    *body_a,
                    rigid_body_b,
                    *body_b,
                    local_anchor_a,
                    local_anchor_b,
                    *compliance,
                    *max_impulse,
                    relative_orientation,
                    *angular_compliance,
                    *angular_max_impulse,
                    dt,
                    index,
                    &constraint.warm_impulses,
                );
                rows.extend(expanded);
            }

            ConstraintKind::MediumDrive {
                body,
                linear_target,
                angular_target,
                max_accel,
                angular_max_accel,
            } => {
                let Some(rigid_body) = bodies.get(body.0) else {
                    continue;
                };
                let expanded = medium::expand(
                    rigid_body,
                    *body,
                    linear_target,
                    angular_target,
                    *max_accel,
                    *angular_max_accel,
                    dt,
                    index,
                    &constraint.warm_impulses,
                );
                rows.extend(expanded);
            }

            ConstraintKind::Suspension(held) => {
                let Some(rigid_body) = bodies.get(held.body().0) else {
                    continue;
                };
                let partner = held
                    .partner()
                    .and_then(|handle| bodies.get(handle.0).map(|body| (body, handle)));
                rows.extend(suspension::expand(
                    held,
                    rigid_body,
                    partner,
                    dt,
                    index,
                    &constraint.warm_impulses,
                ));
            }
        }
    }
}

/// Whether `constraint` holds a body the solve can move.
fn holds_a_dynamic_body(constraint: &Constraint, bodies: &Arena<RigidBody>) -> bool {
    constraint
        .kind
        .referenced_bodies()
        .iter()
        .any(|handle| bodies.get(handle.0).is_some_and(RigidBody::is_dynamic))
}

/// Write solved impulses back from constraint rows to persistent constraints.
///
/// Called after each substep so warm-start values are available for the next
/// substep (and the next frame).
pub fn write_back_constraints(constraints: &mut Arena<Constraint>, rows: &[ConstraintRow]) {
    for row in rows {
        if let Some(constraint) = constraints.get_mut(row.constraint_index) {
            if row.row_index < constraint.warm_impulses.len() {
                constraint.warm_impulses[row.row_index] = row.accumulated_impulse;
            }
        }
    }
}

/// Deactivate breakable constraints whose rows have saturated.
///
/// A constraint is breakable when its rows have finite impulse bounds
/// (max_impulse < f32::MAX). When any row's accumulated impulse reaches the
/// bound, the joint cannot provide enough force and is permanently deactivated.
///
/// `KeepUpright`, `KeepAttitude`, `MediumDrive` and `Suspension` are exempt. Their bounds are the authority
/// of an actuator, not the failure load of a joint: a thruster-stabilised
/// platform that saturates while righting an off-centre load is working
/// exactly as intended, and a motor at full throttle is a motor, not a broken
/// one. Without this exemption a bounded KeepUpright deactivates on its first
/// saturated frame and never rights anything again, and a platform stops dead
/// the first time it is asked for all the acceleration it has. A suspension's
/// spring at `max_force` is a hard landing, not a broken leg.
pub fn check_constraint_breakage(constraints: &mut Arena<Constraint>, rows: &[ConstraintRow]) {
    const SATURATION_THRESHOLD: f32 = 0.999;

    for row in rows {
        let max_bound = row.bounds.1;
        if max_bound >= f32::MAX * 0.5 {
            continue;
        }
        if row.accumulated_impulse.abs() >= max_bound * SATURATION_THRESHOLD {
            if let Some(constraint) = constraints.get_mut(row.constraint_index) {
                if matches!(
                    constraint.kind,
                    ConstraintKind::KeepUpright { .. }
                        | ConstraintKind::KeepAttitude { .. }
                        | ConstraintKind::MediumDrive { .. }
                        | ConstraintKind::Suspension(_)
                ) {
                    continue;
                }
                constraint.active = false;
            }
        }
    }
}
