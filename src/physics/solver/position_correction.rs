//! Position correction: NGS (nonlinear Gauss-Seidel) for contacts and constraints.
//!
//! Also includes contact damping (rolling resistance + linear damping).

use rustc_hash::{FxHashMap, FxHashSet};
use smallvec::SmallVec;

use generational_arena::{Arena, Index};
use nalgebra::{Matrix3, Point3, UnitQuaternion, UnitVector3, Vector3};

use crate::physics::body::RigidBody;
use crate::physics::constraint::types::{
    Constraint, ConstraintKind, ConstraintRow, CorrectionMode, Enforcement, RowKind,
};
use crate::physics::constraint::{fixed, keep_attitude};
use crate::physics::math::integrate_orientation;
use crate::physics::pipeline::pair::SolverManifold;

use super::body_slots::BodySlots;
use super::contact_correction::ContactCorrections;
use super::corrected_transforms::CorrectedTransforms;

/// Configuration for NGS position correction and contact damping.
#[derive(Debug, Clone, Copy)]
pub struct PositionCorrectionConfig {
    /// NGS correction factor for contact penetration.
    pub correction_factor: f32,
    /// Penetration slop — contacts shallower than this are not corrected.
    pub slop: f32,
    /// Iterations for NGS position correction.
    pub iterations: u32,
    /// Max correction speed (m/s) for shallow contacts. Applied when
    /// penetration depth is at or below `slop`, preventing micro-jitter.
    pub max_correction_speed: f32,
    /// Max correction speed (m/s) for deep penetrations. The effective
    /// cap scales linearly from `max_correction_speed` at `slop` to
    /// this value at `deep_threshold`.
    pub deep_correction_speed: f32,
    /// Penetration depth at which `deep_correction_speed` fully applies.
    /// Between `slop` and this value, the cap interpolates linearly.
    pub deep_threshold: f32,
    /// Rolling resistance factor applied to bodies with contacts.
    pub contact_rolling_resistance: f32,
    /// Linear damping factor applied to bodies with contacts.
    pub contact_linear_damping: f32,
    /// NGS correction factor for constraint drift (weld, follow-point).
    /// Higher than `correction_factor` because rigid constraints need
    /// aggressive correction — unlike contacts, there is no overshoot risk.
    pub constraint_correction_factor: f32,
}

impl Default for PositionCorrectionConfig {
    fn default() -> Self {
        Self {
            correction_factor: 0.3,
            slop: 0.005,
            iterations: 3,
            max_correction_speed: 0.1,
            deep_correction_speed: 2.0,
            deep_threshold: 0.1,
            contact_rolling_resistance: 0.1,
            contact_linear_damping: 0.1,
            constraint_correction_factor: 0.2,
        }
    }
}

/// Run all position correction passes after velocity solving.
///
/// 1. NGS penetration + constraint drift correction
/// 2. Contact rolling resistance and linear damping
pub(crate) fn apply_position_correction(
    bodies: &mut Arena<RigidBody>,
    manifolds: &[SolverManifold],
    constraints: &Arena<Constraint>,
    constraint_rows: &[ConstraintRow],
    config: &PositionCorrectionConfig,
    dt: f32,
    contact_generation_positions: &FxHashMap<Index, Point3<f32>>,
) {
    correct_penetration_and_drift(
        bodies,
        manifolds,
        constraints,
        constraint_rows,
        config,
        dt,
        contact_generation_positions,
    );
    damp_touching_bodies(bodies, manifolds, config, dt);
}

// ---------------------------------------------------------------------------
// NGS (nonlinear Gauss-Seidel) position correction
// ---------------------------------------------------------------------------

fn correct_penetration_and_drift(
    bodies: &mut Arena<RigidBody>,
    manifolds: &[SolverManifold],
    constraints: &Arena<Constraint>,
    constraint_rows: &[ConstraintRow],
    config: &PositionCorrectionConfig,
    dt: f32,
    contact_generation_positions: &FxHashMap<Index, Point3<f32>>,
) {
    let has_contacts = manifolds.iter().any(|m| !m.contacts.is_empty());
    let has_constraints = constraints.iter().any(|(_, c)| c.active);
    if (!has_contacts && !has_constraints) || config.iterations == 0 || dt <= 0.0 {
        return;
    }

    // Fully locked bodies (Fixed) are not among them: they have no rotational
    // freedom for contacts to resolve.
    let hinged: FxHashSet<Index> = constraints
        .iter()
        .filter(|(_, c)| c.active && matches!(c.kind, ConstraintKind::Hinge { .. }))
        .flat_map(|(_, c)| c.kind.referenced_bodies())
        .map(|h| h.0)
        .collect();

    let mut transforms = CorrectedTransforms::default();
    let mut contacts = ContactCorrections::prepare(
        bodies,
        manifolds,
        contact_generation_positions,
        &hinged,
        config,
        dt,
        &mut transforms,
    );

    for _ in 0..config.iterations {
        contacts.iterate(&mut transforms);
        correct_constraint_drift(
            bodies,
            constraints,
            constraint_rows,
            config.constraint_correction_factor,
            &mut transforms,
        );
        correct_constraint_angular_drift(
            bodies,
            constraints,
            constraint_rows,
            config.constraint_correction_factor,
            &mut transforms,
        );
    }
    transforms.write_back(bodies);
}

/// Apply direct position corrections for constraint rows with
/// `CorrectionMode::PositionAndVelocity` and `RowKind::Linear`.
///
/// Reads live body transforms (from the `transforms` map, falling back to the
/// body arena) and applies mass-weighted corrections that reduce anchor drift
/// without injecting velocity.
///
/// Gating is driven by per-row metadata. Angular rows are handled separately
/// by `correct_constraint_angular_drift`.
fn correct_constraint_drift(
    bodies: &Arena<RigidBody>,
    constraints: &Arena<Constraint>,
    constraint_rows: &[ConstraintRow],
    correction_factor: f32,
    transforms: &mut CorrectedTransforms,
) {
    // Collect unique constraint indices that have linear position-correction rows.
    let mut corrected_indices: SmallVec<[Index; 4]> = SmallVec::new();
    for row in constraint_rows {
        if row.correction_mode == CorrectionMode::PositionAndVelocity
            && row.row_kind == RowKind::Linear
            && !corrected_indices.contains(&row.constraint_index)
        {
            corrected_indices.push(row.constraint_index);
        }
    }

    for index in corrected_indices {
        let Some(constraint) = constraints.get(index) else {
            continue;
        };
        if !constraint.active {
            continue;
        }

        match &constraint.kind {
            ConstraintKind::FollowPoint {
                body_a,
                body_b,
                local_anchor_a,
                local_anchor_b,
                compliance,
                ..
            } => {
                let linear_factor = correction_factor / (1.0 + compliance);
                correct_follow_point_drift(
                    bodies,
                    body_a.0,
                    body_b.0,
                    local_anchor_a,
                    local_anchor_b,
                    linear_factor,
                    transforms,
                );
            }

            ConstraintKind::BallJoint {
                body_a,
                body_b,
                local_anchor_a,
                local_anchor_b,
                compliance,
                ..
            }
            | ConstraintKind::Fixed {
                body_a,
                body_b,
                local_anchor_a,
                local_anchor_b,
                compliance,
                ..
            }
            | ConstraintKind::Hinge {
                body_a,
                body_b,
                local_anchor_a,
                local_anchor_b,
                compliance,
                ..
            } => {
                let linear_factor = correction_factor / (1.0 + compliance);
                if let Some(ha) = body_a {
                    correct_follow_point_drift(
                        bodies,
                        ha.0,
                        body_b.0,
                        local_anchor_a,
                        local_anchor_b,
                        linear_factor,
                        transforms,
                    );
                } else {
                    let world_anchor = Point3::from(*local_anchor_a);
                    correct_anchor_point_drift(
                        bodies,
                        body_b.0,
                        local_anchor_b,
                        &world_anchor,
                        linear_factor,
                        transforms,
                    );
                }
            }

            // KeepUpright has no linear rows, so it never reaches here.
            // Other angular-only constraints would be similarly excluded
            // by the RowKind::Linear filter above.
            _ => {}
        }
    }
}

/// Get the current (corrected) position and rotation for a body.
fn get_corrected_transform(
    bodies: &Arena<RigidBody>,
    handle: Index,
    transforms: &mut CorrectedTransforms,
) -> Option<(Point3<f32>, UnitQuaternion<f32>, f32, Matrix3<f32>)> {
    let body = bodies.get(handle)?;
    let slot = transforms.gather(handle, body);
    let transform = transforms.at(slot);
    Some((
        transform.position,
        transform.rotation,
        body.inv_mass(),
        body.world_inv_inertia(),
    ))
}

fn correct_follow_point_drift(
    bodies: &Arena<RigidBody>,
    handle_a: Index,
    handle_b: Index,
    local_anchor_a: &Vector3<f32>,
    local_anchor_b: &Vector3<f32>,
    linear_factor: f32,
    transforms: &mut CorrectedTransforms,
) {
    let Some((pos_a, rot_a, inv_mass_a, _)) = get_corrected_transform(bodies, handle_a, transforms)
    else {
        return;
    };
    let Some((pos_b, rot_b, inv_mass_b, _)) = get_corrected_transform(bodies, handle_b, transforms)
    else {
        return;
    };

    let anchor_a = pos_a + rot_a * local_anchor_a;
    let anchor_b = pos_b + rot_b * local_anchor_b;
    let error = anchor_b - anchor_a;

    if error.norm_squared() > 1e-14 {
        let inv_mass_sum = inv_mass_a + inv_mass_b;
        if inv_mass_sum > 0.0 {
            let correction = error * linear_factor;
            if let Some(t) = transforms.get_mut(handle_a) {
                t.position += correction * (inv_mass_a / inv_mass_sum);
            }
            if let Some(t) = transforms.get_mut(handle_b) {
                t.position -= correction * (inv_mass_b / inv_mass_sum);
            }
        }
    }
}

fn correct_anchor_point_drift(
    bodies: &Arena<RigidBody>,
    handle: Index,
    local_anchor: &Vector3<f32>,
    world_anchor: &Point3<f32>,
    linear_factor: f32,
    transforms: &mut CorrectedTransforms,
) {
    let Some((pos, rot, inv_mass, _)) = get_corrected_transform(bodies, handle, transforms) else {
        return;
    };
    if inv_mass == 0.0 {
        return;
    }

    let anchor = pos + rot * local_anchor;
    let error = anchor - world_anchor;

    if error.norm_squared() > 1e-14 {
        let correction = error * linear_factor;
        if let Some(t) = transforms.get_mut(handle) {
            t.position -= correction;
        }
    }
}

// ---------------------------------------------------------------------------
// Joint angular position correction
// ---------------------------------------------------------------------------

/// Apply direct rotation corrections for constraint rows with
/// `CorrectionMode::PositionAndVelocity`, `RowKind::Angular`, and
/// `Enforcement::Iterative`.
///
/// This is the angular complement to `correct_constraint_drift` (which handles
/// linear rows). Rows with `Enforcement::HardProjection` are excluded — those
/// are handled by the projection pass in the solver.
///
/// Safe for joint rows because:
/// - Joint angular locks don't fight friction (no friction to fight).
/// - The correction is along a well-defined locked axis.
/// - The constraint and its correction both drive the same error to zero.
fn correct_constraint_angular_drift(
    bodies: &Arena<RigidBody>,
    constraints: &Arena<Constraint>,
    constraint_rows: &[ConstraintRow],
    correction_factor: f32,
    transforms: &mut CorrectedTransforms,
) {
    let mut corrected_indices: SmallVec<[Index; 4]> = SmallVec::new();
    for row in constraint_rows {
        if row.correction_mode == CorrectionMode::PositionAndVelocity
            && row.row_kind == RowKind::Angular
            && row.enforcement == Enforcement::Iterative
            && !corrected_indices.contains(&row.constraint_index)
        {
            corrected_indices.push(row.constraint_index);
        }
    }

    for index in corrected_indices {
        let Some(constraint) = constraints.get(index) else {
            continue;
        };
        if !constraint.active {
            continue;
        }

        match &constraint.kind {
            ConstraintKind::Hinge {
                body_a,
                body_b,
                local_axis_a,
                local_axis_b,
                compliance,
                ..
            } => {
                let angular_factor = correction_factor / (1.0 + compliance);
                correct_hinge_angular_drift(
                    bodies,
                    body_a.map(|h| h.0),
                    body_b.0,
                    local_axis_a,
                    local_axis_b,
                    angular_factor,
                    transforms,
                );
            }

            ConstraintKind::KeepUpright {
                body,
                target_up,
                compliance,
                max_impulse,
            } => {
                // NGS rotates the body directly, with no impulse to bound and
                // no softness to answer to, so it would right a torque-limited
                // platform for free and stand a compliant one up against its
                // own spring. Either way the velocity rows are the whole story
                // — which is the point: limited authority may not recover, and
                // a spring is supposed to hold a deflection.
                if max_impulse.is_finite() || *compliance > 0.0 {
                    continue;
                }
                correct_upright_angular_drift(
                    bodies,
                    body.0,
                    target_up,
                    correction_factor,
                    transforms,
                );
            }

            ConstraintKind::KeepAttitude {
                body,
                pitch,
                compliance,
                max_impulse,
                righting_rate,
            } => {
                // As KeepUpright: a bounded or compliant attitude answers to
                // its velocity rows alone, and so does one that turns its
                // body back at a rate.
                if max_impulse.is_finite() || *compliance > 0.0 || righting_rate.is_finite() {
                    continue;
                }
                correct_attitude_drift(bodies, body.0, *pitch, correction_factor, transforms);
            }

            ConstraintKind::Fixed {
                body_a,
                body_b,
                reference,
                compliance,
                ..
            } => {
                let angular_factor = correction_factor / (1.0 + compliance);
                correct_fixed_angular_drift(
                    bodies,
                    body_a.map(|h| h.0),
                    body_b.0,
                    reference,
                    angular_factor,
                    transforms,
                );
            }

            _ => {}
        }
    }
}

/// Correct hinge axis misalignment via direct rotation.
///
/// Uses the cross product of the two world-space hinge axes to compute the
/// rotation vector that aligns them. For small misalignment angles,
/// `world_axis_b × world_axis_a ≈ sin(θ) * rotation_axis`, which gives both
/// the correct direction and magnitude for the correction.
fn correct_hinge_angular_drift(
    bodies: &Arena<RigidBody>,
    handle_a: Option<Index>,
    handle_b: Index,
    local_axis_a: &UnitVector3<f32>,
    local_axis_b: &UnitVector3<f32>,
    angular_factor: f32,
    transforms: &mut CorrectedTransforms,
) {
    let Some((_, rot_b, _, _)) = get_corrected_transform(bodies, handle_b, transforms) else {
        return;
    };

    let world_axis_a = if let Some(ha) = handle_a {
        let Some((_, rot_a, _, _)) = get_corrected_transform(bodies, ha, transforms) else {
            return;
        };
        rot_a * local_axis_a.into_inner()
    } else {
        local_axis_a.into_inner()
    };

    let world_axis_b = rot_b * local_axis_b.into_inner();

    // Cross product gives the rotation vector to align world_axis_b with
    // world_axis_a. For small angles, magnitude ≈ sin(θ) ≈ θ.
    let error = world_axis_b.cross(&world_axis_a);
    if error.norm_squared() < 1e-14 {
        return;
    }

    let correction = error * angular_factor;

    if let Some(ha) = handle_a {
        // Two-body: split correction by inverse inertia magnitude.
        let Some((_, _, _, inv_inertia_a)) = get_corrected_transform(bodies, ha, transforms) else {
            return;
        };
        let Some((_, _, _, inv_inertia_b)) = get_corrected_transform(bodies, handle_b, transforms)
        else {
            return;
        };
        let trace_a = inv_inertia_a.trace();
        let trace_b = inv_inertia_b.trace();
        let total = trace_a + trace_b;
        if total > 0.0 {
            if let Some(t) = transforms.get_mut(ha) {
                t.rotation =
                    integrate_orientation(t.rotation, -correction * (trace_a / total), 1.0);
            }
            if let Some(t) = transforms.get_mut(handle_b) {
                t.rotation = integrate_orientation(t.rotation, correction * (trace_b / total), 1.0);
            }
        }
    } else {
        // World-anchored: body_b gets the full correction.
        if let Some(t) = transforms.get_mut(handle_b) {
            t.rotation = integrate_orientation(t.rotation, correction, 1.0);
        }
    }
}

/// Turn a Fixed joint's bodies back toward the rotation it holds between
/// them, split between the two by inverse inertia as a hinge's is.
fn correct_fixed_angular_drift(
    bodies: &Arena<RigidBody>,
    handle_a: Option<Index>,
    handle_b: Index,
    reference: &UnitQuaternion<f32>,
    angular_factor: f32,
    transforms: &mut CorrectedTransforms,
) {
    let Some((_, rot_b, _, inv_inertia_b)) = get_corrected_transform(bodies, handle_b, transforms)
    else {
        return;
    };
    let body_a = match handle_a {
        Some(ha) => match get_corrected_transform(bodies, ha, transforms) {
            Some((_, rot_a, _, inv_inertia_a)) => Some((ha, rot_a, inv_inertia_a)),
            None => return,
        },
        None => None,
    };

    let error = fixed::orientation_error(body_a.map(|(_, rot_a, _)| rot_a), rot_b, reference);
    if error.norm_squared() < 1e-14 {
        return;
    }
    let correction = -error * angular_factor;

    let share_b = match body_a {
        Some((ha, _, inv_inertia_a)) => {
            let (trace_a, trace_b) = (inv_inertia_a.trace(), inv_inertia_b.trace());
            let total = trace_a + trace_b;
            if total <= 0.0 {
                return;
            }
            if let Some(t) = transforms.get_mut(ha) {
                t.rotation =
                    integrate_orientation(t.rotation, -correction * (trace_a / total), 1.0);
            }
            trace_b / total
        }
        None => 1.0,
    };
    if let Some(t) = transforms.get_mut(handle_b) {
        t.rotation = integrate_orientation(t.rotation, correction * share_b, 1.0);
    }
}

/// Correct tilt error for KeepUpright-style constraints.
///
/// Uses the cross product of the body's current up and the target direction
/// to compute the rotation vector that aligns them. Same approach as hinge
/// axis correction — the cross product gives the correct rotation axis and
/// magnitude for any misalignment angle.
fn correct_upright_angular_drift(
    bodies: &Arena<RigidBody>,
    handle: Index,
    target_up: &UnitVector3<f32>,
    angular_factor: f32,
    transforms: &mut CorrectedTransforms,
) {
    let Some((_, rot, _, _)) = get_corrected_transform(bodies, handle, transforms) else {
        return;
    };

    let local_up = rot * Vector3::y();
    let error = local_up.cross(&target_up.into_inner());
    if error.norm_squared() < 1e-14 {
        return;
    }

    let correction = error * angular_factor;
    if let Some(t) = transforms.get_mut(handle) {
        t.rotation = integrate_orientation(t.rotation, correction, 1.0);
    }
}

/// Correct attitude error for KeepAttitude by rotating the body directly,
/// about the two horizontal axes of its heading frame only.
fn correct_attitude_drift(
    bodies: &Arena<RigidBody>,
    handle: Index,
    pitch: f32,
    angular_factor: f32,
    transforms: &mut CorrectedTransforms,
) {
    let Some((_, rot, _, _)) = get_corrected_transform(bodies, handle, transforms) else {
        return;
    };
    let (error, _, _) = keep_attitude::attitude_error(&rot, pitch);
    if error.norm_squared() < 1e-14 {
        return;
    }
    if let Some(t) = transforms.get_mut(handle) {
        t.rotation = integrate_orientation(t.rotation, error * angular_factor, 1.0);
    }
}

// ---------------------------------------------------------------------------
// Contact damping
// ---------------------------------------------------------------------------

/// Slow the linear and angular motion of every body that touches something.
fn damp_touching_bodies(
    bodies: &mut Arena<RigidBody>,
    manifolds: &[SolverManifold],
    config: &PositionCorrectionConfig,
    dt: f32,
) {
    let kept = |damping: f32| (1.0 - damping * dt).clamp(0.0, 1.0);
    let linear = kept(config.contact_linear_damping);
    let angular = kept(config.contact_rolling_resistance);
    if linear >= 1.0 && angular >= 1.0 {
        return;
    }

    let mut touching = BodySlots::default();
    for SolverManifold { header, .. } in manifolds.iter().filter(|m| m.has_met()) {
        for handle in header.body_a.into_iter().chain([header.body_b]) {
            if touching.get(handle.0).is_none() {
                touching.add(handle.0);
            }
        }
    }
    for index in touching.handles() {
        if let Some(body) = bodies.get_mut(*index).filter(|body| body.is_solved()) {
            body.set_linear_velocity(body.linear_velocity() * linear);
            body.set_angular_velocity(body.angular_velocity() * angular);
        }
    }
}
