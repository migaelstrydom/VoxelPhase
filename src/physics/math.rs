//! Math utilities for physics calculations.

use nalgebra::{Matrix3, UnitQuaternion, Vector3};

/// A symmetric tensor's principal axes, and its value along each.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrincipalAxes {
    /// The axes, as orthonormal columns, in the tensor's frame.
    pub axes: Matrix3<f32>,
    /// The tensor's value along each axis, in the columns' order.
    pub values: Vector3<f32>,
}

impl PrincipalAxes {
    /// The principal axes of the symmetric `tensor`.
    pub fn of(tensor: &Matrix3<f32>) -> Self {
        let eigen = tensor.symmetric_eigen();
        Self {
            axes: eigen.eigenvectors,
            values: eigen.eigenvalues,
        }
    }
}

impl Default for PrincipalAxes {
    /// The zero tensor's, along the frame's own axes.
    fn default() -> Self {
        Self {
            axes: Matrix3::identity(),
            values: Vector3::zeros(),
        }
    }
}

/// A body-frame inertia tensor (or its inverse) expressed in the world frame
/// of a body turned by `rotation`: I_world = R * I_local * R^T.
pub fn inertia_to_world(
    local_inertia: &Matrix3<f32>,
    rotation: &UnitQuaternion<f32>,
) -> Matrix3<f32> {
    let r = rotation.to_rotation_matrix();
    r.matrix() * local_inertia * r.matrix().transpose()
}

/// The matrix that applies `v × _`, so that `skew(v) * w == v.cross(&w)`.
///
/// The cross product written as a matrix, which is what lets a term
/// containing one be differentiated or inverted alongside the rest.
pub fn skew(v: &Vector3<f32>) -> Matrix3<f32> {
    Matrix3::new(0.0, -v.z, v.y, v.z, 0.0, -v.x, -v.y, v.x, 0.0)
}

/// Integrate a quaternion by angular velocity.
///
/// q' = q + (dt/2) * Quaternion(0, ω) * q
/// q' = normalize(q')
pub fn integrate_orientation(
    orientation: UnitQuaternion<f32>,
    angular_velocity: Vector3<f32>,
    dt: f32,
) -> UnitQuaternion<f32> {
    // Create quaternion from angular velocity (pure quaternion)
    let omega_quat = nalgebra::Quaternion::new(
        0.0,
        angular_velocity.x,
        angular_velocity.y,
        angular_velocity.z,
    );

    // q' = q + (dt/2) * omega_quat * q
    let delta = omega_quat * orientation.into_inner() * (dt * 0.5);
    let new_quat = orientation.into_inner() + delta;

    // Normalize to maintain unit quaternion
    UnitQuaternion::new_normalize(new_quat)
}
