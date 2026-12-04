//! Placing, projecting and painting: what every part of the piper's
//! sculpture is put together with.

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};

use crate::app::creatures::look::Painted;
use crate::sculpture::{Spot, Tint};
use crate::shape::Clay;

/// A point given as three numbers, as a vector.
pub(super) fn vector(point: (f32, f32, f32)) -> Vector3<f32> {
    Vector3::new(point.0, point.1, point.2)
}

/// A vector as the three numbers clay takes a point as.
pub(super) fn triple(point: Vector3<f32>) -> (f32, f32, f32) {
    (point.x, point.y, point.z)
}

/// 0 below `low`, 1 above `high`, eased between.
pub(super) fn ease(low: f32, high: f32, x: f32) -> f32 {
    let t = ((x - low) / (high - low)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// The placing that turns by `turn` and then moves by `shift`.
pub(super) fn placing(turn: UnitQuaternion<f32>, shift: Vector3<f32>) -> Isometry3<f32> {
    Isometry3::from_parts(Translation3::from(shift), turn)
}

/// A tint that multiplies the paint by `tint`.
pub(super) fn washed(tint: Vector3<f32>) -> impl Tint {
    Painted(move |_: &Spot, paint: Vector3<f32>| paint.component_mul(&tint))
}

/// How closed in a spot is, 0 open to 1 as closed as clay's occlusion
/// gets.
pub(super) fn closed(spot: &Spot) -> f32 {
    (1.0 - spot.open) / 0.75
}

/// The turn that sets +Y along `up` and +Z as near `forward` as that
/// allows.
pub(super) fn turned_to(up: Vector3<f32>, forward: Vector3<f32>) -> UnitQuaternion<f32> {
    let up = up.normalize();
    let forward = (forward - up * forward.dot(&up))
        .try_normalize(1e-6)
        .unwrap_or_else(|| up.cross(&Vector3::x()).normalize());
    UnitQuaternion::from_basis_unchecked(&[up.cross(&forward), up, forward])
}

/// Where a ray from `from` (inside `form`) along `along` comes out of it,
/// and the way out of the form there.
pub(super) fn surface(
    form: &Clay,
    from: Vector3<f32>,
    along: Vector3<f32>,
) -> (Vector3<f32>, Vector3<f32>) {
    let along = along.normalize();
    let (mut inside, mut outside) = (0.0, 1.5);
    for _ in 0..24 {
        let middle = 0.5 * (inside + outside);
        if form.distance(from + along * middle) < 0.0 {
            inside = middle;
        } else {
            outside = middle;
        }
    }
    let point = from + along * inside;
    (point, way_out(form, point).unwrap_or(along))
}

/// The way out of `form` at `point`, if it has one there.
pub(super) fn way_out(form: &Clay, point: Vector3<f32>) -> Option<Vector3<f32>> {
    let slope = |axis: Vector3<f32>| {
        form.distance(point + axis * 0.004) - form.distance(point - axis * 0.004)
    };
    Vector3::new(
        slope(Vector3::x()),
        slope(Vector3::y()),
        slope(Vector3::z()),
    )
    .try_normalize(1e-9)
}
