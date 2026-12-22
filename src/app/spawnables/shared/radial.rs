//! A closed surface given by how far out it is each way from its middle: a
//! fruit's skin, which pieces can be cut from by direction.

use std::f32::consts::{PI, TAU};

use nalgebra::Vector3;

/// How far to either side the surface is read for the way it faces, rad.
const STEP: f32 = 0.01;

/// The way out from the middle, `turn` of the way round from +Z towards +X
/// and `polar` radians down from the top. A whole turn, and every turn at
/// either end, comes to the very same point: a skin meshed all the way round
/// has to meet itself to the last bit, or its coarser levels open along the
/// seam.
pub fn direction(turn: f32, polar: f32) -> Vector3<f32> {
    if polar <= 0.0 {
        return Vector3::y();
    }
    if polar >= PI {
        return -Vector3::y();
    }
    let (sin, cos) = (turn.rem_euclid(1.0) * TAU).sin_cos();
    Vector3::new(polar.sin() * sin, polar.cos(), polar.sin() * cos)
}

/// The point out along `out`, a unit vector, of the surface `point` gives by
/// direction, and the way it faces there.
pub fn surface(
    point: impl Fn(Vector3<f32>) -> Vector3<f32>,
    out: Vector3<f32>,
) -> (Vector3<f32>, Vector3<f32>) {
    let aside = if out.y.abs() < 0.9 {
        Vector3::y()
    } else {
        Vector3::x()
    };
    let one = out.cross(&aside).normalize();
    let other = out.cross(&one);
    let slope = |way: Vector3<f32>| {
        point((out + way * STEP).normalize()) - point((out - way * STEP).normalize())
    };
    let facing = slope(one).cross(&slope(other)).normalize();
    let facing = if facing.dot(&out) < 0.0 {
        -facing
    } else {
        facing
    };
    (point(out), facing)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_meets_itself_exactly_all_the_way_round() {
        for polar in [0.0, 0.4, 1.7, 3.0, PI] {
            assert_eq!(direction(0.0, polar), direction(1.0, polar));
        }
        assert_eq!(direction(0.3, 0.0), direction(0.8, 0.0));
        assert_eq!(direction(0.3, PI), direction(0.8, PI));
    }

    #[test]
    fn a_ball_faces_straight_out_all_over() {
        for (turn, polar) in [(0.0, 0.0), (0.2, 0.7), (0.6, 1.6), (0.9, 3.1)] {
            let out = direction(turn, polar);
            let (at, facing) = surface(|out| out * 0.5, out);
            assert!((at - out * 0.5).norm() < 1e-6);
            assert!((facing - out).norm() < 1e-3, "{out:?} faces {facing:?}");
        }
    }
}
