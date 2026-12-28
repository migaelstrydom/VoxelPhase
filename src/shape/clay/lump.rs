//! A lump: one mass a form is modelled of, and how far it is from a point.

use nalgebra::Vector3;

use super::region::{Region, Span};
use crate::shape::Ellipsoid;

/// Radius of the ball that stands for a half-space, m: its side bows less
/// than a millimetre across half a metre.
const HALF_SPACE_RADIUS: f32 = 50.0;

/// The square of the length, m², under which a limb is a ball.
const NO_LENGTH: f32 = 1e-12;

/// One lump of clay.
#[derive(Clone, Copy, Debug)]
pub enum Lump {
    /// A rounded mass.
    Ball(Ellipsoid),
    /// A limb: round in section, `radii.0` thick at `from` and `radii.1` at
    /// `to`, rounded at both ends.
    Limb {
        from: Vector3<f32>,
        to: Vector3<f32>,
        radii: (f32, f32),
    },
}

impl Lump {
    /// A ball of `radius` at `centre`.
    pub fn ball(radius: f32, centre: (f32, f32, f32)) -> Self {
        Lump::Ball(Ellipsoid::ball(
            radius,
            Vector3::new(centre.0, centre.1, centre.2),
        ))
    }

    /// An ellipsoid of `radii` at `centre`, on the form's axes.
    pub fn mass(radii: (f32, f32, f32), centre: (f32, f32, f32)) -> Self {
        Lump::Ball(Ellipsoid::new(radii, centre))
    }

    /// A limb from `from` to `to`.
    pub fn limb(from: (f32, f32, f32), to: (f32, f32, f32), radii: (f32, f32)) -> Self {
        Lump::Limb {
            from: Vector3::new(from.0, from.1, from.2),
            to: Vector3::new(to.0, to.1, to.2),
            radii,
        }
    }

    /// Everything behind the plane through `point` that faces along
    /// `facing`, for cutting a form off flat: a ball so large that its side
    /// is a plane across anything a creature is made of. Only for
    /// [`Clay::cut`](super::Clay::cut); pressed on, it would be the whole form.
    pub fn half_space(point: Vector3<f32>, facing: Vector3<f32>) -> Self {
        let behind = point - facing.normalize() * HALF_SPACE_RADIUS;
        Lump::Ball(Ellipsoid::ball(HALF_SPACE_RADIUS, behind))
    }

    /// How far outside the lump `p` is; negative inside.
    pub(super) fn distance(&self, p: Vector3<f32>) -> f32 {
        match *self {
            Lump::Ball(ball) => ball.distance_outside(p),
            Lump::Limb { from, to, radii } => round_cone(p, from, to, radii.0, radii.1),
        }
    }

    /// The distances it is at over `region`.
    pub(super) fn over(&self, region: &Region) -> Span {
        let (low, high) = match *self {
            Lump::Ball(ball) => ball.distances_outside(region.centre, region.radius),
            Lump::Limb { from, to, radii } => {
                let (length, taper) = ((to - from).norm_squared(), (radii.0 - radii.1).powi(2));
                if length >= NO_LENGTH && taper >= length {
                    // One end swallows the other, and it has no sides: the
                    // distance is from either end. Rounding could make it not
                    // a number, which whatever it is joined to takes for
                    // nowhere, so nothing is said of the most it can be.
                    let end = |at: Vector3<f32>, radius| (region.centre - at).norm() - radius;
                    let nearest = end(from, radii.0).min(end(to, radii.1));
                    (nearest - region.radius, f32::INFINITY)
                } else {
                    let middle = self.distance(region.centre);
                    (middle - region.radius, middle + region.radius)
                }
            }
        };
        let (centre, reach) = self.bounds();
        Span { low, high }.rounded(region.centre.norm() + region.radius + centre.norm() + reach)
    }

    /// A sphere that holds it: its centre and radius.
    pub(super) fn bounds(&self) -> (Vector3<f32>, f32) {
        match *self {
            Lump::Ball(ball) => (ball.centre, ball.radii.max()),
            Lump::Limb { from, to, radii } => (
                0.5 * (from + to),
                0.5 * (to - from).norm() + radii.0.max(radii.1),
            ),
        }
    }
}

/// Distance to a cone with rounded ends (Quilez's exact form).
fn round_cone(p: Vector3<f32>, a: Vector3<f32>, b: Vector3<f32>, r1: f32, r2: f32) -> f32 {
    let ba = b - a;
    let l2 = ba.norm_squared();
    if l2 < NO_LENGTH {
        return (p - a).norm() - r1.max(r2);
    }
    let rr = r1 - r2;
    let a2 = l2 - rr * rr;
    let il2 = 1.0 / l2;
    let pa = p - a;
    let y = pa.dot(&ba);
    let z = y - l2;
    let x2 = (pa * l2 - ba * y).norm_squared();
    let y2 = y * y * l2;
    let z2 = z * z * l2;
    let k = rr.signum() * rr * rr * x2;
    if z.signum() * a2 * z2 > k {
        return (x2 + z2).sqrt() * il2 - r2;
    }
    if y.signum() * a2 * y2 < k {
        return (x2 + y2).sqrt() * il2 - r1;
    }
    ((x2 * a2 * il2).sqrt() + y * rr) * il2 - r1
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_limb_is_as_thick_as_asked_at_each_end() {
        let limb = Lump::limb((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.2, 0.05));
        assert!((limb.distance(Vector3::new(0.3, 0.0, 0.0)) - 0.1).abs() < 0.02);
        assert!((limb.distance(Vector3::new(0.1, 1.0, 0.0)) - 0.05).abs() < 0.02);
        assert!(limb.distance(Vector3::new(0.0, 0.5, 0.0)) < 0.0);
    }
}
