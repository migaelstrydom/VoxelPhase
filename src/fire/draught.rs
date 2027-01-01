//! The air a fire draws in, and where it carries each flame.
//!
//! A fire pulls air in along the ground from all sides, so its flames lean
//! towards its middle and run together over it. Up the side of a thing they
//! can only climb; they bend once they stand clear of its top:
//!
//! ```text
//!            )|(          over the top, in towards the middle
//!           / | \
//!         ┌┴──┴──┴┐
//!         ││     ││       up the sides, straight
//! ```

use nalgebra::Vector3;

use super::burn_points::BurnPoint;

/// How far off burning counts as the same fire, m, and at the least for each
/// metre between points: a big thing with points far apart is one fire too.
const REACH: f32 = 0.95;
const REACH_PER_SPACING: f32 = 5.0;
/// How near overhead another point must be for a flame to climb past it, for
/// each metre between points.
const OVERHEAD: f32 = 1.8;
/// How far in a flame is carried for each metre it stands clear, before the
/// middle is near.
const PULL: f32 = 0.55;

/// Where the draught carries one point's flame.
#[derive(Clone, Copy, Debug, Default)]
pub struct Draught {
    /// The level way from the point to the middle of the fire about it, m, in
    /// the body's frame.
    inward: Vector3<f32>,
    /// How far above the point what it stands on goes on, m.
    climb: f32,
    /// How near the middle it stands: 0 at the fire's edge, 1 in its middle.
    pub middle: f32,
}

impl Draught {
    /// The draught at each of `points`, for a fire whose up is `up`.
    pub fn over(points: &[BurnPoint], up: &Vector3<f32>) -> Vec<Self> {
        points
            .iter()
            .map(|point| Self::at(point, points, up))
            .collect()
    }

    fn at(point: &BurnPoint, points: &[BurnPoint], up: &Vector3<f32>) -> Self {
        let reach = REACH.max(REACH_PER_SPACING * point.spacing);
        let overhead = OVERHEAD * point.spacing;
        let mut way = Vector3::zeros();
        let mut weight = 0.0;
        let mut climb: f32 = 0.0;
        for other in points {
            let to = other.position - point.position;
            let rise = to.dot(up);
            let level = to - up * rise;
            let off = level.norm_squared();
            if off < overhead * overhead {
                climb = climb.max(rise);
            }
            let near = 1.0 - (off + 0.25 * rise * rise) / (reach * reach);
            if near > 0.0 {
                way += level * near;
                weight += near;
            }
        }
        let inward = if weight > 0.0 { way / weight } else { way };
        Self {
            inward,
            climb,
            middle: (1.0 - inward.norm() / (0.45 * reach)).clamp(0.0, 1.0),
        }
    }

    /// How far in from its root a flame is carried by the height `height`
    /// over it, m, in the body's frame: never past the middle.
    pub fn carried(&self, height: f32) -> Vector3<f32> {
        let clear = (height - self.climb).max(0.0);
        let way = self.inward.norm();
        if way < 1e-4 {
            return Vector3::zeros();
        }
        self.inward * (1.0 - (-PULL * clear / way).exp())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fire::tinder::Tinder;
    use nalgebra::Point3;

    /// The walls and top of a cube a metre on a side, standing on y = 0.
    fn cube() -> Vec<BurnPoint> {
        let spacing = 0.2;
        let mut points = Vec::new();
        for i in 0..=5 {
            for j in 0..=5 {
                for k in 0..=5 {
                    let side = [i, k].iter().any(|&n| n == 0 || n == 5);
                    if side || j == 5 {
                        let [x, y, z] = [i, j, k].map(|n| n as f32 * spacing);
                        points.push(BurnPoint {
                            position: Point3::new(x - 0.5, y, z - 0.5),
                            normal: Vector3::y(),
                            tinder: Tinder::Wood,
                            spacing,
                            seed: 0.5,
                            patch: 0.5,
                        });
                    }
                }
            }
        }
        points
    }

    #[test]
    fn flames_climb_a_side_and_lean_in_over_the_top() {
        let points = cube();
        let draughts = Draught::over(&points, &Vector3::y());
        for (point, draught) in points.iter().zip(&draughts) {
            let out = Vector3::new(point.position.x, 0.0, point.position.z);
            // Nowhere does one lean out.
            assert!(draught.carried(2.0).dot(&out) <= 1e-4);
            if out.norm() > 0.49 {
                let below_top = 1.0 - point.position.y;
                assert!(draught.carried(0.9 * below_top).norm() < 1e-4);
                assert!(draught.carried(below_top + 0.8).norm() > 0.08);
            }
            // None is carried past the middle.
            assert!(draught.carried(50.0).norm() <= out.norm() + 1e-3);
        }
    }
}
