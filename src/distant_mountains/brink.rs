//! The line round a mountain where it is widest, which wanders up and down.

use nalgebra::Vector3;

use super::body::Footing;
use super::config::DistantMountain;
use crate::utils::noise::perlin_3d;

/// How far up and down a floating mountain's brink wanders, of its radius,
/// and how many times it does so across one.
const WANDER: f32 = 0.35;
const WANDERS: f32 = 1.3;

/// The line round a mountain where it is widest.
#[derive(Clone, Copy, Debug)]
pub struct Brink {
    radius: f32,
    /// How far up and down it wanders, of its radius.
    wander: f32,
    seed: u32,
}

impl Brink {
    /// The brink of the mountain `asked` for: level where it stands in a sea.
    pub fn of(asked: &DistantMountain, footing: Footing) -> Self {
        Self {
            radius: asked.radius,
            wander: match footing {
                Footing::Air => WANDER,
                Footing::Sea => 0.0,
            },
            seed: asked.seed,
        }
    }

    /// `point` moved up or down with the brink: the whole form is bent as one,
    /// less the farther from the brink's height, and not at all a radius off
    /// it.
    pub fn bend(&self, point: Vector3<f32>) -> Vector3<f32> {
        let near = (1.0 - point.y.abs() / self.radius).max(0.0);
        point + Vector3::y() * self.rise(point) * near
    }

    /// The point that [`bend`](Self::bend) moves to `point`.
    pub fn unbent(&self, point: Vector3<f32>) -> Vector3<f32> {
        if point.y.abs() >= self.radius {
            return point;
        }
        let rise = self.rise(point);
        let above = point.y - rise;
        let height = above / (1.0 - above.signum() * rise / self.radius);
        Vector3::new(point.x, height, point.z)
    }

    /// How far up the brink itself is moved, over or under `point`, m.
    fn rise(&self, point: Vector3<f32>) -> f32 {
        let at = point / self.radius * WANDERS;
        self.radius * self.wander * perlin_3d(at.x, 0.5, at.z, self.seed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unbent_undoes_a_bend() {
        let brink = Brink {
            radius: 30.0,
            wander: WANDER,
            seed: 5,
        };
        for nth in 0..200 {
            let nth = nth as f32;
            let point = Vector3::new(nth.sin() * 30.0, nth * 0.4 - 40.0, (nth * 1.7).cos() * 30.0);
            let back = brink.unbent(brink.bend(point));
            assert!((back - point).norm() < 1e-3, "{point} came back as {back}");
        }
    }
}
