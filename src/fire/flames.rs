//! The flames there are in the world, for what they may touch.

use nalgebra::{Isometry3, Point3, Vector3};

use super::burning::Burning;

/// How hot a flame must burn to do anything to what it touches: one that is
/// catching or dying does not.
const HOT_ENOUGH: f32 = 0.3;

/// One flame, as what it touches meets it: a line straight up.
#[derive(Clone, Copy, Debug)]
pub struct Flame {
    root: Point3<f32>,
    height: f32,
}

impl Flame {
    /// How far `point` is from it, m.
    pub fn distance(&self, point: &Point3<f32>) -> f32 {
        let up = (point.y - self.root.y).clamp(0.0, self.height);
        (point - self.root - Vector3::y() * up).norm()
    }
}

/// Every fire in the world, each with where its body stands.
pub struct Flames<'a> {
    fires: Vec<Source<'a>>,
}

struct Source<'a> {
    fire: &'a Burning,
    pose: Isometry3<f32>,
    /// How far from its body's origin its flames reach at their tallest, m.
    reach: f32,
}

impl Source<'_> {
    /// Whether a flame of it could be within `off` of `at`, m.
    fn may_be_near(&self, at: &Point3<f32>, off: f32) -> bool {
        (self.pose.translation.vector - at.coords).norm() < self.reach + off
    }
}

impl<'a> Flames<'a> {
    pub fn of(fires: impl Iterator<Item = (&'a Burning, Isometry3<f32>)>) -> Self {
        let going = fires.filter(|(fire, _)| fire.is_going());
        let fires = going.map(|(fire, pose)| Source {
            fire,
            pose,
            reach: fire
                .points()
                .iter()
                .map(|point| point.position.coords.norm() + point.flame_height(1.0))
                .fold(0.0, f32::max),
        });
        Self {
            fires: fires.collect(),
        }
    }

    /// Whether any body burns with flames that could be within `off` of `at`, m.
    pub fn may_be_near(&self, at: &Point3<f32>, off: f32) -> bool {
        self.fires.iter().any(|source| source.may_be_near(at, off))
    }

    /// The flames within `off` of `at`, m, that are hot enough to do anything.
    pub fn within(&self, at: &Point3<f32>, off: f32) -> Vec<Flame> {
        self.fires
            .iter()
            .filter(|source| source.may_be_near(at, off))
            .flat_map(|source| {
                source
                    .fire
                    .flames()
                    .filter(|(_, heat)| *heat >= HOT_ENOUGH)
                    .map(|(point, heat)| Flame {
                        root: source.pose * point.position,
                        height: point.flame_height(heat),
                    })
            })
            .filter(|flame| flame.distance(at) < off)
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fire::testing::burning_post;

    /// Its flames stand higher than the post, and are met to their tips.
    #[test]
    fn a_flame_is_met_all_the_way_up() {
        let mut fire = burning_post();
        fire.advance(3.0, Isometry3::identity());
        let pose = Isometry3::translation(5.0, 0.0, 0.0);
        let flames = Flames::of(std::iter::once((&fire, pose)));
        let (point, heat) = fire
            .flames()
            .filter(|(_, heat)| *heat >= HOT_ENOUGH)
            .max_by(|a, b| a.0.position.y.total_cmp(&b.0.position.y))
            .unwrap();
        let tip = pose * point.position + Vector3::y() * point.flame_height(heat);
        assert!(!flames.within(&tip, 0.01).is_empty());
        let over = tip + Vector3::y() * 0.5;
        assert!(flames.within(&over, 0.4).is_empty());
        assert!(!flames.within(&over, 0.6).is_empty());
    }
}
