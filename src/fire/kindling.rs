//! What of a body can burn, and how near each place of it is to burning.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Vector3};
use specs::{Component, DenseVecStorage};

use super::burn_points::BurnPoint;
use super::flames::Flame;
use super::warmth::Warmth;

/// The gap fire jumps, from the side of a flame to what it lights, m.
const GAP: f32 = 0.5;

/// Where a body can burn, and how warm it is there. A flammable body near a
/// fire has one of its own, and a [`Burning`](super::Burning) one holds its.
#[derive(Component, Clone, Debug)]
#[storage(DenseVecStorage)]
pub struct Kindling {
    /// Where it can burn, in the body's frame. Never changed in place: another
    /// list means that the body has.
    points: Arc<[BurnPoint]>,
    /// How warm it is at each of `points`.
    warmth: Vec<Warmth>,
}

/// What came of holding kindling in flames.
#[derive(Debug, Default)]
pub struct Held {
    /// Where in the world it has caught, if it has.
    pub caught: Option<Point3<f32>>,
    /// Where in the world the flames are boiling water off it.
    pub steaming: Vec<Point3<f32>>,
    /// Whether any of it that was wet is now dry.
    pub dried: bool,
}

impl Kindling {
    /// All of it dry and cold.
    pub fn new(points: Vec<BurnPoint>) -> Self {
        Self {
            warmth: vec![Warmth::COLD; points.len()],
            points: points.into(),
        }
    }

    /// Where it can burn, in the body's frame. The same list for as long as its
    /// body is the same.
    pub fn points(&self) -> &Arc<[BurnPoint]> {
        &self.points
    }

    /// How warm it is at its `i`th point.
    pub fn warmth(&self, i: usize) -> Warmth {
        self.warmth[i]
    }

    pub(super) fn warmth_mut(&mut self, i: usize) -> &mut Warmth {
        &mut self.warmth[i]
    }

    /// The warmth of `whole` at its points `from`, on `points` of a part of it.
    pub(super) fn part_of(whole: &Self, points: Vec<BurnPoint>, from: &[usize]) -> Self {
        Self {
            points: points.into(),
            warmth: from.iter().map(|&i| whole.warmth[i]).collect(),
        }
    }

    /// Keeps it where it is when its body's origin has gone by `moved`, in the
    /// body's own frame.
    pub(super) fn follow_origin(&mut self, moved: Vector3<f32>) {
        let follow = |point: &BurnPoint| BurnPoint {
            position: point.position - moved,
            ..*point
        };
        self.points = self.points.iter().map(follow).collect();
    }

    /// How far from its body's origin a flame can be and light it, m.
    pub fn reach(&self) -> f32 {
        let farthest = self
            .points
            .iter()
            .map(|point| point.position.coords.norm())
            .fold(0.0, f32::max);
        farthest + GAP
    }

    /// Soaks what of it is `under` water, a place in the world, its body
    /// standing at `pose`.
    pub fn soak(&mut self, pose: &Isometry3<f32>, under: impl Fn(&Point3<f32>) -> bool) {
        for (point, warmth) in self.points.iter().zip(&mut self.warmth) {
            if under(&(pose * point.position)) {
                *warmth = Warmth::SOAKED;
            }
        }
    }

    /// Loses to water so much `warmth` at each place in the world, its body
    /// standing at `pose`.
    pub fn quench(&mut self, pose: &Isometry3<f32>, warmth: impl Fn(&Point3<f32>) -> f32) {
        for (point, left) in self.points.iter().zip(&mut self.warmth) {
            left.quench(warmth(&(pose * point.position)));
        }
    }

    /// Holds it in `flames` for `dt`, its body standing at `pose`: what of it
    /// they reach warms, and the rest cools or dries in the air. Only those of
    /// its points that `may` are touched.
    pub fn hold(
        &mut self,
        flames: &[Flame],
        pose: &Isometry3<f32>,
        dt: f32,
        may: impl Fn(usize) -> bool,
    ) -> Held {
        let mut held = Held::default();
        let mut nearest = f32::MAX;
        let places = self.points.iter().zip(&mut self.warmth).enumerate();
        for (_, (point, warmth)) in places.filter(|(i, _)| may(*i)) {
            let place = pose * point.position;
            let off = flames
                .iter()
                .map(|flame| flame.distance(&place))
                .fold(f32::MAX, f32::min);
            let was_wet = warmth.is_wet();
            if off < GAP {
                warmth.warm(dt, point.tinder);
                if was_wet {
                    held.steaming.push(place);
                }
                if warmth.is_alight() && off < nearest {
                    nearest = off;
                    held.caught = Some(place);
                }
            } else {
                warmth.air(dt);
            }
            held.dried |= was_wet && !warmth.is_wet();
        }
        held
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fire::flames::Flames;
    use crate::fire::testing::{burning_post, post};

    /// Seconds that a post beside a burning one takes to catch, its lowest
    /// metre `wet` or not, and how high up it does.
    fn catches(wet: bool) -> (f32, f32) {
        let mut fire = burning_post();
        fire.advance(6.0, Isometry3::identity());
        let flames = Flames::of(std::iter::once((&fire, Isometry3::identity())));
        let pose = Isometry3::translation(0.3, 0.0, 0.0);
        let mut kindling = Kindling::new(post(2.0));
        kindling.soak(&pose, |at| wet && at.y < 1.0);
        let flames = flames.within(&pose.translation.vector.into(), kindling.reach());
        (1..)
            .find_map(|step| {
                let held = kindling.hold(&flames, &pose, 0.1, |_| true);
                Some((step as f32 * 0.1, held.caught?.y))
            })
            .unwrap()
    }

    #[test]
    fn fire_takes_the_dry_end_of_what_is_half_wet() {
        let (dry_after, _) = catches(false);
        let (after, at) = catches(true);
        assert!(
            (after - dry_after).abs() < 0.2,
            "{after} s, not {dry_after}"
        );
        assert!(at >= 1.0, "caught {at} m up");
    }

    #[test]
    fn what_is_wet_steams_in_the_flames_and_only_there() {
        let mut fire = burning_post();
        fire.advance(6.0, Isometry3::identity());
        let flames = Flames::of(std::iter::once((&fire, Isometry3::identity())));
        let pose = Isometry3::translation(0.3, 0.0, 0.0);
        let near = flames.within(&pose.translation.vector.into(), 5.0);
        assert!(!near.is_empty());
        let mut kindling = Kindling::new(post(2.0));
        kindling.soak(&pose, |_| true);
        assert!(!kindling
            .hold(&near, &pose, 0.1, |_| true)
            .steaming
            .is_empty());
        assert!(kindling.hold(&[], &pose, 0.1, |_| true).steaming.is_empty());
    }
}
