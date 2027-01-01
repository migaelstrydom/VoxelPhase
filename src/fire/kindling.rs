//! A flammable body near a fire, warming until it catches.

use nalgebra::{Isometry3, Point3};
use specs::{Component, DenseVecStorage};

use super::burn_points::BurnPoint;
use super::flames::Flame;

/// The gap fire jumps, from the side of a flame to what it lights, m.
const GAP: f32 = 0.5;
/// How much of its warmth what no flame is near loses in a second.
const COOLS: f32 = 0.25;

/// A flammable body near a fire, not yet alight.
#[derive(Component, Debug)]
#[storage(DenseVecStorage)]
pub struct Kindling {
    /// Where it will burn, in the body's frame.
    points: Vec<BurnPoint>,
    /// How near it is to catching: 0 cold, 1 alight.
    warmth: f32,
}

impl Kindling {
    pub fn new(points: Vec<BurnPoint>) -> Self {
        Self {
            points,
            warmth: 0.0,
        }
    }

    /// Its burn points, for the fire that has caught it.
    pub fn into_points(self) -> Vec<BurnPoint> {
        self.points
    }

    /// How far from its origin a flame can be and light it, m.
    pub fn reach(&self) -> f32 {
        let farthest = self
            .points
            .iter()
            .map(|point| point.position.coords.norm())
            .fold(0.0, f32::max);
        farthest + GAP
    }

    /// Holds it in `flames` for `dt`, standing at `pose`. Where in the world it
    /// has caught, once it has.
    pub fn hold(
        &mut self,
        flames: &[Flame],
        pose: &Isometry3<f32>,
        dt: f32,
    ) -> Option<Point3<f32>> {
        let nearest = self
            .points
            .iter()
            .map(|point| {
                let place = pose * point.position;
                let off = flames
                    .iter()
                    .map(|flame| flame.distance(&place))
                    .fold(f32::MAX, f32::min);
                (off, place, point.tinder)
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .filter(|(off, ..)| *off < GAP);
        let Some((_, place, tinder)) = nearest else {
            self.warmth = (self.warmth - COOLS * dt).max(0.0);
            return None;
        };
        self.warmth += dt / tinder.catches_in();
        (self.warmth >= 1.0).then_some(place)
    }
}
