//! How fire creeps over one body from where it caught: when it reaches each
//! burn point, by the quickest way over them.

use nalgebra::{Point3, Vector3};

use super::burn_points::BurnPoint;

/// How much farther off than the nearest point others catch at once with it,
/// m.
const CAUGHT_TOGETHER: f32 = 0.35;
/// How long those take to have all caught, s: the farther of them later, by
/// this share of it, and the rest by the patch they are in.
const CATCHES_OVER: f32 = 1.4;
const LATER_BY_DISTANCE: f32 = 0.6;
/// How much faster fire climbs than it creeps on the level, and how much
/// slower it goes down.
const CLIMB: f32 = 2.2;
const DESCENT: f32 = 0.5;
/// The farthest apart points are that have surface between them, m, and how
/// many times longer fire takes to cross to one farther off.
const JOINED: f32 = 0.5;
const GAP_COST: f32 = 4.0;
/// How uneven its creep is: a factor this far either side of 1.
const UNEVEN: f32 = 0.35;

/// When fire that starts at `from` reaches each of `points`, s from its
/// start; `up` is the world's, all in the body's frame.
pub fn arrivals(points: &[BurnPoint], from: Point3<f32>, up: Vector3<f32>) -> Vec<f32> {
    let mut at = first_caught(points, from);
    let mut settled = vec![false; points.len()];
    for _ in 0..points.len() {
        let Some(here) = (0..points.len())
            .filter(|&i| !settled[i])
            .min_by(|&a, &b| at[a].total_cmp(&at[b]))
        else {
            break;
        };
        settled[here] = true;
        for next in 0..points.len() {
            if !settled[next] {
                let took = crossing(&points[here], &points[next], &up);
                at[next] = at[next].min(at[here] + took);
            }
        }
    }
    at
}

/// When each point near where the fire starts catches, s; the rest, never.
fn first_caught(points: &[BurnPoint], from: Point3<f32>) -> Vec<f32> {
    let off = |point: &BurnPoint| (point.position - from).norm();
    let nearest = points.iter().map(off).fold(f32::MAX, f32::min);
    points
        .iter()
        .map(|point| {
            let beyond = (off(point) - nearest) / CAUGHT_TOGETHER;
            if beyond <= 1.0 {
                let later = LATER_BY_DISTANCE * beyond + (1.0 - LATER_BY_DISTANCE) * point.patch;
                CATCHES_OVER * later
            } else {
                f32::INFINITY
            }
        })
        .collect()
}

/// How long fire takes from one point to another, s.
fn crossing(from: &BurnPoint, to: &BurnPoint, up: &Vector3<f32>) -> f32 {
    let way = to.position - from.position;
    let distance = way.norm().max(1e-4);
    let rise = way.dot(up) / distance;
    let slope = if rise > 0.0 {
        1.0 + (CLIMB - 1.0) * rise
    } else {
        1.0 + (1.0 - DESCENT) * rise
    };
    let gap = if distance > JOINED { GAP_COST } else { 1.0 };
    let uneven = 1.0 + UNEVEN * (2.0 * to.patch - 1.0);
    distance * gap * uneven / (to.tinder.creep() * slope)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fire::testing::post;

    fn time_to_take(from_y: f32) -> f32 {
        let from = Point3::new(0.0, from_y, 0.0);
        let arrivals = arrivals(&post(2.0), from, Vector3::y());
        arrivals.into_iter().fold(0.0, f32::max)
    }

    #[test]
    fn fire_climbs_faster_than_it_comes_down() {
        assert!(time_to_take(0.0) * 2.0 < time_to_take(2.0));
    }

    #[test]
    fn it_starts_at_the_nearest_point_and_reaches_every_one() {
        let points = post(2.0);
        let at = arrivals(&points, Point3::new(0.3, -1.0, 0.0), Vector3::y());
        assert!(at.iter().all(|t| t.is_finite()));
        assert!(at[0] < at[points.len() - 1]);
    }
}
