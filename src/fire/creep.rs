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
/// The widest gap it crosses in a body some of which is wet, m: what is farther
/// off than that from any of it that burns is cut off.
pub const JUMPS_WET: f32 = 1.0;
/// How uneven its creep is: a factor this far either side of 1.
const UNEVEN: f32 = 0.35;

/// When fire reaches each of `points`, s, given when it `started` at each:
/// infinity where it did not start, and in what comes back, where it never
/// comes. It goes only by those that are `open` to it, and over no gap wider
/// than it `jumps`, m. `up` is the world's, in the body's frame.
pub fn arrivals(
    points: &[BurnPoint],
    started: Vec<f32>,
    open: impl Fn(usize) -> bool,
    jumps: f32,
    up: Vector3<f32>,
) -> Vec<f32> {
    let mut at = started;
    let mut settled = vec![false; points.len()];
    while let Some(here) = (0..points.len())
        .filter(|&i| !settled[i] && at[i].is_finite())
        .min_by(|&a, &b| at[a].total_cmp(&at[b]))
    {
        settled[here] = true;
        for next in 0..points.len() {
            let off = (points[next].position - points[here].position).norm();
            if !settled[next] && open(next) && off <= jumps {
                let took = crossing(&points[here], &points[next], &up);
                at[next] = at[next].min(at[here] + took);
            }
        }
    }
    at
}

/// When each of `points` near `from`, where a fire starts, catches, s from the
/// first of them that does: of those `open` to it. The rest, never.
pub fn first_caught(
    points: &[BurnPoint],
    from: Point3<f32>,
    open: impl Fn(usize) -> bool,
) -> Vec<f32> {
    let off = |i: usize| (points[i].position - from).norm();
    let open = |i: &usize| open(*i);
    let all = 0..points.len();
    let nearest = all.clone().filter(open).map(off).fold(f32::MAX, f32::min);
    let mut at = vec![f32::INFINITY; points.len()];
    for i in all.filter(open) {
        let beyond = (off(i) - nearest) / CAUGHT_TOGETHER;
        if beyond <= 1.0 {
            let later = LATER_BY_DISTANCE * beyond + (1.0 - LATER_BY_DISTANCE) * points[i].patch;
            at[i] = CATCHES_OVER * later;
        }
    }
    let first = at.iter().copied().fold(f32::INFINITY, f32::min);
    if first.is_finite() {
        at.iter_mut().for_each(|at| *at -= first);
    }
    at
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

    fn from_end(from_y: f32, open: impl Fn(usize) -> bool) -> Vec<f32> {
        let points = post(2.0);
        let started = first_caught(&points, Point3::new(0.3, from_y, 0.0), &open);
        arrivals(&points, started, open, JUMPS_WET, Vector3::y())
    }

    #[test]
    fn fire_climbs_faster_than_it_comes_down() {
        let time_to_take = |from_y| from_end(from_y, |_| true).into_iter().fold(0.0, f32::max);
        assert!(time_to_take(0.0) * 2.0 < time_to_take(2.0));
    }

    #[test]
    fn it_starts_at_the_nearest_point_and_reaches_every_one() {
        let at = from_end(-1.0, |_| true);
        assert_eq!(at[0], 0.0);
        assert!(at.iter().all(|t| t.is_finite()));
        assert!(at[at.len() - 1] > at[1]);
    }

    /// Its points are 0.1 m apart, from the foot up.
    #[test]
    fn what_cannot_burn_slows_it_if_narrow_and_stops_it_if_wide() {
        let top = |shut: std::ops::Range<usize>| from_end(0.0, |i| !shut.contains(&i))[20];
        let (whole, narrow, wide) = (top(0..0), top(5..12), top(5..16));
        assert!(whole < narrow && narrow.is_finite());
        assert!(wide.is_infinite());
    }
}
