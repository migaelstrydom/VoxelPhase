//! A body on fire: when each of its burn points caught, and how it burns now.
//!
//! ```text
//!   ModelInstance ──▶ BurnPoints ──┐
//!   where it caught ───────────────┴▶ Burning ──┬─▶ TongueMesh   the flames
//!                                     (clock)   └─▶ BurnMap      the charring
//! ```
//!
//! For now a fire takes a body by creeping over it from where it caught, at
//! a speed set by what burns; it does not pass to another body.

use nalgebra::{Isometry3, Point3, Vector3};
use specs::{Component, DenseVecStorage};

use crate::utils::math::smoothstep;

use super::burn_map::{BurnCell, BurnMap};
use super::burn_points::{BurnPoint, BurnPoints};
use super::components::FireSeat;
use super::draught::Draught;
use super::tinder::Tinder;

/// How near the blast's closest point others catch at once with it, m.
const CAUGHT_TOGETHER: f32 = 0.35;
/// How long those take to have all caught, s.
const CATCHES_OVER: f32 = 1.4;
/// How much faster fire climbs than it creeps on the level, and how much
/// slower it goes down.
const CLIMB: f32 = 2.2;
const DESCENT: f32 = 0.5;
/// A gap fire crosses as if it were surface, m; past it, it goes slower.
const GAP: f32 = 0.5;
const GAP_COST: f32 = 4.0;
/// The unevenness of its creep, and of how long each point burns: a factor
/// this far either side of 1.
const UNEVEN: f32 = 0.35;

/// The share of its burning a point takes to flare up.
const FLARED: f32 = 0.07;
/// The shares between which a flame that has flared up falls to what its
/// tinder keeps of it.
const SETTLING: (f32, f32) = (0.14, 0.34);

/// The cosine of how far a body turns before its draught is worked out again.
const TURNED: f32 = 0.985;

/// A body's fire. Kept once it is out, since what burnt stays burnt.
#[derive(Component, Debug)]
#[storage(DenseVecStorage)]
pub struct Burning {
    points: Vec<BurnPoint>,
    /// Where its body last stood.
    stood: Isometry3<f32>,
    /// When each point catches, on the fire's own clock, s.
    lit_at: Vec<f32>,
    /// How long each burns, s. Without end, for a tended fire.
    burns_for: Vec<f32>,
    /// How long the fire has burned, s.
    clock: f32,
    /// Where the air it draws in carries each point's flame.
    draughts: Vec<Draught>,
    /// Which way was up, in the body's frame, when `draughts` was worked out.
    drawn_up: Vector3<f32>,
    /// How the surface between the points is charred: `None` for a fire that
    /// only sits on what it burns on.
    map: Option<BurnMap>,
}

impl Burning {
    /// A fire that caught at `from` and will creep over `look`; `up` is the
    /// world's, both in the body's frame.
    pub fn caught(look: BurnPoints, from: Point3<f32>, up: Vector3<f32>) -> Self {
        let BurnPoints { points } = look;
        let uneven = |patch: f32| 1.0 + UNEVEN * (2.0 * patch - 1.0);
        Self {
            stood: Isometry3::identity(),
            lit_at: arrivals(&points, from, up),
            burns_for: points
                .iter()
                .map(|p| p.tinder.burns_for() * uneven(1.0 - p.patch))
                .collect(),
            map: Some(BurnMap::over(&points, margin(&points))),
            draughts: Draught::over(&points, &up),
            drawn_up: up,
            points,
            clock: 0.0,
        }
    }

    /// A fire kept fed in `seat`, all of it alight at once and for good.
    pub fn tended(seat: &FireSeat) -> Self {
        let BurnPoints { points } = BurnPoints::bed(seat);
        Self {
            stood: Isometry3::identity(),
            lit_at: vec![0.0; points.len()],
            burns_for: vec![f32::INFINITY; points.len()],
            draughts: Draught::over(&points, &Vector3::y()),
            drawn_up: Vector3::y(),
            points,
            clock: 0.0,
            map: None,
        }
    }

    /// The fire on what `self`'s body has become: on `look`, standing at
    /// `pose`, be it a piece broken off it or what the piece left. Each
    /// point burns on as the nearest of its kind did.
    pub fn carried_to(&self, look: BurnPoints, pose: &Isometry3<f32>) -> Self {
        let BurnPoints { points } = look;
        let was = self.stood.inverse() * pose;
        let (lit_at, burns_for) = points
            .iter()
            .filter_map(|point| {
                let at = was * point.position;
                let (nearest, _) = (0..self.points.len())
                    .map(|i| {
                        let of = &self.points[i];
                        let kin = if of.tinder == point.tinder { 1.0 } else { 9.0 };
                        (i, kin * (of.position - at).norm_squared())
                    })
                    .min_by(|a, b| a.1.total_cmp(&b.1))?;
                Some((self.lit_at[nearest], self.burns_for[nearest]))
            })
            .unzip();
        Self {
            stood: *pose,
            lit_at,
            burns_for,
            clock: self.clock,
            draughts: Draught::over(&points, &up_in(pose)),
            drawn_up: up_in(pose),
            map: Some(BurnMap::over(&points, margin(&points))),
            points,
        }
    }

    /// Burn for `dt`, the body standing at `pose`.
    pub fn advance(&mut self, dt: f32, pose: Isometry3<f32>) {
        self.clock += dt;
        self.stood = pose;
        let up = up_in(&pose);
        if up.dot(&self.drawn_up) < TURNED {
            self.draughts = Draught::over(&self.points, &up);
            self.drawn_up = up;
        }
    }

    /// How long it has burned, s.
    pub fn clock(&self) -> f32 {
        self.clock
    }

    /// Whether it is tended: kept fed, and charring nothing.
    pub fn is_tended(&self) -> bool {
        self.map.is_none()
    }

    /// The share of its leaves not yet burnt away: 1 for a body with none.
    pub fn leaves_left(&self) -> f32 {
        let (_, gone) = Tinder::Leaves.sinks();
        let leaves = (0..self.points.len()).filter(|&i| self.points[i].tinder == Tinder::Leaves);
        let (had, left) = leaves.fold((0, 0), |(had, left), i| {
            (had + 1, left + usize::from(self.age(i) < gone))
        });
        if had == 0 {
            1.0
        } else {
            left as f32 / had as f32
        }
    }

    /// Whether leaves are all it has to burn: once bared, nothing is left.
    pub fn is_all_leaves(&self) -> bool {
        !self.points.is_empty() && self.points.iter().all(|p| p.tinder == Tinder::Leaves)
    }

    /// How strongly it burns as a whole, from 0 for none of it alight to 1
    /// for all of it ablaze.
    pub fn strength(&self) -> f32 {
        let heat: f32 = self.flames().map(|(_, heat)| heat).sum();
        heat / self.points.len().max(1) as f32
    }

    /// Whether the last of it has burnt out.
    pub fn is_out(&self) -> bool {
        (0..self.points.len()).all(|i| self.age(i) >= 1.0)
    }

    /// Every point it burns at, alight or not.
    pub fn points(&self) -> &[BurnPoint] {
        &self.points
    }

    /// Each point alight, with how hot it burns, in 0..1.
    pub fn flames(&self) -> impl Iterator<Item = (&BurnPoint, f32)> {
        self.drawn_flames().map(|(point, _, heat)| (point, heat))
    }

    /// The same, with where the draught carries each one's flame.
    pub fn drawn_flames(&self) -> impl Iterator<Item = (&BurnPoint, &Draught, f32)> {
        self.points
            .iter()
            .zip(&self.draughts)
            .enumerate()
            .map(|(i, (point, draught))| (point, draught, self.heat(i)))
            .filter(|(_, _, heat)| *heat > 0.0)
    }

    /// The charring of its surface as it stands, over the box it is mapped
    /// on.
    pub fn charring(&self) -> Option<(&BurnMap, Vec<BurnCell>)> {
        let map = self.map.as_ref()?;
        let points: Vec<BurnCell> = (0..self.points.len())
            .map(|i| BurnCell {
                age: self.age(i),
                heat: self.heat(i),
            })
            .collect();
        let cells = map.cells(&points);
        Some((map, cells))
    }

    /// How far through its burning a point is: 0 as it catches, 1 burnt
    /// out, below 0 before.
    fn age(&self, i: usize) -> f32 {
        let since = self.clock - self.lit_at[i];
        if since >= 0.0 && self.burns_for[i].is_infinite() {
            return (since * 0.1).min(FLARED);
        }
        since / self.burns_for[i]
    }

    fn heat(&self, i: usize) -> f32 {
        let age = self.age(i);
        if age <= 0.0 || age >= 1.0 {
            return 0.0;
        }
        let flaring = (age / FLARED).min(1.0);
        if self.is_tended() {
            return flaring;
        }
        let point = &self.points[i];
        let (sinks, gone) = point.tinder.sinks();
        let sinking = ((gone - age) / (gone - sinks)).clamp(0.0, 1.0);
        let settled = smoothstep(SETTLING.0, SETTLING.1, age);
        let kept = 1.0 + (point.tinder.keeps(point.patch) - 1.0) * settled;
        flaring * sinking * kept
    }
}

/// The world's up, in the frame of a body standing at `pose`.
fn up_in(pose: &Isometry3<f32>) -> Vector3<f32> {
    pose.inverse() * Vector3::y()
}

/// How far past the outermost of `points` their surface may reach, m.
fn margin(points: &[BurnPoint]) -> f32 {
    points.iter().map(|p| p.spacing).fold(0.0, f32::max)
}

/// When fire that starts at `from` reaches each of `points`, s, by the
/// quickest way over them.
fn arrivals(points: &[BurnPoint], from: Point3<f32>, up: Vector3<f32>) -> Vec<f32> {
    let nearest = points
        .iter()
        .map(|p| (p.position - from).norm())
        .fold(f32::MAX, f32::min);
    let mut at: Vec<f32> = points
        .iter()
        .map(|p| {
            let beyond = (p.position - from).norm() - nearest;
            if beyond <= CAUGHT_TOGETHER {
                CATCHES_OVER * (0.6 * beyond / CAUGHT_TOGETHER + 0.4 * p.patch)
            } else {
                f32::INFINITY
            }
        })
        .collect();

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
    let gap = if distance > GAP { GAP_COST } else { 1.0 };
    let uneven = 1.0 + UNEVEN * (2.0 * to.patch - 1.0);
    distance * gap * uneven / (to.tinder.creep() * slope)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A post `height` tall, its points 0.1 m apart.
    fn post(height: f32) -> BurnPoints {
        let count = (height / 0.1) as usize;
        BurnPoints {
            points: (0..=count)
                .map(|i| BurnPoint {
                    position: Point3::new(0.0, i as f32 * 0.1, 0.0),
                    normal: Vector3::x(),
                    tinder: Tinder::Wood,
                    spacing: 0.1,
                    seed: 0.2,
                    patch: 0.2,
                })
                .collect(),
        }
    }

    fn time_to_take(from_y: f32) -> f32 {
        let fire = Burning::caught(post(2.0), Point3::new(0.0, from_y, 0.0), Vector3::y());
        fire.lit_at.iter().copied().fold(0.0, f32::max)
    }

    #[test]
    fn fire_climbs_faster_than_it_comes_down() {
        assert!(time_to_take(0.0) * 2.0 < time_to_take(2.0));
    }

    #[test]
    fn a_fire_takes_its_body_bit_by_bit_and_burns_out() {
        let mut fire = Burning::caught(post(2.0), Point3::origin(), Vector3::y());
        fire.advance(1.0, Isometry3::identity());
        let alight = fire.flames().count();
        assert!(alight > 0 && alight < fire.points.len());
        fire.advance(200.0, Isometry3::identity());
        assert!(fire.is_out());
        assert_eq!(fire.flames().count(), 0);
    }

    /// The top half of a post broken off, its middle now its origin, burns
    /// on as that half of the post did.
    #[test]
    fn a_piece_broken_off_keeps_its_share_of_the_fire() {
        let mut fire = Burning::caught(post(2.0), Point3::origin(), Vector3::y());
        fire.advance(3.0, Isometry3::translation(5.0, 0.0, 0.0));
        let mut half = post(1.0);
        for point in &mut half.points {
            point.position.y -= 0.5;
        }
        let piece = fire.carried_to(half, &Isometry3::translation(5.0, 1.5, 0.0));
        assert_eq!(piece.lit_at[..], fire.lit_at[10..]);
        assert_eq!(piece.clock, fire.clock);
    }

    #[test]
    fn a_tended_fire_never_goes_out() {
        let seat = FireSeat {
            base: Vector3::zeros(),
            size: Vector3::new(0.5, 0.8, 0.5),
        };
        let mut fire = Burning::tended(&seat);
        fire.advance(1.0e6, Isometry3::identity());
        assert!(!fire.is_out());
        assert_eq!(fire.flames().count(), fire.points.len());
    }
}
