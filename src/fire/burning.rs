//! A body on fire: when each of its burn points caught, how it burns now, and
//! how much of it is left.
//!
//! ```text
//!   burn_points ─────┐                     ┌─▶ TongueMesh   the flames
//!                    ├─▶ Burning ──────────┼─▶ BurnMap      the charring
//!   creep::arrivals ─┘   (one Burn for     └─▶ burnt_at     what it holds by,
//!   where it caught       each point)                       burnt through
//! ```
//!
//! A fire takes its body by creeping over it from where it caught. When the
//! last of it has burnt out the body crumbles, and is spent.

use nalgebra::{Isometry3, Point3, Translation3, Vector3};
use specs::{Component, DenseVecStorage};

use crate::utils::math::smoothstep;

use super::burn_map::{BurnCell, BurnMap};
use super::burn_points::{self, BurnPoint};
use super::components::FireSeat;
use super::creep;
use super::draught::Draught;
use super::tinder::Tinder;

/// How uneven the time each point burns is: a factor this far either side of
/// 1.
const UNEVEN: f32 = 0.35;
/// The share of its burning a point takes to flare up.
const FLARED: f32 = 0.07;
/// The shares between which a flame that has flared up falls to what its
/// tinder keeps of it.
const SETTLING: (f32, f32) = (0.14, 0.34);
/// How long a tended fire takes to flare up, s.
const TENDED_FLARES_IN: f32 = 0.7;

/// How long what has burnt out takes to crumble away, s.
const CRUMBLES_IN: f32 = 1.2;
/// The age the surface shader is shown of what has crumbled away
/// (`WOOD_CRUMBLED` in `shader/burn.glsl`): past 1, the age of what has only
/// burnt out.
const CRUMBLED_AGE: f32 = 1.5;
/// How often its charring is worked out again, s: a surface chars slowly.
const CHARS_EVERY: f32 = 0.05;

/// How many of the nearest points say how burnt a place is.
const NEAREST: usize = 4;
/// The cosine of how far a body turns before its draught is worked out again.
const TURNED: f32 = 0.985;
/// How much farther than one of its own kind a point of the other tinder
/// counts as, squared, when a piece asks what burnt where it is.
const UNLIKE: f32 = 9.0;

/// A body's fire.
#[derive(Component, Debug)]
#[storage(DenseVecStorage)]
pub struct Burning {
    points: Vec<BurnPoint>,
    /// How each of `points` burns.
    burns: Vec<Burn>,
    /// Where the air it draws in carries each point's flame.
    draughts: Vec<Draught>,
    /// Which way was up, in the body's frame, when `draughts` was worked out.
    drawn_up: Vector3<f32>,
    /// Where its body last stood.
    stood: Isometry3<f32>,
    /// How long the fire has burned, s.
    clock: f32,
    /// A number in 0..1 of its own, which its pieces keep.
    seed: f32,
    upkeep: Upkeep,
}

/// When one point burns, on its fire's own clock.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Burn {
    /// When it catches, s.
    lit_at: f32,
    /// How long it then burns, s.
    burns_for: f32,
}

impl Burn {
    /// How far through its burning it is: 0 as it catches, 1 burnt out, below
    /// 0 before.
    fn age(&self, clock: f32) -> f32 {
        (clock - self.lit_at) / self.burns_for
    }
}

/// What a fire lives on.
#[derive(Debug)]
enum Upkeep {
    /// Fed from outside: it chars nothing, and never burns out.
    Tended,
    /// The body it is on.
    Consuming {
        charring: Charring,
        /// When the last of the body had burnt out, on the fire's clock, s.
        out_at: Option<f32>,
    },
}

/// How a burning body's surface is charred.
#[derive(Debug)]
struct Charring {
    map: BurnMap,
    /// The state of each of the map's cells at `as_of`, on the fire's clock.
    cells: Vec<BurnCell>,
    as_of: f32,
}

impl Burning {
    /// A fire that caught at `from` and will creep over `points`; `up` is the
    /// world's, both in the body's frame.
    pub fn caught(points: Vec<BurnPoint>, from: Point3<f32>, up: Vector3<f32>) -> Self {
        let burns = creep::arrivals(&points, from, up)
            .into_iter()
            .zip(&points)
            .map(|(lit_at, point)| {
                let uneven = 1.0 + UNEVEN * (1.0 - 2.0 * point.patch);
                Burn {
                    lit_at,
                    burns_for: point.tinder.burns_for() * uneven,
                }
            })
            .collect();
        let seed = burn_points::seed_of([from.x, from.y, from.z].map(|c| (c * 1000.0) as i32));
        Self::consuming(points, burns, Isometry3::identity(), up, 0.0, seed)
    }

    /// A fire kept fed in `seat`, all of it alight at once and for good.
    pub fn tended(seat: &FireSeat) -> Self {
        let points = burn_points::over_bed(seat);
        let burn = Burn {
            lit_at: 0.0,
            burns_for: f32::INFINITY,
        };
        Self {
            burns: vec![burn; points.len()],
            draughts: Draught::over(&points, &Vector3::y()),
            drawn_up: Vector3::y(),
            points,
            stood: Isometry3::identity(),
            clock: 0.0,
            seed: 0.0,
            upkeep: Upkeep::Tended,
        }
    }

    /// The fire on what its body has become: on `points`, standing at `pose`,
    /// be it a piece broken off it or what the piece left. Each point burns on
    /// as the nearest of its kind did.
    pub fn carried_to(&self, points: Vec<BurnPoint>, pose: &Isometry3<f32>) -> Self {
        let was = self.stood.inverse() * pose;
        let burns = points
            .iter()
            .filter_map(|point| self.burn_nearest(was * point.position, point.tinder))
            .collect();
        Self::consuming(points, burns, *pose, up_in(pose), self.clock, self.seed)
    }

    fn consuming(
        points: Vec<BurnPoint>,
        burns: Vec<Burn>,
        stood: Isometry3<f32>,
        up: Vector3<f32>,
        clock: f32,
        seed: f32,
    ) -> Self {
        let map = BurnMap::over(&points);
        let mut fire = Self {
            burns,
            draughts: Draught::over(&points, &up),
            drawn_up: up,
            stood,
            clock,
            seed,
            upkeep: Upkeep::Consuming {
                charring: Charring {
                    map,
                    cells: Vec::new(),
                    as_of: f32::NEG_INFINITY,
                },
                out_at: None,
            },
            points,
        };
        fire.update_charring();
        fire
    }

    fn burn_nearest(&self, at: Point3<f32>, tinder: Tinder) -> Option<Burn> {
        let off = |point: &BurnPoint| {
            let kin = if point.tinder == tinder { 1.0 } else { UNLIKE };
            kin * (point.position - at).norm_squared()
        };
        self.points
            .iter()
            .zip(&self.burns)
            .min_by(|(a, _), (b, _)| off(a).total_cmp(&off(b)))
            .map(|(_, burn)| *burn)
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
        let (clock, burnt_out) = (self.clock, self.is_burnt_out());
        if let Upkeep::Consuming { out_at, .. } = &mut self.upkeep {
            if burnt_out {
                out_at.get_or_insert(clock);
            }
        }
        self.update_charring();
    }

    /// Works the charring out again, if it is due.
    fn update_charring(&mut self) {
        let (clock, crumbled) = (self.clock, self.crumbled());
        let due = |charring: &Charring| crumbled > 0.0 || clock - charring.as_of >= CHARS_EVERY;
        if !matches!(&self.upkeep, Upkeep::Consuming { charring, .. } if due(charring)) {
            return;
        }
        let states: Vec<BurnCell> = (0..self.points.len())
            .map(|i| BurnCell {
                age: self.age(i).min(1.0) + (CRUMBLED_AGE - 1.0) * crumbled,
                heat: self.heat(i),
            })
            .collect();
        if let Upkeep::Consuming { charring, .. } = &mut self.upkeep {
            charring.cells = charring.map.cells(&states);
            charring.as_of = clock;
        }
    }

    /// Keeps the fire where it is when its body's origin has gone by `moved`,
    /// in the body's own frame.
    pub fn follow_origin(&mut self, moved: Vector3<f32>) {
        for point in &mut self.points {
            point.position -= moved;
        }
        if let Upkeep::Consuming { charring, .. } = &mut self.upkeep {
            charring.map.follow_origin(moved);
        }
        self.stood *= Translation3::from(moved);
    }

    /// How long it has burned, s.
    pub fn clock(&self) -> f32 {
        self.clock
    }

    /// A number in 0..1 of its own, by which it looks like no fire beside it.
    pub fn seed(&self) -> f32 {
        self.seed
    }

    /// Whether it is tended: kept fed, and charring nothing.
    pub fn is_tended(&self) -> bool {
        matches!(self.upkeep, Upkeep::Tended)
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

    /// How strongly it burns as a whole, from 0 for none of it alight to 1
    /// for all of it ablaze.
    pub fn strength(&self) -> f32 {
        let heat: f32 = self.flames().map(|(_, heat)| heat).sum();
        heat / self.points.len().max(1) as f32
    }

    /// How much surface it has to burn, about, m²: what is alight, what is not
    /// yet, and what has burnt out.
    pub fn surface(&self) -> f32 {
        self.points.iter().map(|point| point.spacing.powi(2)).sum()
    }

    /// The charring of its surface, over the box it is mapped on: none for a
    /// tended fire.
    pub fn charring(&self) -> Option<(&BurnMap, &[BurnCell])> {
        match &self.upkeep {
            Upkeep::Tended => None,
            Upkeep::Consuming { charring, .. } => Some((&charring.map, &charring.cells)),
        }
    }

    /// The share of its leaves not yet burnt away: 1 for a body with none.
    pub fn leaves_left(&self) -> f32 {
        let (_, gone) = Tinder::Leaves.sinks();
        let (mut had, mut left) = (0, 0);
        for i in self.of(Tinder::Leaves) {
            had += 1;
            left += usize::from(self.age(i) < gone);
        }
        if had == 0 {
            1.0
        } else {
            left as f32 / had as f32
        }
    }

    /// How far through its burning its wood is as a whole: 0 before any of it
    /// has caught, 1 when all has burnt out, and 0 for a body with none.
    pub fn burnt(&self) -> f32 {
        let (mut had, mut burnt) = (0, 0.0);
        for i in self.of(Tinder::Wood) {
            had += 1;
            burnt += self.burnt_share(i);
        }
        burnt / had.max(1) as f32
    }

    /// How far through its burning the wood about `at` is, in the body's
    /// frame: 0 if it has none.
    pub fn burnt_at(&self, at: Point3<f32>) -> f32 {
        let mut near: Vec<(f32, f32)> = self
            .of(Tinder::Wood)
            .map(|i| {
                let off = (self.points[i].position - at).norm_squared();
                (off, self.burnt_share(i))
            })
            .collect();
        if near.len() > NEAREST {
            near.select_nth_unstable_by(NEAREST - 1, |a, b| a.0.total_cmp(&b.0));
            near.truncate(NEAREST);
        }
        near.iter().map(|(_, burnt)| burnt).sum::<f32>() / near.len().max(1) as f32
    }

    /// Where its wood is most burnt, in the body's frame.
    pub fn most_burnt(&self) -> Option<Point3<f32>> {
        self.of(Tinder::Wood)
            .max_by(|&a, &b| self.age(a).total_cmp(&self.age(b)))
            .map(|i| self.points[i].position)
    }

    /// Whether nothing of its body is left: its leaves burnt away, or its wood
    /// burnt out and crumbled.
    pub fn is_spent(&self) -> bool {
        self.is_burnt_out() && (self.of(Tinder::Wood).next().is_none() || self.crumbled() >= 1.0)
    }

    /// How far what has burnt out has crumbled away: 0 while any of it burns,
    /// 1 when it is gone.
    pub fn crumbled(&self) -> f32 {
        match self.upkeep {
            Upkeep::Consuming {
                out_at: Some(out_at),
                ..
            } => ((self.clock - out_at) / CRUMBLES_IN).min(1.0),
            _ => 0.0,
        }
    }

    /// Whether the last of it has burnt out.
    fn is_burnt_out(&self) -> bool {
        !self.is_tended() && (0..self.points.len()).all(|i| self.age(i) >= 1.0)
    }

    /// Its points of `tinder`, by index.
    fn of(&self, tinder: Tinder) -> impl Iterator<Item = usize> + '_ {
        (0..self.points.len()).filter(move |&i| self.points[i].tinder == tinder)
    }

    fn age(&self, i: usize) -> f32 {
        self.burns[i].age(self.clock)
    }

    fn burnt_share(&self, i: usize) -> f32 {
        self.age(i).clamp(0.0, 1.0)
    }

    fn heat(&self, i: usize) -> f32 {
        if self.is_tended() {
            return (self.clock / TENDED_FLARES_IN).min(1.0);
        }
        let age = self.age(i);
        if age <= 0.0 || age >= 1.0 {
            return 0.0;
        }
        let point = &self.points[i];
        let (sinks, gone) = point.tinder.sinks();
        let flaring = (age / FLARED).min(1.0);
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fire::testing::post;

    fn burning_post() -> Burning {
        Burning::caught(post(2.0), Point3::origin(), Vector3::y())
    }

    #[test]
    fn a_fire_takes_its_body_bit_by_bit_and_burns_out() {
        let mut fire = burning_post();
        fire.advance(1.0, Isometry3::identity());
        let alight = fire.flames().count();
        assert!(alight > 0 && alight < fire.points.len());
        fire.advance(200.0, Isometry3::identity());
        assert!(fire.is_burnt_out());
        assert_eq!(fire.flames().count(), 0);
    }

    #[test]
    fn what_has_burnt_out_crumbles_before_it_is_spent() {
        let mut fire = burning_post();
        fire.advance(200.0, Isometry3::identity());
        assert!(!fire.is_spent());
        fire.advance(0.5 * CRUMBLES_IN, Isometry3::identity());
        assert!(fire.crumbled() > 0.4 && !fire.is_spent());
        fire.advance(0.6 * CRUMBLES_IN, Isometry3::identity());
        assert!(fire.is_spent());
    }

    /// Lit at its foot, it burns through there first.
    #[test]
    fn a_place_is_as_burnt_as_the_wood_about_it() {
        let mut fire = burning_post();
        assert_eq!(fire.burnt_at(Point3::origin()), 0.0);
        fire.advance(12.0, Isometry3::identity());
        let (foot, top) = (Point3::origin(), Point3::new(0.0, 2.0, 0.0));
        assert!(fire.burnt_at(foot) > fire.burnt_at(top) + 0.05);
        assert!(fire.burnt() > fire.burnt_at(top) && fire.burnt() < fire.burnt_at(foot));
        assert!(fire.most_burnt().unwrap().y < 1.0);
    }

    /// The top half of a post broken off, its middle now its origin, burns
    /// on as that half of the post did.
    #[test]
    fn a_piece_broken_off_keeps_its_share_of_the_fire() {
        let mut fire = burning_post();
        fire.advance(3.0, Isometry3::translation(5.0, 0.0, 0.0));
        let mut half = post(1.0);
        for point in &mut half {
            point.position.y -= 0.5;
        }
        let piece = fire.carried_to(half, &Isometry3::translation(5.0, 1.5, 0.0));
        assert_eq!(piece.burns[..], fire.burns[10..]);
        assert_eq!(piece.clock, fire.clock);
    }

    #[test]
    fn a_fire_stays_put_when_its_bodys_origin_moves() {
        let mut fire = burning_post();
        fire.advance(3.0, Isometry3::translation(5.0, 0.0, 0.0));
        let in_world = |fire: &Burning| fire.stood * fire.points[7].position;
        let was = in_world(&fire);
        fire.follow_origin(Vector3::new(0.0, 0.8, 0.1));
        assert!((in_world(&fire) - was).norm() < 1e-5);
    }

    #[test]
    fn a_tended_fire_never_goes_out() {
        let seat = FireSeat {
            base: Vector3::zeros(),
            size: Vector3::new(0.5, 0.8, 0.5),
        };
        let mut fire = Burning::tended(&seat);
        fire.advance(1.0e6, Isometry3::identity());
        assert!(!fire.is_spent());
        assert_eq!(fire.flames().count(), fire.points.len());
    }

    /// Blocks alike that one blast lights would burn in step otherwise, and a
    /// piece that took another seed would change as it broke off.
    #[test]
    fn fires_lit_from_elsewhere_look_apart_and_pieces_look_like_their_whole() {
        let lit_from = |x: f32| Burning::caught(post(1.0), Point3::new(x, 0.0, 0.0), Vector3::y());
        let (one, other) = (lit_from(1.0), lit_from(1.85));
        assert!((one.seed() - other.seed()).abs() > 1e-3);
        let piece = one.carried_to(post(0.5), &Isometry3::identity());
        assert_eq!(piece.seed(), one.seed());
    }
}
