//! A body on fire: how far each of its burn points is through its burning, and
//! how much of the body is left.
//!
//! ```text
//!   creep, where it was lit ─▶ when each point is reached ─┐
//!                                                          ▼      ┌─▶ heat   what its flames light,
//!   Kindling, its points and their warmth ─────────────▶ Burning ─┤          and how they look
//!        ▲                                                        └─▶ age    what has burnt through,
//!        └─ water puts points out, flames dry and warm them                  and how it is charred
//! ```
//!
//! A fire takes its body by creeping over what is dry of it from where it
//! caught. Water puts it out point by point, and the fire then finds its way
//! over what is left to it. When the last of it has burnt out the body
//! crumbles, and is spent; what has gone out before that stays charred, and can
//! be lit again. How all that is drawn is [`FireLook`](super::FireLook)'s,
//! which only reads this.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Translation3, Vector3};
use specs::{Component, DenseVecStorage};

use crate::utils::math::smoothstep;

use super::burn_points::{self, BurnPoint};
use super::components::FireSeat;
use super::creep;
use super::flames::Flame;
use super::kindling::{Held, Kindling};
use super::tinder::Tinder;
use super::warmth::Warmth;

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

/// How many of the nearest points say how burnt a place is.
const NEAREST: usize = 4;
/// How much farther than one of its own kind a point of the other tinder
/// counts as, squared, when a piece asks what burnt where it is.
const UNLIKE: f32 = 9.0;

/// A body's fire, or what it has left of a body that it has gone out on.
#[derive(Component, Debug)]
#[storage(DenseVecStorage)]
pub struct Burning {
    /// Where it burns, and how warm each place is.
    kindling: Kindling,
    /// How each of its points burns.
    burns: Vec<Burn>,
    /// Where its body last stood.
    stood: Isometry3<f32>,
    /// How long ago the body was first lit, s.
    clock: f32,
    /// When any of it last burnt or went out, on the clock, s.
    changed_at: f32,
    /// A number in 0..1 of its own, which its pieces keep.
    seed: f32,
    upkeep: Upkeep,
}

/// How one point burns.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Burn {
    /// How far through its burning it has come: 0 as it catches, 1 burnt out,
    /// below 0 the nearer to catching it has been. It stands still while the
    /// point is out.
    age: f32,
    /// How long all its burning takes, s.
    burns_for: f32,
    /// When the fire last reached it, or when it will, on the fire's clock, s:
    /// infinity while nothing that burns leads to it.
    reached_at: f32,
}

impl Burn {
    fn is_burnt_out(&self) -> bool {
        self.age >= 1.0
    }

    fn is_alight(&self, clock: f32) -> bool {
        self.reached_at <= clock && !self.is_burnt_out()
    }

    /// Whether the fire is on its way to it.
    fn is_due(&self, clock: f32) -> bool {
        self.reached_at > clock && self.reached_at.is_finite() && !self.is_burnt_out()
    }

    /// Whether it could burn, and the fire neither has it nor is coming.
    fn is_left(&self) -> bool {
        self.reached_at.is_infinite() && !self.is_burnt_out()
    }

    /// Goes from `clock` to `now`.
    fn advance(&mut self, clock: f32, now: f32) {
        if self.is_alight(now) {
            let burnt = (now - self.reached_at.max(clock)) / self.burns_for;
            self.age = (self.age.max(0.0) + burnt).min(1.0);
        } else if self.is_due(now) {
            self.age = self.age.max((now - self.reached_at) / self.burns_for);
        }
    }
}

/// What a fire lives on.
#[derive(Debug)]
enum Upkeep {
    /// Fed from outside, in its seat: it chars nothing, and never burns out.
    Tended(FireSeat),
    /// The body it is on.
    Consuming {
        /// When the last of the body had burnt out, on the fire's clock, s.
        out_at: Option<f32>,
    },
}

impl Burning {
    /// A fire on `kindling`, its body standing at `pose`, that caught from
    /// `from`, a place in the world. Gives the kindling back if nothing of it
    /// is dry.
    pub fn caught(
        kindling: Kindling,
        from: Point3<f32>,
        pose: &Isometry3<f32>,
    ) -> Result<Self, Kindling> {
        let burns = kindling
            .points()
            .iter()
            .map(|point| Burn {
                age: f32::NEG_INFINITY,
                burns_for: point.tinder.burns_for() * (1.0 + UNEVEN * (1.0 - 2.0 * point.patch)),
                reached_at: f32::INFINITY,
            })
            .collect();
        let in_body = pose.inverse() * from;
        let mut fire = Self {
            kindling,
            burns,
            stood: *pose,
            clock: 0.0,
            changed_at: 0.0,
            seed: burn_points::seed_of(
                [in_body.x, in_body.y, in_body.z].map(|c| (c * 1000.0) as i32),
            ),
            upkeep: Upkeep::Consuming { out_at: None },
        };
        fire.light(from);
        if fire.is_going() {
            Ok(fire)
        } else {
            Err(fire.kindling)
        }
    }

    /// A fire kept fed in `seat`, all of it alight at once and for good.
    pub fn tended(seat: &FireSeat) -> Self {
        let kindling = Kindling::new(burn_points::over_bed(seat));
        let burn = Burn {
            age: 0.0,
            burns_for: f32::INFINITY,
            reached_at: 0.0,
        };
        Self {
            burns: vec![burn; kindling.points().len()],
            kindling,
            stood: Isometry3::identity(),
            clock: 0.0,
            changed_at: 0.0,
            seed: 0.0,
            upkeep: Upkeep::Tended(*seat),
        }
    }

    /// The fire on what its body has become: on `points`, standing at `pose`,
    /// be it a piece broken off it or what the piece left. Each point burns on
    /// as the nearest of its kind did.
    pub fn carried_to(&self, points: Vec<BurnPoint>, pose: &Isometry3<f32>) -> Self {
        let was = self.stood.inverse() * pose;
        let from: Vec<usize> = points
            .iter()
            .filter_map(|point| self.nearest(was * point.position, point.tinder))
            .collect();
        Self {
            burns: from.iter().map(|&i| self.burns[i]).collect(),
            kindling: Kindling::part_of(&self.kindling, points, &from),
            stood: *pose,
            clock: self.clock,
            changed_at: self.clock,
            seed: self.seed,
            upkeep: Upkeep::Consuming { out_at: None },
        }
    }

    /// The point nearest `at`, one of `tinder` before any other.
    fn nearest(&self, at: Point3<f32>, tinder: Tinder) -> Option<usize> {
        let off = |point: &BurnPoint| {
            let kin = if point.tinder == tinder { 1.0 } else { UNLIKE };
            kin * (point.position - at).norm_squared()
        };
        let points = self.points().iter().enumerate();
        points
            .min_by(|(_, a), (_, b)| off(a).total_cmp(&off(b)))
            .map(|(i, _)| i)
    }

    /// Burn for `dt`, the body standing at `pose`.
    pub fn advance(&mut self, dt: f32, pose: Isometry3<f32>) {
        let was = self.clock;
        self.clock += dt;
        self.stood = pose;
        if self.is_tended() {
            return;
        }
        for (i, burn) in self.burns.iter_mut().enumerate() {
            let first_caught = burn.age < 0.0;
            burn.advance(was, self.clock);
            if burn.is_alight(self.clock) {
                // What had been out is cold, and takes its time to glow again.
                let tinder = self.kindling.points()[i].tinder;
                let warmth = self.kindling.warmth_mut(i);
                if first_caught {
                    *warmth = Warmth::ALIGHT;
                } else {
                    warmth.warm(dt, tinder);
                }
            }
        }
        if self.is_going() {
            self.changed_at = self.clock;
        }
        let (clock, burnt_out) = (self.clock, self.is_burnt_out());
        if let Upkeep::Consuming { out_at } = &mut self.upkeep {
            if burnt_out {
                out_at.get_or_insert(clock);
            }
        }
    }

    /// Sets it alight from `from`, a place in the world, where it is dry and
    /// has something left to burn. Nothing happens if it has no such place.
    pub fn light(&mut self, from: Point3<f32>) {
        let in_body = self.stood.inverse() * from;
        let clock = self.clock;
        let mut first = creep::first_caught(self.points(), in_body, |i| self.is_open(i));
        first.iter_mut().for_each(|at| *at += clock);
        self.find_way(first);
    }

    /// Holds what of it does not burn in `flames` for `dt`, be they its own or
    /// another body's: what is wet of it dries, and what has warmed enough
    /// catches.
    pub fn hold(&mut self, flames: &[Flame], dt: f32) -> Held {
        let burns = &self.burns;
        let held = self
            .kindling
            .hold(flames, &self.stood, dt, |i| burns[i].is_left());
        if let Some(from) = held.caught {
            self.light(from);
        } else if held.dried && self.is_going() {
            self.find_way_on();
        }
        held
    }

    /// Stands for `dt` in water that takes so much `warmth` a second from each
    /// place in the world. Where in the world it has put the fire out.
    pub fn douse(&mut self, dt: f32, warmth: impl Fn(&Point3<f32>) -> f32) -> Vec<Point3<f32>> {
        let (mut put_out, mut cut_off) = (Vec::new(), false);
        if self.is_tended() {
            return put_out;
        }
        for (i, burn) in self.burns.iter_mut().enumerate() {
            if burn.is_burnt_out() {
                continue;
            }
            let at = self.stood * self.kindling.points()[i].position;
            let taken = warmth(&at) * dt;
            if taken <= 0.0 {
                continue;
            }
            let left = self.kindling.warmth_mut(i);
            left.quench(taken);
            if burn.is_alight(self.clock) {
                if left.heat() > 0.0 {
                    continue;
                }
                put_out.push(at);
            } else if burn.is_left() {
                continue;
            }
            burn.reached_at = f32::INFINITY;
            cut_off = true;
        }
        if cut_off {
            self.find_way_on();
            self.changed_at = self.clock;
        }
        put_out
    }

    /// Works out afresh when the fire reaches what it has not, from what of it
    /// burns now and over what is dry.
    fn find_way_on(&mut self) {
        self.find_way(vec![f32::INFINITY; self.burns.len()]);
    }

    /// As [`find_way_on`](Self::find_way_on), with each point caught anew when
    /// `lit` has it, on the clock: infinity for most.
    fn find_way(&mut self, mut lit: Vec<f32>) {
        let clock = self.clock;
        for (at, burn) in lit.iter_mut().zip(&self.burns) {
            if burn.is_alight(clock) {
                *at = burn.reached_at;
            }
        }
        let up = self.stood.inverse() * Vector3::y();
        // In a body that is dry, it gets everywhere in time.
        let wet = |i: usize| self.burns[i].is_left() && self.kindling.warmth(i).is_wet();
        let jumps = if (0..self.burns.len()).any(wet) {
            creep::JUMPS_WET
        } else {
            f32::INFINITY
        };
        let reached = creep::arrivals(self.points(), lit, |i| self.is_open(i), jumps, up);
        for (burn, at) in self.burns.iter_mut().zip(reached) {
            if !burn.is_alight(clock) && !burn.is_burnt_out() {
                burn.reached_at = at.max(clock);
            }
        }
    }

    /// Whether fire can come to its `i`th point, were it beside it.
    fn is_open(&self, i: usize) -> bool {
        let burn = &self.burns[i];
        !burn.is_burnt_out() && !burn.is_alight(self.clock) && !self.kindling.warmth(i).is_wet()
    }

    /// Keeps the fire where it is when its body's origin has gone by `moved`,
    /// in the body's own frame.
    pub fn follow_origin(&mut self, moved: Vector3<f32>) {
        self.kindling.follow_origin(moved);
        self.stood *= Translation3::from(moved);
    }

    /// How long ago its body was first lit, s.
    pub fn clock(&self) -> f32 {
        self.clock
    }

    /// When any of it last burnt or went out, on its clock, s.
    pub(super) fn changed_at(&self) -> f32 {
        self.changed_at
    }

    /// A number in 0..1 of its own, by which it looks like no fire beside it.
    pub fn seed(&self) -> f32 {
        self.seed
    }

    /// Whether it is tended: kept fed, and charring nothing.
    pub fn is_tended(&self) -> bool {
        self.seat().is_some()
    }

    /// What it is tended in, if it is.
    pub fn seat(&self) -> Option<&FireSeat> {
        match &self.upkeep {
            Upkeep::Tended(seat) => Some(seat),
            Upkeep::Consuming { .. } => None,
        }
    }

    /// Every point it burns at, alight or not. The same list for as long as
    /// its body is the same: what is worked out over them holds until then.
    pub fn points(&self) -> &Arc<[BurnPoint]> {
        self.kindling.points()
    }

    /// How far from its body's origin a flame can be and light it, m.
    pub fn reach(&self) -> f32 {
        self.kindling.reach()
    }

    /// Whether any of it burns, or is about to.
    pub fn is_going(&self) -> bool {
        let clock = self.clock;
        let mut burns = self.burns.iter();
        burns.any(|burn| burn.is_alight(clock) || burn.is_due(clock))
    }

    /// Whether it has gone out with some of its body left to burn.
    pub fn is_out(&self) -> bool {
        !self.is_going() && !self.is_burnt_out()
    }

    /// Whether any of it could burn that the fire neither has nor is coming to.
    pub fn leaves_some(&self) -> bool {
        self.burns.iter().any(Burn::is_left)
    }

    /// Each point alight, with how hot it burns, in 0..1.
    pub fn flames(&self) -> impl Iterator<Item = (&BurnPoint, f32)> {
        self.points()
            .iter()
            .enumerate()
            .map(|(i, point)| (point, self.heat(i)))
            .filter(|(_, heat)| *heat > 0.0)
    }

    /// How strongly it burns as a whole, from 0 for none of it alight to 1
    /// for all of it ablaze.
    pub fn strength(&self) -> f32 {
        let heat: f32 = self.flames().map(|(_, heat)| heat).sum();
        heat / self.points().len().max(1) as f32
    }

    /// How much surface it has to burn, about, m²: what is alight, what is not
    /// yet, and what has burnt out.
    pub fn surface(&self) -> f32 {
        let points = self.points().iter();
        points.map(|point| point.spacing.powi(2)).sum()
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

    /// Where its wood burns, in the body's frame, and how far through its
    /// burning it is there: 0 before it has caught, 1 burnt out.
    pub fn wood(&self) -> impl Iterator<Item = (Point3<f32>, f32)> + '_ {
        self.of(Tinder::Wood)
            .map(|i| (self.points()[i].position, self.age(i).clamp(0.0, 1.0)))
    }

    /// How far through its burning its wood is as a whole: 0 for a body with
    /// none.
    pub fn burnt(&self) -> f32 {
        let (had, burnt) = self
            .wood()
            .fold((0, 0.0), |(had, sum), (_, burnt)| (had + 1, sum + burnt));
        burnt / had.max(1) as f32
    }

    /// How far through its burning the wood about `at` is, in the body's
    /// frame: 0 if it has none.
    pub fn burnt_at(&self, at: Point3<f32>) -> f32 {
        let mut near: Vec<(f32, f32)> = self
            .wood()
            .map(|(place, burnt)| ((place - at).norm_squared(), burnt))
            .collect();
        if near.len() > NEAREST {
            near.select_nth_unstable_by(NEAREST - 1, |a, b| a.0.total_cmp(&b.0));
            near.truncate(NEAREST);
        }
        near.iter().map(|(_, burnt)| burnt).sum::<f32>() / near.len().max(1) as f32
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
            } => ((self.clock - out_at) / CRUMBLES_IN).min(1.0),
            _ => 0.0,
        }
    }

    /// Whether the last of it has burnt out.
    fn is_burnt_out(&self) -> bool {
        !self.is_tended() && self.burns.iter().all(Burn::is_burnt_out)
    }

    /// Its points of `tinder`, by index.
    fn of(&self, tinder: Tinder) -> impl Iterator<Item = usize> + '_ {
        (0..self.burns.len()).filter(move |&i| self.points()[i].tinder == tinder)
    }

    /// How far through its burning its `i`th point is: 0 as it catches, 1 burnt
    /// out, below 0 before. It stands still while the point is out.
    pub(super) fn age(&self, i: usize) -> f32 {
        self.burns[i].age
    }

    /// How hot its `i`th point burns, in 0..1: 0 if it is not alight.
    pub(super) fn heat(&self, i: usize) -> f32 {
        if self.is_tended() {
            return (self.clock / TENDED_FLARES_IN).min(1.0);
        }
        let burn = &self.burns[i];
        if !burn.is_alight(self.clock) {
            return 0.0;
        }
        let point = &self.points()[i];
        let (sinks, gone) = point.tinder.sinks();
        let since = (self.clock - burn.reached_at) / burn.burns_for;
        let flaring = (since / FLARED).min(1.0);
        let sinking = ((gone - burn.age) / (gone - sinks)).clamp(0.0, 1.0);
        let settled = smoothstep(SETTLING.0, SETTLING.1, burn.age);
        let kept = 1.0 + (point.tinder.keeps(point.patch) - 1.0) * settled;
        flaring * sinking * kept * self.kindling.warmth(i).heat()
    }

    /// How live the fire is at its `i`th point, in 0..1: whether what is charred
    /// there glows as its age has it, or is dark and cold.
    pub(super) fn live(&self, i: usize) -> f32 {
        let burn = &self.burns[i];
        if burn.is_alight(self.clock) {
            return self.kindling.warmth(i).heat();
        }
        let glows = if burn.is_burnt_out() {
            !self.is_out()
        } else {
            burn.age < 0.0 && burn.is_due(self.clock)
        };
        f32::from(u8::from(glows))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fire::testing::{self, burning_post, post};

    /// Water up to `level`, as [`Burning::douse`] is told of it.
    fn water(level: f32) -> impl Fn(&Point3<f32>) -> f32 {
        move |at| if at.y < level { 6.0 } else { 0.0 }
    }

    /// Burns for `seconds` with water up to `level` about it.
    fn burn_in_water(fire: &mut Burning, seconds: f32, level: f32) {
        for _ in 0..(seconds / 0.1).round() as usize {
            fire.douse(0.1, water(level));
            fire.advance(0.1, Isometry3::identity());
        }
    }

    #[test]
    fn a_fire_takes_its_body_bit_by_bit_and_burns_out() {
        let mut fire = burning_post();
        fire.advance(1.0, Isometry3::identity());
        let alight = fire.flames().count();
        assert!(alight > 0 && alight < fire.points().len());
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
        let in_world = |fire: &Burning| fire.stood * fire.points()[7].position;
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
        assert_eq!(fire.flames().count(), fire.points().len());
    }

    /// Blocks alike that one blast lights would burn in step otherwise, and a
    /// piece that took another seed would change as it broke off.
    #[test]
    fn fires_lit_from_elsewhere_look_apart_and_pieces_look_like_their_whole() {
        let lit_from = |x: f32| {
            let kindling = Kindling::new(post(1.0));
            let from = Point3::new(x, 0.0, 0.0);
            Burning::caught(kindling, from, &Isometry3::identity()).unwrap()
        };
        let (one, other) = (lit_from(1.0), lit_from(1.85));
        assert!((one.seed() - other.seed()).abs() > 1e-3);
        let piece = one.carried_to(post(0.5), &Isometry3::identity());
        assert_eq!(piece.seed(), one.seed());
    }

    /// What is above the water burns on, and what is under it is left.
    #[test]
    fn water_puts_out_what_it_covers_and_no_more() {
        let mut fire = burning_post();
        fire.advance(12.0, Isometry3::identity());
        let (foot, top) = (Point3::origin(), Point3::new(0.0, 2.0, 0.0));
        burn_in_water(&mut fire, 1.0, 1.0);
        let was = (fire.burnt_at(foot), fire.burnt_at(top));
        assert!(was.0 > 0.0);
        assert!(fire.flames().all(|(point, _)| point.position.y >= 1.0));
        burn_in_water(&mut fire, 5.0, 1.0);
        assert_eq!(fire.burnt_at(foot), was.0);
        assert!(fire.burnt_at(top) > was.1);
        assert!(fire.is_going());
    }

    #[test]
    fn a_fire_wholly_under_water_goes_out_and_what_it_burnt_stays_burnt() {
        let mut fire = burning_post();
        fire.advance(12.0, Isometry3::identity());
        let burnt = fire.burnt();
        burn_in_water(&mut fire, 1.0, 9.0);
        assert!(fire.is_out() && !fire.is_spent());
        assert!((0..fire.burns.len()).all(|i| fire.heat(i) == 0.0 && fire.live(i) == 0.0));
        let after = fire.burnt();
        assert!(after >= burnt && after < burnt + 0.02);
        fire.advance(100.0, Isometry3::identity());
        assert_eq!(fire.burnt(), after);
    }

    /// Its foot has burnt out by the time its top is lit again.
    #[test]
    fn what_has_gone_out_burns_on_from_where_it_was_when_it_is_lit_again() {
        let mut fire = burning_post();
        fire.advance(12.0, Isometry3::identity());
        burn_in_water(&mut fire, 1.0, 9.0);
        let burnt = fire.burnt();
        let from = Point3::new(1.0, 2.0, 0.0);
        fire.light(from);
        assert!(fire.is_out(), "it is wet");
        for _ in 0..400 {
            fire.hold(&[], 0.1);
        }
        fire.light(from);
        assert!(fire.is_going());
        fire.advance(1.0, Isometry3::identity());
        assert!(fire.burnt() > burnt);
        fire.advance(200.0, Isometry3::identity());
        fire.advance(2.0 * CRUMBLES_IN, Isometry3::identity());
        assert!(fire.is_spent());
    }

    /// The fire starts at the foot, and a wet stretch wider than it jumps lies
    /// across its way until that has dried.
    #[test]
    fn a_fire_is_stopped_by_what_is_wet_and_goes_on_when_it_is_dry() {
        let pose = Isometry3::identity();
        let mut kindling = Kindling::new(post(2.0));
        kindling.soak(&pose, |at| (0.45..1.65).contains(&at.y));
        let mut fire = Burning::caught(kindling, Point3::origin(), &pose).unwrap();
        fire.advance(8.0, pose);
        let highest = |fire: &Burning| {
            let heights = fire.flames().map(|(point, _)| point.position.y);
            heights.fold(0.0, f32::max)
        };
        assert!(highest(&fire) < 0.45);
        for _ in 0..320 {
            fire.hold(&[], 0.1);
        }
        fire.advance(6.0, pose);
        assert!(highest(&fire) > 0.45, "{}", highest(&fire));
    }

    /// Two points of it 5 m apart.
    #[test]
    fn a_fire_gets_to_every_part_of_what_is_dry() {
        let ends = [0.0, 5.0].map(|y| testing::point(Point3::new(0.0, y, 0.0)));
        let kindling = Kindling::new(ends.into());
        let fire = Burning::caught(kindling, Point3::origin(), &Isometry3::identity()).unwrap();
        assert!(!fire.leaves_some());
    }

    /// Only its foot still burns, and only its top is left, with nothing but
    /// char between them: a gap to cross, and no way to creep.
    #[test]
    fn what_has_burnt_out_carries_no_fire() {
        let mut fire = burning_post();
        fire.advance(0.1, Isometry3::identity());
        for burn in &mut fire.burns[1..=15] {
            burn.age = 1.0;
        }
        fire.find_way_on();
        let after = fire.burns[16].reached_at;
        assert!(after.is_finite() && after > 5.0, "{after} s");
    }

    #[test]
    fn nothing_lights_what_is_wet_all_over() {
        let pose = Isometry3::identity();
        let mut kindling = Kindling::new(post(2.0));
        kindling.soak(&pose, |_| true);
        assert!(Burning::caught(kindling, Point3::origin(), &pose).is_err());
    }
}
