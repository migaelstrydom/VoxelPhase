//! What it takes to stop a pair where it meets: the impulse that leaves none
//! of the patch's contacts closing.
//!
//! ```text
//!   a box tipping onto its base          each contact pushes only as hard as
//!                                        it must, given what the others push:
//!        ╱‾‾‾‾╲  ↷
//!       ╱      ╲                           λᵢ ≥ 0, closing after the stop = 0
//!      ▕________╲
//!      ▲ hardly  ▲ fast                    impulse = Σ λᵢ, along the hit
//! ```
//!
//! Worked out from the pair alone, not read off the solver, whose impulses
//! carry the weight of what lies on the pair and shock propagation's scaling.

use generational_arena::Arena;
use nalgebra::{Matrix3, Point3, UnitVector3, Vector3};

use crate::physics::body::RigidBody;
use crate::physics::constraint::types::Constraint;
use crate::physics::handle::RigidBodyHandle;

/// Passes over the contacts at most, each correcting for what the others
/// push.
const MAX_PASSES: usize = 24;

/// A pass that changes the impulse by less than this share of it is the last.
const SETTLED: f32 = 1.0e-3;

/// One place a pair meets, as it was closing just before it was stopped.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Meeting {
    pub point: Point3<f32>,
    /// Unit length, towards the pair's second body.
    pub normal: Vector3<f32>,
    /// How fast it was closing along `normal`, m/s.
    pub approach: f32,
}

/// One side of a pair, as a blow moves it.
#[derive(Debug, Clone, Copy)]
pub(super) struct Mover {
    centre: Point3<f32>,
    inverse_mass: f32,
    inverse_inertia: Matrix3<f32>,
}

impl Mover {
    /// `body` as a blow moves it, `None` if none does. One held rigidly
    /// upright turns only about the axis its hold leaves free, so a blow off
    /// its centre moves more of it, as the solver has it.
    pub fn of(
        body: Option<RigidBodyHandle>,
        bodies: &Arena<RigidBody>,
        constraints: &Arena<Constraint>,
    ) -> Option<Self> {
        let handle = body?;
        let body = bodies.get(handle.0).filter(|body| body.is_dynamic())?;
        Some(Self {
            centre: body.position(),
            inverse_mass: body.inv_mass(),
            inverse_inertia: match free_axis(constraints, handle) {
                Some(free) => body.world_inv_inertia_turning_about(&free),
                None => body.world_inv_inertia(),
            },
        })
    }

    /// How readily a push along `normal` at `point` moves it there, 1/kg.
    fn yields(&self, point: &Point3<f32>, normal: &Vector3<f32>) -> f32 {
        let lever = (point - self.centre).cross(normal);
        self.inverse_mass + lever.dot(&(self.inverse_inertia * lever))
    }
}

/// The one axis an active, rigid upright hold leaves `body` free to turn
/// about, if one holds it.
fn free_axis(constraints: &Arena<Constraint>, body: RigidBodyHandle) -> Option<UnitVector3<f32>> {
    constraints
        .iter()
        .filter(|(_, constraint)| constraint.active)
        .filter_map(|(_, constraint)| constraint.kind.holds_upright())
        .find_map(|(held, free)| (held == body).then_some(free))
}

/// How far a side's velocity has been changed by the pushes so far.
#[derive(Debug, Clone, Copy, Default)]
struct Change {
    linear: Vector3<f32>,
    angular: Vector3<f32>,
}

/// The pair's mass along `normal` at `point`, kg:
/// `1 / Σ (1/m + (r×n)·I⁻¹(r×n))` over the sides that can move; infinite if
/// neither can.
pub(super) fn effective_mass(
    sides: [Option<Mover>; 2],
    point: &Point3<f32>,
    normal: &Vector3<f32>,
) -> f32 {
    let yields: f32 = sides
        .iter()
        .flatten()
        .map(|s| s.yields(point, normal))
        .sum();
    if yields > 0.0 {
        1.0 / yields
    } else {
        f32::INFINITY
    }
}

/// The speed `mass`, the pair's at the middle of where it met, was stopped
/// from, m/s: what it would have closed at along `normal` to take the impulse
/// that stopped the pair. No more than `fastest`, its fastest contact's speed,
/// which is what it is for a body landing square, on a corner or on an edge;
/// about half that for a box tipping onto its base, one edge coming down fast
/// and the other hardly moving.
///
/// The cap matters for a wide body landing square on one part of it: stopped
/// by that part alone, it would lean on the part's inner edge, where it is
/// heavier than at the middle. The rest of it landed too, and took its share.
pub(super) fn overall_approach(
    sides: [Option<Mover>; 2],
    meetings: &[Meeting],
    normal: &Vector3<f32>,
    fastest: f32,
    mass: f32,
) -> f32 {
    if !mass.is_finite() || meetings.len() < 2 {
        return fastest;
    }
    (stopping_impulse(sides, meetings, normal) / mass).min(fastest)
}

/// The impulse along `normal`, N·s, that leaves none of `meetings` closing,
/// each pushing its own way and none pulling (projected Gauss-Seidel).
fn stopping_impulse(sides: [Option<Mover>; 2], meetings: &[Meeting], normal: &Vector3<f32>) -> f32 {
    let movers = || sides.iter().zip([-1.0f32, 1.0]);
    let yields: Vec<f32> = meetings
        .iter()
        .map(|m| {
            sides
                .iter()
                .flatten()
                .map(|side| side.yields(&m.point, &m.normal))
                .sum()
        })
        .collect();
    let mut pushes = vec![0.0f32; meetings.len()];
    let mut changes = [Change::default(); 2];
    let mut total = 0.0;
    for _ in 0..MAX_PASSES {
        for ((meeting, push), yields) in meetings.iter().zip(&mut pushes).zip(&yields) {
            let opened: f32 = movers()
                .zip(&changes)
                .filter_map(|((side, way), change)| {
                    let arm = meeting.point - side.as_ref()?.centre;
                    let moved = change.linear + change.angular.cross(&arm);
                    Some(way * moved.dot(&meeting.normal))
                })
                .sum();
            let was = *push;
            *push = (was + (meeting.approach - opened) / yields).max(0.0);
            for ((side, way), change) in movers().zip(&mut changes) {
                if let Some(side) = side {
                    let impulse = meeting.normal * (way * (*push - was));
                    change.linear += impulse * side.inverse_mass;
                    change.angular +=
                        side.inverse_inertia * (meeting.point - side.centre).cross(&impulse);
                }
            }
        }
        let now: f32 = meetings
            .iter()
            .zip(&pushes)
            .map(|(m, push)| push * m.normal.dot(normal))
            .sum();
        let settled = (now - total).abs() <= SETTLED * now;
        total = now;
        if settled {
            break;
        }
    }
    total
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A box of 60 kg, 1 m wide and `2 · half_height` tall, its base's middle
    /// at the origin.
    fn block(half_height: f32) -> Mover {
        let (mass, half_width) = (60.0, 0.5f32);
        let across = mass * (half_width.powi(2) + half_height.powi(2)) / 3.0;
        Mover {
            centre: Point3::new(0.0, half_height, 0.0),
            inverse_mass: 1.0 / mass,
            inverse_inertia: Matrix3::from_diagonal(&Vector3::repeat(1.0 / across)),
        }
    }

    /// Its two lower edges, closing at `left` and `right`.
    fn edges(left: f32, right: f32) -> [Meeting; 2] {
        [(-0.5, left), (0.5, right)].map(|(x, approach)| Meeting {
            point: Point3::new(x, 0.0, 0.0),
            normal: Vector3::y(),
            approach,
        })
    }

    /// The speed all of `mover` would have been stopped from, by `meetings`.
    fn overall(mover: Mover, meetings: &[Meeting]) -> f32 {
        let fastest = meetings.iter().map(|m| m.approach).fold(0.0, f32::max);
        let middle = Point3::from(
            meetings
                .iter()
                .fold(Vector3::zeros(), |sum, m| sum + m.point.coords)
                / meetings.len() as f32,
        );
        let sides = [None, Some(mover)];
        let mass = effective_mass(sides, &middle, &Vector3::y());
        overall_approach(sides, meetings, &Vector3::y(), fastest, mass)
    }

    fn assert_near(actual: f32, expected: f32) {
        assert!(
            (actual - expected).abs() < 0.01 * expected,
            "{actual} m/s, not {expected}"
        );
    }

    #[test]
    fn a_square_landing_is_stopped_from_its_speed() {
        assert_near(overall(block(0.2), &edges(4.0, 4.0)), 4.0);
    }

    /// Its middle came down at half the speed of its fast edge.
    #[test]
    fn a_low_box_tipping_flat_is_stopped_from_half_its_edge_s_speed() {
        assert_near(overall(block(0.2), &edges(0.0, 4.0)), 2.0);
    }

    /// A tall one's still edge leaves the ground, so the fast one alone stops
    /// what it can reach.
    #[test]
    fn a_tall_box_tipping_flat_is_stopped_by_its_fast_edge_alone() {
        let tall = block(1.5);
        let reached = 1.0 / tall.yields(&Point3::new(0.5, 0.0, 0.0), &Vector3::y());
        assert_near(overall(tall, &edges(0.0, 4.0)), 4.0 * reached / 60.0);
    }

    /// What it already stands on, which is not closing, takes nothing off
    /// the wall a ball runs into, nor does the old slope off a new one it
    /// rolls on to.
    #[test]
    fn a_ball_is_stopped_whole_by_a_wall_it_meets_while_on_the_floor() {
        let mass = 60.0;
        let ball = Mover {
            centre: Point3::origin(),
            inverse_mass: 1.0 / mass,
            inverse_inertia: Matrix3::from_diagonal(&Vector3::repeat(2.5 / mass)),
        };
        for degrees in [15.0f32, 45.0, 90.0] {
            let (sin, cos) = degrees.to_radians().sin_cos();
            let met = |normal: Vector3<f32>, approach| Meeting {
                point: Point3::from(-normal),
                normal,
                approach,
            };
            let wall = Vector3::new(-sin, cos, 0.0);
            let meetings = [met(Vector3::y(), 0.0), met(wall, 4.0)];
            let overall = overall_approach([None, Some(ball)], &meetings, &wall, 4.0, mass);
            assert_near(overall, 4.0);
        }
    }

    /// A long beam to one side of a wide body, landing square: no harder than
    /// its speed, though its inner edge alone would bear more.
    #[test]
    fn a_square_landing_off_to_one_side_is_no_harder_than_its_speed() {
        let beam = [1.0, 1.4].map(|x| Meeting {
            point: Point3::new(x, 0.0, 0.0),
            normal: Vector3::y(),
            approach: 4.0,
        });
        assert_near(overall(block(0.2), &beam), 4.0);
    }

    /// The order the contacts come in, and how many times one is listed (a
    /// corner over two of the ground's triangles), change nothing.
    #[test]
    fn neither_order_nor_repeats_change_the_stop() {
        let [left, right] = edges(1.0, 4.0);
        let sides = [None, Some(block(0.2))];
        let stop = |meetings: &[Meeting]| stopping_impulse(sides, meetings, &Vector3::y());
        let once = stop(&[left, right]);
        assert_near(stop(&[right, left]), once);
        assert_near(stop(&[right, left, right, right]), once);
    }

    #[test]
    fn a_pair_that_cannot_move_has_no_finite_mass() {
        let mass = effective_mass([None, None], &Point3::origin(), &Vector3::y());
        assert_eq!(mass, f32::INFINITY);
    }
}
