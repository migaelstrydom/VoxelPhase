//! What a script cannot say in headings, for one swimming beside something
//! that floats: up to it, onto it with way on, and off it at the nearest solid,
//! as a player does it, wherever it has drifted.
//!
//! ```text
//!          beside it, way on            on it             near the solid
//!   Making ────────────────▶ Hopping ─────────▶ Aboard ────────────────▶ Leaping
//!    ▲  ▲ │                     │                │  ▲                      │  │
//!    │  │ │ too slow, or        │ fell short     │  └──── back on it ──────┘  │
//!    │  │ ▼ under it            ▼                │                            │
//!    │  └─── BackingOff ◀───────┴────────────────│──── in the water ──────────┘
//!    │ clear of it                               │
//!    └───────────────────────────────────────────┘ too far from it for long: steps off
//! ```
//!
//! While it lies too far from the solid, whoever is in the water swims round
//! behind it and shoves it there. Whoever comes up under it, in the cup of one
//! turned over, first swims straight out.

use nalgebra::{Point3, Vector2, Vector3};
use specs::{Entity, Join, World, WorldExt};

use crate::anim_viewer::Script;
use crate::character::CharacterIntent;
use crate::components::{Position, RigidBodyComponent};
use crate::core::error::{EngineError, EngineResult};
use crate::creature::{Collectable, Reward};
use crate::physics::RigidBodyHandle;
use crate::systems::PhysicsResource;

/// How near where a script has it a craft has to lie as the level begins, m.
const MOORED_WITHIN: f32 = 2.0;
/// On it: this near its middle, m, and this high over that.
const ABOARD: f32 = 1.35;
const DECK: std::ops::Range<f32> = 0.15..1.0;
/// How far from its middle a swimmer hops at it, m, the least way on they need
/// for that, m/s, and how far they back off to get it, m.
const HOP_FROM: f32 = 2.1;
const WAY_ON: f32 = 1.2;
const RUN_UP: f32 = 3.0;
/// How long a hop and a leap are steered at most, s.
const HOP: f32 = 1.1;
const LEAP: f32 = 1.4;
/// How near the solid it has to lie for the leap, m, and how far off a swimmer
/// shoves it nearer.
const LEAP_WITHIN: f32 = 3.0;
const SHOVE_OVER: f32 = 2.7;
/// How long they stand on it before a leap, s, and how long they wait for it to
/// drift nearer before they step off to shove.
const STEADY: f32 = 0.6;
const PATIENCE: f32 = 6.0;
/// How far from its middle they keep swimming round it, and shoving it, m.
const CLEAR: f32 = 2.3;
/// Nearer its middle than this in the water they are under it and not beside
/// it, m.
const UNDER: f32 = 1.2;
/// How far off the line through craft and solid they may be to shove, m.
const IN_LINE: f32 = 0.9;
/// How near its middle they need not move on it, m, and how briskly they do.
const MIDDLE: f32 = 0.35;
const SHUFFLE: f32 = 0.4;

/// Handles one craft for one character.
pub(super) struct Boatman {
    craft: RigidBodyHandle,
    doing: Doing,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Doing {
    /// In the water, on their way to it or shoving it.
    Making,
    /// In the water, off it again for a run-up.
    BackingOff,
    /// In the air towards it, with this long to go at most, s.
    Hopping(f32),
    /// On it for so long, s.
    Aboard(f32),
    /// In the air off it towards the solid, with this long to go at most, s.
    Leaping(f32),
}

/// What lies where, seen from the character, on the map.
#[derive(Debug, Clone, Copy)]
struct Sight {
    craft: Vector2<f32>,
    solid: Vector2<f32>,
    /// How high they are over the craft's middle, m.
    over: f32,
    /// How fast they go, m/s.
    speed: f32,
}

/// What they do about it this frame.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Stroke {
    way: Vector2<f32>,
    jump: bool,
}

impl Boatman {
    /// The boatman `script` needs, if it needs one, his craft the loose body
    /// that lies nearest to where the script says. A script has one: an error
    /// if its beats name two.
    pub(super) fn wanted(world: &World, script: &Script) -> EngineResult<Option<Self>> {
        let Some(moored) = moored_at(script)? else {
            return Ok(None);
        };
        let physics = world.read_resource::<PhysicsResource>();
        let bodies = world.read_storage::<RigidBodyComponent>();
        let off = |handle| {
            let body = physics.world.body(handle).filter(|b| b.is_dynamic())?;
            Some((body.position() - moored).norm())
        };
        bodies
            .join()
            .filter_map(|body| Some((body.0, off(body.0)?)))
            .min_by(|(_, a), (_, b)| a.total_cmp(b))
            .filter(|(_, off)| *off < MOORED_WITHIN)
            .map(|(craft, _)| {
                Some(Self {
                    craft,
                    doing: Doing::Making,
                })
            })
            .ok_or_else(|| EngineError::InvalidState(format!("no craft lies at {moored}")))
    }

    /// Go about it for a frame of `dt`, by way of `intent`. With no solid left
    /// there is nothing to do.
    pub(super) fn work(
        &mut self,
        world: &World,
        character: Entity,
        dt: f32,
        intent: &mut CharacterIntent,
    ) {
        let physics = world.read_resource::<PhysicsResource>();
        let bodies = world.read_storage::<RigidBodyComponent>();
        let (Some(me), Some(craft)) = (
            bodies.get(character).and_then(|b| physics.world.body(b.0)),
            physics.world.body(self.craft),
        ) else {
            return;
        };
        let Some(solid) = nearest_solid(world, craft.position()) else {
            return;
        };
        let from_me = |place: Point3<f32>| (place - me.position()).xz();
        let stroke = self.doing.stroke(
            Sight {
                craft: from_me(craft.position()),
                solid: from_me(solid),
                over: me.position().y - craft.position().y,
                speed: me.linear_velocity().xz().norm(),
            },
            dt,
        );
        intent.direction = Vector3::new(stroke.way.x, 0.0, stroke.way.y);
        intent.jump = stroke.jump;
        intent.jump_held = matches!(self.doing, Doing::Hopping(_) | Doing::Leaping(_));
    }
}

/// Where the craft of `script` lies as the level begins, if it has one.
fn moored_at(script: &Script) -> EngineResult<Option<Point3<f32>>> {
    let mut crafts = script.beats.iter().filter_map(|beat| beat.craft);
    let Some(moored) = crafts.next() else {
        return Ok(None);
    };
    match crafts.find(|craft| *craft != moored) {
        Some(other) => Err(EngineError::InvalidState(format!(
            "a script boards one craft, and this one two: at {moored} and at {other}"
        ))),
        None => Ok(Some(moored)),
    }
}

/// Where the solid lies that is nearest to `place`, of those not yet taken.
fn nearest_solid(world: &World, place: Point3<f32>) -> Option<Point3<f32>> {
    let collectables = world.read_storage::<Collectable>();
    let positions = world.read_storage::<Position>();
    (&collectables, &positions)
        .join()
        .filter(|(collectable, _)| matches!(collectable.reward, Reward::Solid(_)))
        .map(|(_, position)| Point3::from(position.0))
        .min_by(|a, b| (a - place).norm().total_cmp(&(b - place).norm()))
}

impl Doing {
    /// What to do this frame of `dt` about what they see, and so what they are
    /// doing next.
    fn stroke(&mut self, sight: Sight, dt: f32) -> Stroke {
        let aboard = sight.craft.norm() < ABOARD && DECK.contains(&sight.over);
        match *self {
            Self::Leaping(left) if left > dt => {
                *self = Self::Leaping(left - dt);
                steer(towards(sight.solid))
            }
            Self::Hopping(left) if left > dt && !aboard => {
                *self = Self::Hopping(left - dt);
                steer(towards(sight.craft))
            }
            Self::Aboard(so_far) if aboard => self.ride(sight, so_far + dt),
            _ if aboard => self.ride(sight, 0.0),
            _ => self.swim(sight),
        }
    }

    /// On it: off at the solid if that is near, off to shove if it stays far.
    fn ride(&mut self, sight: Sight, so_far: f32) -> Stroke {
        *self = Self::Aboard(so_far);
        let gap = sight.solid - sight.craft;
        if gap.norm() < LEAP_WITHIN && so_far > STEADY {
            *self = Self::Leaping(LEAP);
            return Stroke {
                way: towards(sight.solid),
                jump: true,
            };
        }
        if so_far > PATIENCE {
            return steer(-towards(gap));
        }
        let off_middle = sight.craft.norm() > MIDDLE;
        steer(towards(sight.craft) * if off_middle { SHUFFLE } else { 0.0 })
    }

    fn swim(&mut self, sight: Sight) -> Stroke {
        let gap = sight.solid - sight.craft;
        let (off, way) = (sight.craft.norm(), towards(sight.craft));
        if gap.norm() > SHOVE_OVER {
            if off < UNDER || (*self == Self::BackingOff && off < CLEAR) {
                *self = Self::BackingOff;
                return steer(-way);
            }
            *self = Self::Making;
            return steer(shove(sight.craft, towards(gap)));
        }
        if off < HOP_FROM && *self == Self::Making && sight.speed > WAY_ON {
            *self = Self::Hopping(HOP);
            return Stroke { way, jump: true };
        }
        let short = off < HOP_FROM || !matches!(*self, Self::Making);
        if short && off < RUN_UP {
            *self = Self::BackingOff;
            return steer(-way);
        }
        *self = Self::Making;
        steer(way)
    }
}

/// The way to swim to have a craft at `craft` go along `on`: round it to the
/// far side, clear of it, and then against it.
fn shove(craft: Vector2<f32>, on: Vector2<f32>) -> Vector2<f32> {
    let aside = craft - on * craft.dot(&on);
    if craft.dot(&on) > IN_LINE && aside.norm() < IN_LINE {
        return towards(on + aside);
    }
    let behind = craft - on * CLEAR;
    if craft.norm() > CLEAR + 1.0 {
        return towards(behind);
    }
    let to_it = towards(craft);
    let round = Vector2::new(-to_it.y, to_it.x);
    let round = if round.dot(&behind) < 0.0 {
        -round
    } else {
        round
    };
    towards(round + to_it * (craft.norm() - CLEAR))
}

fn steer(way: Vector2<f32>) -> Stroke {
    Stroke { way, jump: false }
}

/// The unit vector along `way`; any at all if it is nothing.
fn towards(way: Vector2<f32>) -> Vector2<f32> {
    way.try_normalize(1.0e-3).unwrap_or_else(Vector2::x)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::anim_viewer::Beat;

    const DT: f32 = 1.0 / 60.0;

    /// In the water, the craft `craft` away along x, and the solid over it.
    fn beside(craft: f32, speed: f32) -> Sight {
        Sight {
            craft: Vector2::new(craft, 0.0),
            solid: Vector2::new(craft, 0.0),
            over: -0.4,
            speed,
        }
    }

    #[test]
    fn a_script_boards_one_craft() {
        let boards = |crafts: &[Point3<f32>]| {
            let beats = crafts.iter().map(|&craft| Beat::boat(1.0, craft));
            moored_at(&Script {
                beats: beats.collect(),
            })
        };
        let (one, other) = (Point3::new(1.0, 2.0, 3.0), Point3::new(5.0, 2.0, 3.0));
        assert_eq!(boards(&[]).unwrap(), None);
        assert_eq!(boards(&[one, one]).unwrap(), Some(one));
        assert!(boards(&[one, other]).is_err());
    }

    #[test]
    fn a_swimmer_hops_at_it_only_with_way_on() {
        let mut with_way = Doing::Making;
        assert!(with_way.stroke(beside(2.0, 2.0), DT).jump);

        let mut without = Doing::Making;
        let stroke = without.stroke(beside(2.0, 0.3), DT);
        assert!(!stroke.jump);
        assert!(stroke.way.x < 0.0, "off it, for a run-up");
        assert!(
            !without.stroke(beside(2.0, 2.0), DT).jump,
            "still going back"
        );
        assert!(without.stroke(beside(3.1, 2.0), DT).way.x > 0.0);
        assert!(without.stroke(beside(2.0, 2.0), DT).jump);
    }

    #[test]
    fn on_it_they_leap_once_steady_if_the_solid_is_near() {
        let on_it = |solid| Sight {
            craft: Vector2::zeros(),
            solid: Vector2::new(solid, 0.0),
            over: 0.5,
            speed: 0.0,
        };
        let mut near = Doing::Hopping(0.5);
        assert!(!near.stroke(on_it(2.0), DT).jump);
        near = Doing::Aboard(STEADY);
        let leap = near.stroke(on_it(2.0), DT);
        assert!(leap.jump && leap.way.x > 0.0);

        let mut far = Doing::Aboard(STEADY);
        assert!(!far.stroke(on_it(6.0), DT).jump);
        far = Doing::Aboard(PATIENCE);
        let off = far.stroke(on_it(6.0), DT);
        assert!(off.way.x < 0.0, "off it on the side to shove from");
    }

    /// Shoving from in there would carry it about with them.
    #[test]
    fn who_comes_up_under_it_swims_out_before_shoving() {
        let far_solid = |craft| Sight {
            solid: Vector2::new(10.0, 0.0),
            ..beside(craft, 0.5)
        };
        let mut doing = Doing::Making;
        for off in [0.3, UNDER, CLEAR - 0.1] {
            let stroke = doing.stroke(far_solid(off), DT);
            assert!(stroke.way.x < 0.0, "straight out at {off} m");
        }
        let stroke = doing.stroke(far_solid(CLEAR), DT);
        assert!(stroke.way.x > 0.0, "clear, and behind it: shoves");
    }

    /// It is shoved from the far side, and gone round to get there, not
    /// against it.
    #[test]
    fn a_craft_too_far_off_is_shoved_from_behind() {
        let on = Vector2::x();
        let from_behind = shove(Vector2::new(2.0, 0.0), on);
        assert!((from_behind - on).norm() < 1.0e-4);

        let in_front = Vector2::new(-CLEAR, 0.0);
        let round = shove(in_front, on);
        assert!(round.dot(&in_front).abs() < 0.1, "round it, not at it");
    }
}
