//! What one frame of a run looked like, in numbers.

use std::fmt;

use image::RgbaImage;
use nalgebra::{Point3, UnitQuaternion, Vector3};

use super::objective::Standing;
use super::scenario::Judged;
use crate::water_audit::WaterAudit;

/// One frame of the character, as the game left it.
#[derive(Clone, Debug)]
pub struct FrameRecord {
    pub index: usize,
    /// Simulated seconds since the script started.
    pub time: f32,
    pub beat: &'static str,
    /// The motion FSM's state.
    pub locomotion: String,
    /// The lower-body animation FSM's state; knocked down, the posture the
    /// figure is drawn in.
    pub pose: &'static str,
    /// The upper-body animation FSM's state.
    pub upper: String,
    /// What harm has befallen the character: its last blow's band and how
    /// sudden it was, m/s; `restart` once a deadly blow's beat has run out.
    pub harm: String,
    /// Whether something has hold of the character and drags it.
    pub held: bool,
    /// How the level's objective stands.
    pub objective: Standing,
    /// Physics body centre.
    pub body: Point3<f32>,
    pub velocity: Vector3<f32>,
    /// How far the capsule's axis leans from vertical, in degrees.
    pub body_pitch: f32,
    /// The pitch the controller is asking for, in degrees.
    pub pitch_asked: f32,
    /// Whether the Support Set is holding the body up.
    pub grounded: bool,
    /// Water surface over the body's column as drawn, if there is water there.
    pub surface: Option<f32>,
    /// The still level of that water, which the motion FSM decides against.
    pub level: Option<f32>,
    /// Floor under that water.
    pub floor: Option<f32>,
    /// The pelvis the rig drew, and its head.
    pub pelvis: Point3<f32>,
    pub head: Point3<f32>,
    /// Height of the capsule's bottom-sphere centre.
    pub bottom: f32,
    /// Height that sphere would rest at on the floor under it, as the
    /// traversal planner's strip casts it; `None` over nothing.
    pub ride_floor: Option<f32>,
    /// The same, cast `RIDE_SLOPE_RUN` behind the body along its horizontal
    /// travel: with `ride_floor`, the floor's slope under it.
    pub ride_floor_behind: Option<f32>,
    /// Planar speed the intent asked for this frame, in m/s; zero standing.
    pub asked_speed: f32,
    /// The way the traversal plan's path runs this frame, horizontal and unit
    /// length, if the character plans.
    pub plan_forward: Option<Vector3<f32>>,
    /// How far the body is to the left of that path's line, in metres.
    pub plan_offset: Option<f32>,
    /// Whether the plan's path was laid afresh this frame.
    pub path_laid: bool,
    /// Whether this frame's plan dropped the last one's commitment and
    /// started over from the body.
    pub plan_diverged: bool,
    /// The left foot and the right, as the rig drew them.
    pub feet: [FootRecord; 2],
    /// The rig's leg, hip to foot at full stretch, in metres.
    pub leg_length: f32,
    /// The way the rig faces: horizontal, unit length.
    pub facing: Vector3<f32>,
    /// The fastest other dynamic body this frame: its speed in m/s and its
    /// spin in rad/s, the fastest of each. What the character set going (a
    /// crate it hangs from or climbs) shows here.
    pub others: (f32, f32),
}

/// One foot of one frame.
#[derive(Clone, Copy, Debug)]
pub struct FootRecord {
    /// Whether the foot placer has the foot planted on the ground: not while
    /// the legs are off and it holds the feet where a pose draws them.
    pub planted: bool,
    /// Where the foot placer has it planted; meaningful while `planted`.
    pub anchor: Point3<f32>,
    /// Where the rig drew the foot.
    pub position: Point3<f32>,
    /// Where the animation asked for it, before the rig held it to the
    /// leg's length.
    pub asked: Point3<f32>,
    /// The hip the rig drew its leg from.
    pub hip: Point3<f32>,
    /// Height of the floor under `anchor`, cast down from above it; `None`
    /// over nothing within reach, or while the foot is not planted.
    pub ground: Option<f32>,
    /// Where the traversal plan has this foot land next, if it plans and
    /// has it land within a swing (`PLANNED_WITHIN`).
    pub planned: Option<Point3<f32>>,
}

impl FrameRecord {
    pub fn planar_speed(&self) -> f32 {
        Vector3::new(self.velocity.x, 0.0, self.velocity.z).magnitude()
    }

    /// Still depth of the water at the body's column, level to floor.
    pub fn water_depth(&self) -> Option<f32> {
        Some(self.level? - self.floor?)
    }
}

/// Angle between a body's axis and world up, in degrees.
pub fn tilt_degrees(rotation: &UnitQuaternion<f32>) -> f32 {
    (rotation * Vector3::y())
        .y
        .clamp(-1.0, 1.0)
        .acos()
        .to_degrees()
}

/// A filmstrip frame and what to caption it with.
pub struct Tile {
    pub caption: String,
    pub image: RgbaImage,
}

/// A whole run.
pub struct Take {
    pub scenario: String,
    /// What the scenario is judged on.
    pub judged: Judged,
    pub frames: Vec<FrameRecord>,
    pub tiles: Vec<Tile>,
    /// The cues its script waited for in vain.
    pub missed: Vec<MissedCue>,
    /// What an audit of its water found, if the run had one.
    pub water: Option<WaterAudit>,
}

/// A beat that waited for its cue as long as it could, and went on without.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MissedCue {
    pub beat: &'static str,
    /// How long it waited, s.
    pub waited: f32,
}

impl fmt::Display for MissedCue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "cue missed: \"{}\", {:.1} s", self.beat, self.waited)
    }
}
