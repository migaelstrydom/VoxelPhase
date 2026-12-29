//! Runtime state for character animation.
//!
//! All mutable animation state lives here - no state scattered across components.

use nalgebra::{Point3, Vector2, Vector3};

use crate::animation::humanoid::body_frame::BodyFrame;
use crate::animation::humanoid::down::DownFigure;
use crate::animation::humanoid::hang::Hang;
use crate::animation::humanoid::struggle::Struggle;
use crate::animation::pose::PoseFragment;
use crate::character::ThrowingHand;

/// State of a single foot.
#[derive(Debug, Clone)]
pub struct FootState {
    /// Current foot position in world space. `y` is the intended
    /// ground-contact height; the rendered capsule sits above it by
    /// `foot_radius` so its bottom tangent is on the ground.
    pub position: Point3<f32>,
    /// World-space position when planted.
    pub planted_position: Point3<f32>,
    /// Ground surface normal under the foot, mirrored from the probe
    /// reading legged locomotion resolved this frame.
    pub normal: Vector3<f32>,
    /// Horizontal forward direction of the foot (toe points here). The
    /// driver mirrors the body's facing into this each frame; per-foot
    /// swing yaw is future polish.
    pub forward: Vector3<f32>,
    /// Foot up-axis used by rendering. Mirrored from the foot placer's
    /// slerped orientation each frame. Matches world Y for a flat stance
    /// on level ground.
    pub up: Vector3<f32>,
}

impl FootState {
    /// Create a new foot state at the given position.
    pub fn new(position: Point3<f32>) -> Self {
        Self {
            position,
            planted_position: position,
            normal: Vector3::y(),
            forward: Vector3::new(0.0, 0.0, 1.0),
            up: Vector3::y(),
        }
    }
}

/// A fall into water, from the splash until the swimmer has recovered.
///
/// Arms thrown up as the body goes under, swept down to haul it back up,
/// then treading again: a short choreography the samplers play off `progress`.
#[derive(Debug, Clone, Copy)]
pub struct WaterEntry {
    /// Seconds since the body went in.
    pub elapsed: f32,
    /// How hard it went in, in [0, 1], from the speed it hit the water at.
    pub strength: f32,
}

impl WaterEntry {
    /// How long the recovery takes, in seconds.
    pub const DURATION: f32 = 0.9;
    /// Impact speed at which the reaction is at its fullest, in m/s: about a
    /// two-metre drop.
    const FULL_SPEED: f32 = 5.0;
    /// Impact speed below which there is no reaction at all: stepping in.
    const LEAST_SPEED: f32 = 1.5;

    /// An entry at `impact_speed`, or `None` if that was too gentle to react
    /// to.
    pub fn at(impact_speed: f32) -> Option<Self> {
        let strength = ((impact_speed - Self::LEAST_SPEED)
            / (Self::FULL_SPEED - Self::LEAST_SPEED))
            .clamp(0.0, 1.0);
        (strength > 0.0).then_some(Self {
            elapsed: 0.0,
            strength,
        })
    }

    /// Progress through the recovery, in [0, 1].
    pub fn progress(&self) -> f32 {
        (self.elapsed / Self::DURATION).clamp(0.0, 1.0)
    }

    /// Advance by `dt`; `None` once the recovery is over.
    pub fn advanced(self, dt: f32) -> Option<Self> {
        let next = Self {
            elapsed: self.elapsed + dt,
            ..self
        };
        (next.elapsed < Self::DURATION).then_some(next)
    }
}

/// A jump out of the water, from the press until the body is clear of it.
///
/// The legs gather and the arms spread, then the legs kick down straight and
/// together and the arms sweep down to the hips, driving the body out; held
/// as it breaks the surface, then let go into the airborne pose. The
/// samplers play it off `elapsed`.
#[derive(Debug, Clone, Copy, Default)]
pub struct WaterExit {
    /// Seconds since the press.
    pub elapsed: f32,
}

impl WaterExit {
    /// How long the drive takes to play out, in seconds.
    pub const DURATION: f32 = 0.6;

    /// Advance by `dt`; `None` once it has played out.
    pub fn advanced(self, dt: f32) -> Option<Self> {
        let elapsed = self.elapsed + dt;
        (elapsed < Self::DURATION).then_some(Self { elapsed })
    }
}

/// The follow-through of a landing from the air: the pelvis squashes, the
/// torso and head nod forward, and all of it eases back over the duration.
/// Played on top of whatever the body does on its feet; nothing reads it
/// back.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandingSquash {
    /// How far the pelvis drops at touchdown, in metres.
    depth: f32,
    /// How long it takes to recover, in seconds.
    duration: f32,
    /// Seconds since touchdown.
    elapsed: f32,
}

impl LandingSquash {
    /// Forward nod of the torso and of the head at touchdown, in radians.
    const NOD: f32 = 0.15;

    pub fn new(depth: f32, duration: f32) -> Self {
        Self {
            depth,
            duration: duration.max(1.0e-4),
            elapsed: 0.0,
        }
    }

    /// What is left of the squash, in [0, 1]: 1 at touchdown.
    fn remaining(&self) -> f32 {
        1.0 - (self.elapsed / self.duration).clamp(0.0, 1.0)
    }

    /// `fragment` squashed: its pelvis lowered, its torso and head nodded.
    pub fn applied_to(&self, fragment: PoseFragment) -> PoseFragment {
        let left = self.remaining();
        let nod = Self::NOD * left;
        PoseFragment {
            pelvis_offset: Some(
                fragment.pelvis_offset.unwrap_or_else(Vector3::zeros)
                    - Vector3::y() * (self.depth * left),
            ),
            head_tilt: Some(fragment.head_tilt.unwrap_or_else(Vector2::zeros) + Vector2::x() * nod),
            torso_pitch: Some(fragment.torso_pitch.unwrap_or(0.0) + nod),
            ..fragment
        }
    }

    /// Advance by `dt`; `None` once it has played out.
    pub fn advanced(self, dt: f32) -> Option<Self> {
        let next = Self {
            elapsed: self.elapsed + dt,
            ..self
        };
        (next.elapsed < next.duration).then_some(next)
    }
}

/// An arm throwing: wound up from the click, let go at `windup`, then
/// carried through and back to whatever the arms were doing.
#[derive(Debug, Clone, Copy)]
pub struct ThrowGesture {
    /// The throw this is: the id of its `ThrowStroke`.
    pub stroke: u32,
    pub hand: ThrowingHand,
    /// Seconds since the click.
    pub elapsed: f32,
    /// Seconds from the click to the release: gameplay's `release_at`.
    pub windup: f32,
    /// Horizontal direction thrown in.
    pub aim: Vector3<f32>,
}

/// State of a single hand (simpler than FootState - no ground contact).
#[derive(Debug, Clone)]
pub struct HandState {
    /// Current hand position in world space.
    pub position: Point3<f32>,
}

impl HandState {
    /// Create a new hand state at the given position.
    pub fn new(position: Point3<f32>) -> Self {
        Self { position }
    }
}

/// Complete character animation state.
///
/// This is the single source of truth for all animation state.
/// No other components should store animation-related state.
#[derive(Debug, Clone)]
pub struct AnimationState {
    /// Stride phase in [0, TAU). Derived from the foot placer each
    /// frame; parameterises arm swing, shoulder twist, head bob.
    pub stride_phase: f32,
    /// Stride activity in [0, 1]. Snaps to 1 whenever either foot is
    /// stepping and decays exponentially when both are planted. Scales
    /// arm swing amplitude, shoulder twist, and head bob so the upper
    /// body tracks real motion rather than the gait FSM — passive
    /// motion (slope slide) no longer flickers between idle and walking
    /// poses as speed oscillates across the idle threshold.
    pub stride_activity: f32,

    /// Left foot state.
    pub left: FootState,
    /// Right foot state.
    pub right: FootState,

    /// Left hand state.
    pub left_hand: HandState,
    /// Right hand state.
    pub right_hand: HandState,

    /// Current shoulder twist angle (radians, positive = left shoulder forward).
    pub shoulder_twist: f32,
    /// Head tilt angles (x = forward/back pitch, y = left/right roll).
    pub head_tilt: Vector2<f32>,
    /// Head vertical bob offset.
    pub head_bob: f32,

    /// Current pelvis position.
    pub pelvis_position: Point3<f32>,
    /// Current facing direction (horizontal, normalized).
    pub facing: Vector3<f32>,

    /// Whether something is holding the character up, taken from the
    /// `Grounding` component — the Support Set's answer, not the probes'.
    /// Animation reads support; it no longer decides it.
    pub is_grounded: bool,

    /// How far the physics body lies over from upright toward its facing, in
    /// radians, as measured — not as asked for. The rig is built in this
    /// frame (see `BodyFrame`), so it lies down and stands up with the body.
    pub body_pitch: f32,
    /// The figure knocked down, while it is: drawn in the body's own frame,
    /// as it lies, rather than by its facing and pitch.
    pub down: Option<DownFigure>,
    /// The body's velocity relative to whatever carries it.
    pub velocity: Vector3<f32>,
    /// The water's surface over the body, as drawn, if it is in or over any.
    pub water_surface: Option<f32>,
    /// Swim stroke phase in [0, TAU): one full cycle of both arms. Advances
    /// with speed through the water; parameterises arms, kick and roll.
    pub stroke_phase: f32,
    /// How deep the character is wading, in [0, 1]: 0 dry, 1 with the water
    /// at its chest. Eased, so a wave does not jerk the arms.
    pub wade: f32,
    /// Which foot was ahead when the legs last stepped, `1.0` for the left
    /// and `-1.0` for the right: the one a flight's legs hang with ahead, so
    /// a body leaves the ground and comes back to it in the stride it was
    /// in.
    pub air_lead: f32,
    /// A fall into the water still being recovered from.
    pub water_entry: Option<WaterEntry>,
    /// A jump out of the water still driving the body up.
    pub water_exit: Option<WaterExit>,
    /// A landing from the air still being followed through.
    pub landing: Option<LandingSquash>,
    /// A struggle against something that drags the figure along.
    pub struggle: Option<Struggle>,
    /// Throws being played out, oldest first; at most one per hand.
    pub throws: Vec<ThrowGesture>,
    /// The hands' hold on a ledge, while there is one.
    pub hang: Option<Hang>,
    /// An edge the hands will reach along a jump's or a fall's arc: where
    /// each hand will hold, and how soon.
    pub reach_for: Option<([Point3<f32>; 2], f32)>,
}

impl AnimationState {
    /// The frame the rig is built in: the body's own while it lies, else
    /// its facing laid over by its pitch.
    pub fn body_frame(&self) -> BodyFrame {
        self.down
            .map(|down| down.frame)
            .unwrap_or_else(|| BodyFrame::new(self.facing, self.body_pitch))
    }

    /// Create initial state at the given pelvis position.
    pub fn new(pelvis_position: Point3<f32>, leg_length: f32) -> Self {
        let foot_y = pelvis_position.y - leg_length * 0.85;
        let left_foot = Point3::new(pelvis_position.x + 0.12, foot_y, pelvis_position.z);
        let right_foot = Point3::new(pelvis_position.x - 0.12, foot_y, pelvis_position.z);

        // Hands start at rest position (hanging by sides)
        let hand_y = pelvis_position.y + 0.1; // Roughly at hip height initially
        let left_hand = Point3::new(pelvis_position.x + 0.2, hand_y, pelvis_position.z);
        let right_hand = Point3::new(pelvis_position.x - 0.2, hand_y, pelvis_position.z);

        Self {
            stride_phase: 0.0,
            stride_activity: 0.0,

            left: FootState::new(left_foot),
            right: FootState::new(right_foot),

            left_hand: HandState::new(left_hand),
            right_hand: HandState::new(right_hand),

            shoulder_twist: 0.0,
            head_tilt: Vector2::new(0.0, 0.0),
            head_bob: 0.0,

            pelvis_position,
            facing: Vector3::new(0.0, 0.0, 1.0),

            is_grounded: false,

            body_pitch: 0.0,
            down: None,
            velocity: Vector3::zeros(),
            water_surface: None,
            stroke_phase: 0.0,
            wade: 0.0,
            air_lead: 1.0,
            water_entry: None,
            water_exit: None,
            landing: None,
            struggle: None,
            throws: Vec::new(),
            hang: None,
            reach_for: None,
        }
    }
}
