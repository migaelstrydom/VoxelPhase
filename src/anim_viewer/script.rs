//! What the character is asked to do, and when.
//!
//! A script is a list of beats, each holding one steady intent for a duration.
//! It is written in exactly the vocabulary `CharacterIntent` uses — a direction
//! and three modifier flags — because that is the seam the game drives the
//! character through. Scripting anything richer would be scripting something
//! the player cannot express.
//!
//! One beat is richer: `Beat::boat` says what is to be done and not how, for
//! what floats lies wherever the water has left it, and no steady intent
//! finds it. What comes of it each frame is an intent like any other.
//!
//! Transitions are not a beat type. A transition is what happens *between* two
//! beats, and the animator sees the same edge it would see from a keyboard.

use nalgebra::{Point3, Vector3};

/// What a beat may wait for, so that a script keeps time with a level whose
/// platforms run to their own.
#[derive(Clone, Copy, Debug)]
pub enum Cue {
    /// A moving platform bound for `stop`, a waypoint of its route, has `away`
    /// metres still to go. A beat that begins later than that waits for it to
    /// come round again.
    PlatformDue { stop: Point3<f32>, away: f32 },
    /// A moving platform bound for `stop` has `within` metres to go at most: it
    /// is coming in, or lies against what stops it short of there.
    PlatformIn { stop: Point3<f32>, within: f32 },
    /// The level's solids have all been taken.
    SolidsTaken,
    /// Something has caught hold of the character and drags it.
    Caught,
    /// The front of a ring of shock has `within` metres to go at most to the
    /// character.
    Shock { within: f32 },
    /// The character has come as far as this place, along the way the beat
    /// sends it.
    AsFarAs(Point3<f32>),
    /// The character has come `within` this far of the place, m, height left
    /// out: for one who stands on what carries them.
    Near { place: Point3<f32>, within: f32 },
}

/// One steady intent, held for `duration`, or until its cue if it has one and
/// that comes sooner.
#[derive(Clone, Debug)]
pub struct Beat {
    /// Appears in the report and on filmstrip captions. Keep it one word.
    pub label: &'static str,
    pub duration: f32,
    /// Desired direction of travel in world space. Zero means "stand".
    pub direction: Vector3<f32>,
    pub sprint: bool,
    pub crouch: bool,
    /// Press jump on the first frame of this beat.
    pub jump: bool,
    /// Press throw on the first frame of this beat.
    pub throw: bool,
    /// Where to throw, if not where the character faces.
    pub aim: Option<Vector3<f32>>,
    /// Rotate `direction` about Y at this rate, in radians per second. Turns a
    /// straight walk into a circle without needing a per-frame script.
    pub turn_rate: f32,
    /// Take off on the first frame of this beat as a traversal plan's hop
    /// does: `(speed, climb)` along `direction` and up, in m/s.
    pub planned_hop: Option<(f32, f32)>,
    /// Lasts as long as it says whoever plays it ([`Script::paced`]).
    pub timed: bool,
    /// Hold grab through this beat: pressed on its first frame unless the
    /// beat before held it too, released when a beat that does not follows.
    pub grab: bool,
    /// Ends the beat when it comes, `duration` being the longest it waits. It
    /// takes a level to give one: only the character_viewer's pilot looks.
    pub until: Option<Cue>,
    /// Something afloat to get onto, and off at a solid, in place of
    /// `direction` and `jump`: where it lies as the level begins, by which it
    /// is known. It takes a level to have any: only the character_viewer does
    /// it.
    pub craft: Option<Point3<f32>>,
}

impl Beat {
    /// Stand still for `duration`.
    pub fn stand(duration: f32) -> Self {
        Self {
            label: "stand",
            duration,
            direction: Vector3::zeros(),
            sprint: false,
            crouch: false,
            jump: false,
            throw: false,
            aim: None,
            turn_rate: 0.0,
            planned_hop: None,
            timed: false,
            grab: false,
            until: None,
            craft: None,
        }
    }

    /// Get onto the `craft` that lies there as the level begins, wherever it has
    /// drifted by now, and leap off it at the nearest solid, over and over for
    /// `duration`.
    pub fn boat(duration: f32, craft: Point3<f32>) -> Self {
        Self {
            label: "boat",
            craft: Some(craft),
            ..Self::stand(duration)
        }
    }

    /// Walk in +x for `duration`.
    pub fn walk(duration: f32) -> Self {
        Self {
            label: "walk",
            ..Self::stand(duration)
        }
        .towards(Vector3::x())
    }

    pub fn run(duration: f32) -> Self {
        Self {
            label: "run",
            sprint: true,
            ..Self::walk(duration)
        }
    }

    pub fn crouch_walk(duration: f32) -> Self {
        Self {
            label: "crouch",
            crouch: true,
            ..Self::walk(duration)
        }
    }

    pub fn crouch_still(duration: f32) -> Self {
        Self {
            label: "crouch_idle",
            crouch: true,
            ..Self::stand(duration)
        }
    }

    /// Jump on the first frame, holding whatever this beat's direction is.
    pub fn jump(duration: f32) -> Self {
        Self {
            label: "jump",
            jump: true,
            ..Self::walk(duration)
        }
    }

    /// Jump on the first frame from where it stands, and stand.
    pub fn hop(duration: f32) -> Self {
        Self {
            label: "hop",
            jump: true,
            ..Self::stand(duration)
        }
    }

    /// Throw on the first frame of this beat, whatever else it is doing.
    pub fn throwing(mut self) -> Self {
        self.throw = true;
        self
    }

    /// Throw on the first frame of this beat, toward `aim`.
    pub fn throwing_at(mut self, aim: Vector3<f32>) -> Self {
        self.throw = true;
        self.aim = Some(aim);
        self
    }

    /// Hold grab through this beat.
    pub fn grabbing(mut self) -> Self {
        self.grab = true;
        self
    }

    /// Keep this beat's seconds however fast the body walks: it swims, or
    /// hangs from a ledge, or its load sets the pace.
    pub fn timed(mut self) -> Self {
        self.timed = true;
        self
    }

    /// End this beat on `cue`, and at its duration if that never comes.
    pub fn until(mut self, cue: Cue) -> Self {
        self.until = Some(cue);
        self
    }

    pub fn towards(mut self, direction: Vector3<f32>) -> Self {
        self.direction = direction;
        self
    }

    pub fn turning(mut self, radians_per_second: f32) -> Self {
        self.turn_rate = radians_per_second;
        self
    }

    /// Take off as a planned hop at `speed` with `climb`, in m/s, on the
    /// beat's first frame.
    pub fn hopping(mut self, speed: f32, climb: f32) -> Self {
        self.planned_hop = Some((speed, climb));
        self
    }

    pub fn named(mut self, label: &'static str) -> Self {
        self.label = label;
        self
    }
}

/// The walk and the run, m/s, that scripts state their beats' seconds for.
const WRITTEN_FOR: (f32, f32) = (5.0, 8.0);

/// A whole scenario's worth of intent.
#[derive(Clone, Debug, Default)]
pub struct Script {
    pub beats: Vec<Beat>,
}

impl Script {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn then(mut self, beat: Beat) -> Self {
        self.beats.push(beat);
        self
    }

    pub fn duration(&self) -> f32 {
        self.beats.iter().map(|b| b.duration).sum()
    }

    /// This script for a body that walks at `walk` and runs at `run`, m/s:
    /// each beat it covers ground in lasts as long as the same ground takes
    /// it, and turns as far, as it did the body it was written for
    /// ([`WRITTEN_FOR`]). In the air, crouched and standing, the time is what
    /// counts, and stays.
    pub fn paced(mut self, walk: f32, run: f32) -> Self {
        for beat in &mut self.beats {
            let covers_ground = beat.direction != Vector3::zeros() && !beat.jump && !beat.crouch;
            if covers_ground && !beat.timed && beat.planned_hop.is_none() {
                let longer = if beat.sprint {
                    WRITTEN_FOR.1 / run
                } else {
                    WRITTEN_FOR.0 / walk
                };
                beat.duration *= longer;
                beat.turn_rate /= longer;
            }
        }
        self
    }

    /// The beat running at `time`, and whether this is its first frame.
    ///
    /// Returns `None` past the end of the script, which is how the driver knows
    /// to stop.
    pub fn at(&self, time: f32, dt: f32) -> Option<(&Beat, bool)> {
        let mut start = 0.0;
        for beat in &self.beats {
            let end = start + beat.duration;
            if time < end {
                return Some((beat, time - start < dt));
            }
            start = end;
        }
        None
    }

    /// How long the beat running at `time` has still to run, s.
    pub fn left(&self, time: f32) -> f32 {
        let mut end = 0.0;
        for beat in &self.beats {
            end += beat.duration;
            if time < end {
                return end - time;
            }
        }
        0.0
    }
}

#[cfg(test)]
mod tests {
    /// Paced for a slower body, a beat on the ground covers the same ground
    /// and turns as far, and a jump lasts as long as it did.
    #[test]
    fn a_paced_script_covers_the_same_ground() {
        let script = Script::new()
            .then(Beat::walk(2.0).turning(0.5))
            .then(Beat::run(1.0))
            .then(Beat::jump(1.2))
            .then(Beat::walk(3.0).timed());
        let paced = script.paced(2.5, 4.0);
        let seconds: Vec<f32> = paced.beats.iter().map(|beat| beat.duration).collect();
        assert_eq!(seconds, [4.0, 2.0, 1.2, 3.0]);
        assert_eq!(paced.beats[0].turn_rate, 0.25);
    }

    use super::*;

    #[test]
    fn beats_run_in_order_and_report_their_first_frame() {
        let script = Script::new()
            .then(Beat::stand(0.5))
            .then(Beat::walk(1.0))
            .then(Beat::run(0.5));
        let dt = 1.0 / 60.0;

        assert_eq!(script.at(0.0, dt).unwrap().0.label, "stand");
        assert!(script.at(0.0, dt).unwrap().1, "t=0 is a beat's first frame");
        assert!(!script.at(0.25, dt).unwrap().1);
        assert_eq!(script.at(0.6, dt).unwrap().0.label, "walk");
        assert!(script.at(1.5, dt).unwrap().1, "the run beat starts at 1.5");
        assert!(
            script.at(2.1, dt).is_none(),
            "past the end the script stops"
        );
        assert!((script.duration() - 2.0).abs() < 1e-6);
    }
}
