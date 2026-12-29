//! A brain that reads a script: the character_viewer's stand-in for the
//! keyboard.

use nalgebra::Vector3;

use crate::anim_viewer::{Beat, Cue, Script};
use crate::character::{CharacterIntent, PlannedTakeoff};

/// Turns a script into one `CharacterIntent` per frame.
///
/// It fills exactly what `PlayerInputSystem` fills, edges included, so the
/// character is driven through the same seam a creature's brain uses and the
/// systems downstream cannot tell it from a player.
///
/// A beat that waits for a [`Cue`] is cut short when it comes, and the rest of
/// the script moves up:
///
/// ```text
///   run time     ├── throw ──┤── wait ─┤── walk ──┤
///   script time  ├── throw ──┤── wait ─┼ skipped ─┤── walk ──┤
/// ```
pub struct Pilot<'a> {
    script: &'a Script,
    /// Accumulated rotation of a turning beat's direction, in radians.
    turn: f32,
    previous: Option<&'a Beat>,
    /// Script time the cues so far have cut out, s.
    skipped: f32,
    /// Whether the cue of the beat the frame before belonged to has come.
    came: bool,
    /// The beats that ran out before their cue came.
    missed: Vec<&'a Beat>,
}

impl<'a> Pilot<'a> {
    pub fn new(script: &'a Script) -> Self {
        Self {
            script,
            turn: 0.0,
            previous: None,
            skipped: 0.0,
            came: false,
            missed: Vec::new(),
        }
    }

    /// The beats so far that waited for a cue as long as they could, and went
    /// on without it.
    pub fn missed(&self) -> &[&'a Beat] {
        &self.missed
    }

    /// How far into the script the run is at `time`, s.
    pub fn script_time(&self, time: f32) -> f32 {
        time + self.skipped
    }

    /// The intent for the frame at `time`, and the beat it belongs to. `None`
    /// once the script has run out. `given` says whether a beat's cue has
    /// come; a beat runs for a frame at least, so that what it presses is
    /// pressed.
    pub fn intent(
        &mut self,
        time: f32,
        dt: f32,
        given: impl Fn(&Beat, Cue) -> bool,
    ) -> Option<(CharacterIntent, &'a Beat)> {
        let mut running = self.running(time, dt);
        // Rounding may leave a beat running a frame after its cue has come.
        let waiting = self
            .previous
            .filter(|beat| beat.until.is_some() && !self.came);
        if let Some(waiting) = waiting {
            if !running.is_some_and(|beat| std::ptr::eq(beat, waiting)) {
                self.missed.push(waiting);
            } else if waiting.until.is_some_and(|cue| given(waiting, cue)) {
                self.came = true;
                self.skipped += self.script.left(self.script_time(time));
                running = self.running(time, dt);
            }
        }
        if running.is_none() {
            self.previous = None;
        }
        let beat = running?;
        let first_frame = !self.begun(beat);
        self.came &= !first_frame;
        self.turn += beat.turn_rate * dt;
        let was_crouching = self.previous.map_or(false, |b| b.crouch);
        let was_jumping = self.previous.map_or(false, |b| b.jump);
        let released = was_jumping && (first_frame && !beat.jump);
        let was_grabbing = self.previous.map_or(false, |b| b.grab);
        self.previous = Some(beat);

        let direction = rotate_y(beat.direction, self.turn);
        let takeoff = beat
            .planned_hop
            .filter(|_| first_frame)
            .map(|(speed, climb)| PlannedTakeoff {
                planar: direction.normalize() * speed,
                climb: Some(climb),
                landing: None,
            });
        let intent = CharacterIntent {
            direction,
            jump: beat.jump && first_frame,
            jump_held: beat.jump,
            jump_released: released,
            crouch: beat.crouch,
            crouch_just_pressed: beat.crouch && !was_crouching,
            sprint: beat.sprint,
            throw: beat.throw && first_frame,
            aim: beat.aim,
            grab_held: beat.grab,
            grab_just_pressed: beat.grab && !was_grabbing,
            grab_just_released: was_grabbing && !beat.grab,
            takeoff,
            ..Default::default()
        };
        Some((intent, beat))
    }

    /// The beat the script has reached at `time`.
    fn running(&self, time: f32, dt: f32) -> Option<&'a Beat> {
        let script = self.script;
        script.at(self.script_time(time), dt).map(|(beat, _)| beat)
    }

    /// Whether `beat` is the one the frame before belonged to.
    fn begun(&self, beat: &Beat) -> bool {
        self.previous
            .is_some_and(|previous| std::ptr::eq(previous, beat))
    }
}

/// Rotate a horizontal direction about +y.
fn rotate_y(direction: Vector3<f32>, angle: f32) -> Vector3<f32> {
    let (sin, cos) = angle.sin_cos();
    Vector3::new(
        direction.x * cos + direction.z * sin,
        direction.y,
        -direction.x * sin + direction.z * cos,
    )
}

#[cfg(test)]
mod tests {
    use nalgebra::Point3;

    use super::*;

    const DT: f32 = 1.0 / 60.0;

    /// The beats a script that waits five seconds at most, then throws, runs
    /// through if its cue comes at `cue_at`, with how many frames each had and
    /// how many of them pressed throw; and those that missed their cue.
    fn played(cue_at: f32) -> (Vec<(&'static str, usize, usize)>, Vec<&'static str>) {
        let cue = Cue::AsFarAs(Point3::origin());
        let script = Script::new()
            .then(Beat::stand(1.0).named("before"))
            .then(Beat::stand(5.0).named("wait").until(cue))
            .then(Beat::stand(1.0).named("throw").throwing());
        let mut pilot = Pilot::new(&script);
        let mut beats: Vec<(&'static str, usize, usize)> = Vec::new();
        for frame in 0.. {
            let time = frame as f32 * DT;
            let Some((intent, beat)) = pilot.intent(time, DT, |_, _| time >= cue_at) else {
                break;
            };
            if beats.last().map_or(true, |last| last.0 != beat.label) {
                beats.push((beat.label, 0, 0));
            }
            let last = beats.last_mut().expect("a beat was just pushed");
            last.1 += 1;
            last.2 += usize::from(intent.throw);
        }
        (beats, pilot.missed().iter().map(|b| b.label).collect())
    }

    #[test]
    fn a_beat_waits_for_its_cue_and_no_longer_than_its_duration() {
        for (cue_at, waited, late) in [
            (0.0, 0.0, vec![]),
            (3.0, 2.0, vec![]),
            (99.0, 5.0, vec!["wait"]),
        ] {
            let (beats, missed) = played(cue_at);
            assert_eq!(missed, late, "cue at {cue_at} s");
            let labels: Vec<&str> = beats.iter().map(|beat| beat.0).collect();
            assert_eq!(labels, ["before", "wait", "throw"], "cue at {cue_at} s");
            let expected = [1.0, waited, 1.0];
            for ((label, frames, _), seconds) in beats.iter().zip(expected) {
                let ran = *frames as f32 * DT;
                assert!(
                    (ran - seconds).abs() < 2.5 * DT,
                    "cue at {cue_at} s: {label} ran {ran} s"
                );
            }
            assert_eq!(beats[2].2, 1, "it throws once");
        }
    }

    #[test]
    fn a_cue_that_comes_is_never_counted_as_missed() {
        for frame in 65..340 {
            let cue_at = frame as f32 * DT;
            assert!(played(cue_at).1.is_empty(), "cue at {cue_at} s");
        }
    }
}
