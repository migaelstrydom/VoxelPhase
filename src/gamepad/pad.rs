use std::collections::HashSet;

use nalgebra::Vector2;

/// Tilt below which a stick is at rest: a released stick settles a little off
/// centre.
const STICK_REST: f32 = 0.12;
/// Tilt from which a stick counts as fully over: few reach 1 on a diagonal.
const STICK_FULL: f32 = 0.95;

/// Pull at which a trigger goes down.
const TRIGGER_PRESS: f32 = 0.5;
/// Pull at which a trigger that is down comes up again. Lower than the press,
/// so that a finger resting at either does not flutter.
const TRIGGER_RELEASE: f32 = 0.35;

/// A gamepad's buttons, named by where they are: `South` is a DualSense's
/// cross, `East` its circle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PadButton {
    South,
    East,
    LeftShoulder,
    RightShoulder,
    LeftTrigger,
    RightTrigger,
    DpadUp,
    DpadDown,
    /// A DualSense's options button.
    Menu,
}

/// What a gamepad reports at one moment, as the system gives it.
#[derive(Debug, Clone, Default)]
pub struct PadReading {
    /// Left stick: x right, y away from the player, each in [-1, 1].
    pub left_stick: Vector2<f32>,
    /// Right stick, in the same axes.
    pub right_stick: Vector2<f32>,
    /// Pull of the left trigger, 0 to 1.
    pub left_trigger: f32,
    /// Pull of the right trigger, 0 to 1.
    pub right_trigger: f32,
    /// The buttons held, triggers aside.
    pub buttons: HashSet<PadButton>,
}

/// The gamepad's state this frame, from one reading a frame. At rest when
/// there is none.
#[derive(Debug, Default)]
pub struct Gamepad {
    /// Whether the last update brought a reading.
    present: bool,
    left_stick: Vector2<f32>,
    right_stick: Vector2<f32>,
    /// Buttons down this frame, triggers among them.
    down: HashSet<PadButton>,
    /// Buttons that were down the frame before.
    was_down: HashSet<PadButton>,
}

impl Gamepad {
    /// Take this frame's reading. `None` (no gamepad, or not ours to read)
    /// lets go of everything, so what was held is reported released.
    ///
    /// What the first reading after none finds held was pressed for something
    /// else (another window, the room before a restart): it is held, but not
    /// just pressed.
    pub fn update(&mut self, reading: Option<PadReading>) {
        let was_present = std::mem::replace(&mut self.present, reading.is_some());
        let reading = reading.unwrap_or_default();
        self.was_down = std::mem::take(&mut self.down);
        self.down = reading.buttons;
        for (trigger, pull) in [
            (PadButton::LeftTrigger, reading.left_trigger),
            (PadButton::RightTrigger, reading.right_trigger),
        ] {
            if trigger_down(self.was_down.contains(&trigger), pull) {
                self.down.insert(trigger);
            }
        }
        if self.present && !was_present {
            self.was_down.clone_from(&self.down);
        }
        self.left_stick = shape_stick(reading.left_stick);
        self.right_stick = shape_stick(reading.right_stick);
    }

    /// Left stick, at most unit length: x right, y away from the player.
    pub fn left_stick(&self) -> Vector2<f32> {
        self.left_stick
    }

    /// Right stick, in the same axes.
    pub fn right_stick(&self) -> Vector2<f32> {
        self.right_stick
    }

    pub fn is_pressed(&self, button: PadButton) -> bool {
        self.down.contains(&button)
    }

    pub fn is_just_pressed(&self, button: PadButton) -> bool {
        self.down.contains(&button) && !self.was_down.contains(&button)
    }

    pub fn is_just_released(&self, button: PadButton) -> bool {
        !self.down.contains(&button) && self.was_down.contains(&button)
    }
}

/// A stick's tilt with its slack taken out: nothing at rest, growing from
/// zero past it, and one when fully over. Judged on the tilt's length, so the
/// direction is kept.
fn shape_stick(raw: Vector2<f32>) -> Vector2<f32> {
    let tilt = raw.norm();
    if tilt <= STICK_REST {
        return Vector2::zeros();
    }
    let shaped = ((tilt - STICK_REST) / (STICK_FULL - STICK_REST)).min(1.0);
    raw * (shaped / tilt)
}

fn trigger_down(was_down: bool, pull: f32) -> bool {
    pull >= if was_down {
        TRIGGER_RELEASE
    } else {
        TRIGGER_PRESS
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A gamepad connected and at rest.
    fn at_rest() -> Gamepad {
        let mut pad = Gamepad::default();
        pad.update(Some(PadReading::default()));
        pad
    }

    fn holding(button: PadButton) -> Option<PadReading> {
        Some(PadReading {
            buttons: HashSet::from([button]),
            ..PadReading::default()
        })
    }

    fn pulling(right_trigger: f32) -> Option<PadReading> {
        Some(PadReading {
            right_trigger,
            ..PadReading::default()
        })
    }

    #[test]
    fn a_held_button_is_just_pressed_for_one_frame() {
        let mut pad = at_rest();
        pad.update(holding(PadButton::South));
        assert!(pad.is_just_pressed(PadButton::South));
        pad.update(holding(PadButton::South));
        assert!(pad.is_pressed(PadButton::South));
        assert!(!pad.is_just_pressed(PadButton::South));
    }

    /// Switched off, or the window left, mid-hold.
    #[test]
    fn a_lost_gamepad_lets_go_of_what_it_held() {
        let mut pad = at_rest();
        pad.update(Some(PadReading {
            left_stick: Vector2::new(0.0, 1.0),
            left_trigger: 1.0,
            ..PadReading::default()
        }));
        assert!(pad.is_pressed(PadButton::LeftTrigger));

        pad.update(None);
        assert!(pad.is_just_released(PadButton::LeftTrigger));
        assert_eq!(pad.left_stick(), Vector2::zeros());
    }

    /// Coming back to the window with a trigger pulled must not throw, nor
    /// options held through a restart begin another.
    #[test]
    fn what_is_held_when_the_gamepad_comes_back_is_not_a_press() {
        let mut pad = at_rest();
        pad.update(None);
        pad.update(pulling(1.0));
        assert!(pad.is_pressed(PadButton::RightTrigger));
        assert!(!pad.is_just_pressed(PadButton::RightTrigger));

        pad.update(pulling(0.0));
        pad.update(pulling(1.0));
        assert!(pad.is_just_pressed(PadButton::RightTrigger));
    }

    #[test]
    fn a_trigger_held_near_its_press_point_is_pressed_once() {
        let mut pad = at_rest();
        let presses = [0.0, 0.51, 0.48, 0.52, 0.47, 0.53]
            .into_iter()
            .filter(|&pull| {
                pad.update(pulling(pull));
                pad.is_just_pressed(PadButton::RightTrigger)
            })
            .count();
        assert_eq!(presses, 1);
        pad.update(pulling(0.2));
        assert!(pad.is_just_released(PadButton::RightTrigger));
    }

    #[test]
    fn a_stick_is_still_at_rest_and_never_past_full() {
        assert_eq!(shape_stick(Vector2::new(0.08, -0.08)), Vector2::zeros());
        let corner = shape_stick(Vector2::new(1.0, 1.0));
        assert!((corner.norm() - 1.0).abs() < 1.0e-6);
        assert!((corner.x - corner.y).abs() < 1.0e-6);
    }

    #[test]
    fn a_stick_grows_from_nothing_as_it_leaves_rest() {
        let just_past = shape_stick(Vector2::new(STICK_REST + 0.01, 0.0)).norm();
        assert!(just_past > 0.0 && just_past < 0.02);
        let half = shape_stick(Vector2::new(0.0, 0.5)).norm();
        assert!(half > 0.3 && half < 0.6);
    }
}
