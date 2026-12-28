//! What each part of the gamepad does.

use nalgebra::Vector2;
use specs::{ReadExpect, System, Write};

use crate::input::GameplayActions;
use crate::time::Time;

use super::{Gamepad, PadButton};

const JUMP: PadButton = PadButton::South;
// What is held while steering the camera is on the shoulders, as the right
// thumb is on its stick.
const SPRINT: PadButton = PadButton::LeftShoulder;
const CROUCH: [PadButton; 2] = [PadButton::RightShoulder, PadButton::East];
const GRAB: PadButton = PadButton::LeftTrigger;
const THROW: PadButton = PadButton::RightTrigger;
const ZOOM_IN: PadButton = PadButton::DpadUp;
const ZOOM_OUT: PadButton = PadButton::DpadDown;
const RESTART_ROOM: PadButton = PadButton::Menu;

/// How fast the right stick held fully over turns the camera, sideways and up
/// or down, as the mouse motion that would turn it so: pixels per second. At
/// the camera's default sensitivity, 2.8 and 1.8 radians per second.
const LOOK_SPEED: Vector2<f32> = Vector2::new(933.0, 600.0);

/// Adds what the gamepad asks for to the frame's `GameplayActions`. Runs
/// after `InputActionSystem`, which writes them afresh from the keyboard and
/// mouse, and before anything reads them.
pub struct GamepadSystem;

impl<'a> System<'a> for GamepadSystem {
    type SystemData = (
        // Written by the app loop, not here: `Write` has the dispatcher's
        // setup create it.
        Write<'a, Gamepad>,
        ReadExpect<'a, Time>,
        Write<'a, GameplayActions>,
    );

    fn run(&mut self, (pad, time, mut actions): Self::SystemData) {
        add_to(&mut actions, &pad, time.delta_seconds());
    }
}

fn add_to(actions: &mut GameplayActions, pad: &Gamepad, dt: f32) {
    actions.movement = (actions.movement + pad.left_stick()).cap_magnitude(1.0);
    let look = look_motion(pad.right_stick(), dt);
    actions.camera_delta.0 += look.x;
    actions.camera_delta.1 += look.y;

    actions.jump |= pad.is_just_pressed(JUMP);
    actions.jump_held |= pad.is_pressed(JUMP);
    actions.jump_released |= pad.is_just_released(JUMP);

    actions.sprint_held |= pad.is_pressed(SPRINT);
    actions.crouch_held |= CROUCH.iter().any(|&button| pad.is_pressed(button));
    actions.crouch_just_pressed |= CROUCH.iter().any(|&button| pad.is_just_pressed(button));

    actions.throw |= pad.is_just_pressed(THROW);
    actions.grab_held |= pad.is_pressed(GRAB);
    actions.grab_just_pressed |= pad.is_just_pressed(GRAB);
    actions.grab_just_released |= pad.is_just_released(GRAB);

    actions.zoom_in |= pad.is_pressed(ZOOM_IN);
    actions.zoom_out |= pad.is_pressed(ZOOM_OUT);
    actions.restart_room |= pad.is_just_pressed(RESTART_ROOM);
}

/// The mouse motion that a stick tilted by `tilt` for `dt` stands for (y down,
/// as the mouse's is). It grows as the square of the tilt, so that a small one
/// aims finely.
fn look_motion(tilt: Vector2<f32>, dt: f32) -> Vector2<f32> {
    let down = Vector2::new(tilt.x, -tilt.y);
    (down * tilt.norm()).component_mul(&LOOK_SPEED) * dt
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::super::PadReading;
    use super::*;

    const DT: f32 = 1.0 / 60.0;

    /// A gamepad connected at rest, and then in the state of `reading`.
    fn pad(reading: PadReading) -> Gamepad {
        let mut pad = Gamepad::default();
        pad.update(Some(PadReading::default()));
        pad.update(Some(reading));
        pad
    }

    #[test]
    fn a_stick_part_way_over_asks_for_part_of_the_speed() {
        let mut actions = GameplayActions::default();
        let half = PadReading {
            left_stick: Vector2::new(0.0, 0.5),
            ..PadReading::default()
        };
        add_to(&mut actions, &pad(half), DT);
        let forward = actions.movement.y;
        assert!(forward > 0.2 && forward < 0.8, "{forward}");
    }

    #[test]
    fn keys_and_stick_together_are_no_faster_than_either() {
        let mut actions = GameplayActions {
            movement: Vector2::new(1.0, 0.0),
            ..GameplayActions::default()
        };
        let forward = PadReading {
            left_stick: Vector2::new(0.0, 1.0),
            ..PadReading::default()
        };
        add_to(&mut actions, &pad(forward), DT);
        assert!((actions.movement.norm() - 1.0).abs() < 1.0e-6);
    }

    #[test]
    fn pushing_the_stick_up_looks_up_as_the_mouse_does() {
        let mut actions = GameplayActions::default();
        let up = PadReading {
            right_stick: Vector2::new(0.0, 1.0),
            ..PadReading::default()
        };
        add_to(&mut actions, &pad(up), DT);
        assert_eq!(actions.camera_delta.0, 0.0);
        assert!(actions.camera_delta.1 < 0.0);
    }

    #[test]
    fn a_gamepad_at_rest_leaves_the_keyboard_and_mouse_alone() {
        let mut actions = GameplayActions {
            movement: Vector2::new(0.0, 1.0),
            camera_delta: (3.0, -2.0),
            jump: true,
            grab_held: true,
            ..GameplayActions::default()
        };
        let asked = format!("{actions:?}");
        add_to(&mut actions, &Gamepad::default(), DT);
        assert_eq!(format!("{actions:?}"), asked);
    }

    #[test]
    fn buttons_and_triggers_reach_their_actions() {
        let mut actions = GameplayActions::default();
        let held = PadReading {
            left_trigger: 1.0,
            right_trigger: 1.0,
            buttons: HashSet::from([PadButton::South, PadButton::East]),
            ..PadReading::default()
        };
        add_to(&mut actions, &pad(held), DT);
        assert!(actions.grab_held && actions.grab_just_pressed && actions.throw);
        assert!(actions.jump && actions.crouch_just_pressed);
        assert!(!actions.restart_room);
    }
}
