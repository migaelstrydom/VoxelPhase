use super::{InputState, PadButton};
use nalgebra::Vector2;
use specs::{ReadExpect, System, Write};
use winit::event::MouseButton;
use winit::keyboard::KeyCode;

/// The gamepad's bindings, named as on a DualSense: cross jumps, L1 sprints,
/// R1 or circle crouches, L2 grabs and R2 throws. What is held while steering
/// the camera is on the shoulders, as the right thumb is on its stick.
const JUMP: PadButton = PadButton::South;
const SPRINT: PadButton = PadButton::LeftShoulder;
const CROUCH: [PadButton; 2] = [PadButton::RightShoulder, PadButton::East];
const GRAB: PadButton = PadButton::LeftTrigger;
const THROW: PadButton = PadButton::RightTrigger;

/// High-level gameplay actions derived from raw input.
/// This decouples game logic from specific key bindings.
#[derive(Debug, Default, Clone)]
pub struct GameplayActions {
    /// Where to move relative to the camera, at most unit length: x to its
    /// right, y away from it. A key asks for full speed, a stick for as much
    /// as it is tilted.
    pub movement: Vector2<f32>,

    /// Crouch modifier held (LCtrl). Slows ground movement; wins over sprint.
    pub crouch_held: bool,
    /// Crouch just pressed this frame (used to gate long-jump via crouch buffer).
    pub crouch_just_pressed: bool,
    /// Sprint modifier held (LShift). Speeds up ground movement.
    pub sprint_held: bool,

    /// Jump (just pressed this frame)
    pub jump: bool,
    /// Jump key held this frame (used to decide cutoff on buffered jumps).
    pub jump_held: bool,
    /// Jump key released this frame (triggers variable-height jump cutoff).
    pub jump_released: bool,

    /// Camera look delta (mouse movement)
    pub camera_delta: (f32, f32),
    /// Camera look rate as a stick's tilt, at most unit length: x right, y up.
    pub camera_stick: Vector2<f32>,

    /// Zoom camera in (E key)
    pub zoom_in: bool,
    /// Zoom camera out (Q key)
    pub zoom_out: bool,

    /// Throw action (just pressed this frame). Context-dependent: grab-throw
    /// if holding an object, grenade throw otherwise.
    pub throw: bool,

    /// Grab button held this frame.
    pub grab_held: bool,
    /// Grab button just pressed this frame.
    pub grab_just_pressed: bool,
    /// Grab button just released this frame.
    pub grab_just_released: bool,

    /// Put the room back as it began (just pressed this frame).
    pub restart_room: bool,
}

impl GameplayActions {
    /// Convert raw input state to gameplay actions.
    /// This adapter maps keyboard, mouse and gamepad inputs to game-specific
    /// actions; any of them may be used at any time.
    pub fn from_input_state(input: &InputState) -> Self {
        let pad = input.gamepad();
        Self {
            movement: movement(input),

            // Jump - Space, or cross
            jump: input.is_key_just_pressed(KeyCode::Space) || pad.is_just_pressed(JUMP),
            jump_held: input.is_key_pressed(KeyCode::Space) || pad.is_pressed(JUMP),
            jump_released: input.is_key_just_released(KeyCode::Space) || pad.is_just_released(JUMP),

            // Gait modifiers - LCtrl and LShift, or R1/circle and L1
            crouch_held: input.is_key_pressed(KeyCode::ControlLeft)
                || CROUCH.iter().any(|&button| pad.is_pressed(button)),
            crouch_just_pressed: input.is_key_just_pressed(KeyCode::ControlLeft)
                || CROUCH.iter().any(|&button| pad.is_just_pressed(button)),
            sprint_held: input.is_key_pressed(KeyCode::ShiftLeft) || pad.is_pressed(SPRINT),

            // Camera control - mouse and E/Q, or right stick and d-pad
            camera_delta: input.mouse_delta(),
            camera_stick: pad.right_stick(),
            zoom_in: input.is_key_pressed(KeyCode::KeyE) || pad.is_pressed(PadButton::DpadUp),
            zoom_out: input.is_key_pressed(KeyCode::KeyQ) || pad.is_pressed(PadButton::DpadDown),

            // Throw - left mouse button, or R2
            throw: (input.is_mouse_button_just_pressed(MouseButton::Left)
                && input.is_mouse_captured())
                || pad.is_just_pressed(THROW),

            // Grab - right mouse button, or L2
            grab_held: (input.is_mouse_button_pressed(MouseButton::Right)
                && input.is_mouse_captured())
                || pad.is_pressed(GRAB),
            grab_just_pressed: (input.is_mouse_button_just_pressed(MouseButton::Right)
                && input.is_mouse_captured())
                || pad.is_just_pressed(GRAB),
            grab_just_released: input.is_mouse_button_just_released(MouseButton::Right)
                || pad.is_just_released(GRAB),

            // Restart - R, or options
            restart_room: input.is_key_just_pressed(KeyCode::KeyR)
                || pad.is_just_pressed(PadButton::Menu),
        }
    }
}

/// Movement asked for by W/A/S/D or the arrow keys and the left stick
/// together, no longer than a stick held over: a diagonal is no faster.
fn movement(input: &InputState) -> Vector2<f32> {
    let axis = |towards: [KeyCode; 2], away: [KeyCode; 2]| {
        let held = |keys: [KeyCode; 2]| keys.iter().any(|&key| input.is_key_pressed(key));
        f32::from(i8::from(held(towards)) - i8::from(held(away)))
    };
    let keys = Vector2::new(
        axis(
            [KeyCode::KeyD, KeyCode::ArrowRight],
            [KeyCode::KeyA, KeyCode::ArrowLeft],
        ),
        axis(
            [KeyCode::KeyW, KeyCode::ArrowUp],
            [KeyCode::KeyS, KeyCode::ArrowDown],
        ),
    );
    (keys + input.gamepad().left_stick()).cap_magnitude(1.0)
}

/// System that converts InputState to GameplayActions each frame.
/// This runs early in the frame so all other systems can read the GameplayActions resource.
pub struct InputActionSystem;

impl<'a> System<'a> for InputActionSystem {
    type SystemData = (ReadExpect<'a, InputState>, Write<'a, GameplayActions>);

    fn run(&mut self, (input, mut actions): Self::SystemData) {
        *actions = GameplayActions::from_input_state(&input);
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use winit::event::ElementState;

    use super::super::PadReading;
    use super::*;

    fn with_pad(reading: PadReading) -> GameplayActions {
        let mut input = InputState::new();
        input.update_gamepad(Some(reading));
        GameplayActions::from_input_state(&input)
    }

    #[test]
    fn a_stick_half_over_asks_for_less_than_a_key() {
        let mut input = InputState::new();
        input.handle_keyboard_input(KeyCode::KeyW, ElementState::Pressed);
        let key = GameplayActions::from_input_state(&input).movement;
        assert_eq!(key, Vector2::new(0.0, 1.0));

        let stick = with_pad(PadReading {
            left_stick: Vector2::new(0.0, 0.5),
            ..PadReading::default()
        })
        .movement;
        assert!(stick.y > 0.2 && stick.y < 0.8, "{stick}");
    }

    #[test]
    fn keys_and_stick_together_are_no_faster_than_either() {
        let mut input = InputState::new();
        input.handle_keyboard_input(KeyCode::KeyW, ElementState::Pressed);
        input.handle_keyboard_input(KeyCode::KeyD, ElementState::Pressed);
        input.update_gamepad(Some(PadReading {
            left_stick: Vector2::new(0.0, 1.0),
            ..PadReading::default()
        }));
        let movement = GameplayActions::from_input_state(&input).movement;
        assert!((movement.norm() - 1.0).abs() < 1.0e-6);
    }

    /// The mouse's buttons act only while it is captured; the gamepad's do
    /// not wait for that.
    #[test]
    fn the_gamepad_plays_without_the_mouse_captured() {
        let actions = with_pad(PadReading {
            left_trigger: 1.0,
            right_trigger: 1.0,
            buttons: HashSet::from([PadButton::South]),
            ..PadReading::default()
        });
        assert!(actions.grab_held && actions.grab_just_pressed);
        assert!(actions.throw && actions.jump);
    }
}
