use super::InputState;
use nalgebra::Vector2;
use specs::{ReadExpect, System, Write};
use winit::event::MouseButton;
use winit::keyboard::KeyCode;

/// High-level gameplay actions derived from raw input.
/// This decouples game logic from specific key bindings.
#[derive(Debug, Default, Clone)]
pub struct GameplayActions {
    /// Where to move relative to the camera, at most unit length: x to its
    /// right, y away from it. Its length is the share of full speed asked for.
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
    /// This adapter maps keyboard/mouse inputs to game-specific actions.
    pub fn from_input_state(input: &InputState) -> Self {
        Self {
            movement: movement(input),

            // Jump - Space only (right-click freed for grab)
            jump: input.is_key_just_pressed(KeyCode::Space),
            jump_held: input.is_key_pressed(KeyCode::Space),
            jump_released: input.is_key_just_released(KeyCode::Space),

            // Gait modifiers
            crouch_held: input.is_key_pressed(KeyCode::ControlLeft),
            crouch_just_pressed: input.is_key_just_pressed(KeyCode::ControlLeft),
            sprint_held: input.is_key_pressed(KeyCode::ShiftLeft),

            // Camera control
            camera_delta: input.mouse_delta(),
            zoom_in: input.is_key_pressed(KeyCode::KeyE),
            zoom_out: input.is_key_pressed(KeyCode::KeyQ),

            // Combat actions
            throw: input.is_mouse_button_just_pressed(MouseButton::Left)
                && input.is_mouse_captured(),

            // Grab - Right mouse button
            grab_held: input.is_mouse_button_pressed(MouseButton::Right)
                && input.is_mouse_captured(),
            grab_just_pressed: input.is_mouse_button_just_pressed(MouseButton::Right)
                && input.is_mouse_captured(),
            grab_just_released: input.is_mouse_button_just_released(MouseButton::Right),

            // Restart - R
            restart_room: input.is_key_just_pressed(KeyCode::KeyR),
        }
    }
}

/// Movement asked for by W/A/S/D or the arrow keys: a diagonal is no faster.
fn movement(input: &InputState) -> Vector2<f32> {
    let axis = |towards: [KeyCode; 2], away: [KeyCode; 2]| {
        let held = |keys: [KeyCode; 2]| keys.iter().any(|&key| input.is_key_pressed(key));
        f32::from(i8::from(held(towards)) - i8::from(held(away)))
    };
    Vector2::new(
        axis(
            [KeyCode::KeyD, KeyCode::ArrowRight],
            [KeyCode::KeyA, KeyCode::ArrowLeft],
        ),
        axis(
            [KeyCode::KeyW, KeyCode::ArrowUp],
            [KeyCode::KeyS, KeyCode::ArrowDown],
        ),
    )
    .cap_magnitude(1.0)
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
    use winit::event::ElementState;

    use super::*;

    fn movement_holding(keys: &[KeyCode]) -> Vector2<f32> {
        let mut input = InputState::new();
        for &key in keys {
            input.handle_keyboard_input(key, ElementState::Pressed);
        }
        GameplayActions::from_input_state(&input).movement
    }

    #[test]
    fn keys_move_at_full_speed_whichever_way_they_point() {
        assert_eq!(movement_holding(&[KeyCode::KeyW]), Vector2::new(0.0, 1.0));
        assert_eq!(
            movement_holding(&[KeyCode::ArrowLeft]),
            Vector2::new(-1.0, 0.0)
        );
        let diagonal = movement_holding(&[KeyCode::KeyS, KeyCode::KeyD]);
        assert!(diagonal.x > 0.0 && diagonal.y < 0.0);
        assert!((diagonal.norm() - 1.0).abs() < 1.0e-6);
    }

    #[test]
    fn opposite_keys_cancel() {
        let still = movement_holding(&[KeyCode::KeyW, KeyCode::ArrowDown]);
        assert_eq!(still, Vector2::zeros());
    }
}
