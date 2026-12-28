//! Where gamepad readings come from: Apple's GameController framework on
//! macOS, which decodes every pad it knows (a DualSense among them, by cable
//! or Bluetooth) into one layout. No other system has a source yet.

use super::PadReading;

/// Reads the player's gamepad, whichever is connected at the time.
#[derive(Debug, Default)]
pub struct GamepadSource {
    /// Whether the last read found a gamepad, to log when that changes.
    connected: bool,
}

impl GamepadSource {
    /// The gamepad's state now, or `None` with none connected. Call from the
    /// main thread, whose run loop is what brings the framework its news.
    pub fn read(&mut self) -> Option<PadReading> {
        let found = platform::read();
        if found.is_some() != self.connected {
            self.connected = found.is_some();
            match &found {
                Some((name, _)) => log::info!("Gamepad connected: {name}"),
                None => log::info!("Gamepad disconnected"),
            }
        }
        found.map(|(_, reading)| reading)
    }
}

#[cfg(target_os = "macos")]
mod platform {
    use nalgebra::Vector2;
    use objc2_game_controller::{
        GCController, GCControllerButtonInput, GCControllerDirectionPad, GCDevice,
        GCExtendedGamepad,
    };

    use crate::input::{PadButton, PadReading};

    /// The gamepad last used and its name, or the first there is when none
    /// has been used yet.
    pub fn read() -> Option<(String, PadReading)> {
        // SAFETY: plain property reads on objects the framework hands out
        // retained, made on the main thread.
        unsafe {
            let (controller, pad) = GCController::current()
                .into_iter()
                .chain(GCController::controllers())
                .find_map(|controller| {
                    let pad = controller.extendedGamepad()?;
                    Some((controller, pad))
                })?;
            let name = controller
                .vendorName()
                .map_or_else(|| "unnamed".to_string(), |name| name.to_string());
            Some((name, reading(&pad)))
        }
    }

    unsafe fn reading(pad: &GCExtendedGamepad) -> PadReading {
        let held = |button: &GCControllerButtonInput| button.isPressed();
        let buttons = [
            (PadButton::South, held(&pad.buttonA())),
            (PadButton::East, held(&pad.buttonB())),
            (PadButton::LeftShoulder, held(&pad.leftShoulder())),
            (PadButton::RightShoulder, held(&pad.rightShoulder())),
            (PadButton::DpadUp, held(&pad.dpad().up())),
            (PadButton::DpadDown, held(&pad.dpad().down())),
            (PadButton::Menu, held(&pad.buttonMenu())),
        ];
        PadReading {
            left_stick: tilt(&pad.leftThumbstick()),
            right_stick: tilt(&pad.rightThumbstick()),
            left_trigger: pad.leftTrigger().value(),
            right_trigger: pad.rightTrigger().value(),
            buttons: buttons
                .into_iter()
                .filter_map(|(button, held)| held.then_some(button))
                .collect(),
        }
    }

    unsafe fn tilt(stick: &GCControllerDirectionPad) -> Vector2<f32> {
        Vector2::new(stick.xAxis().value(), stick.yAxis().value())
    }
}

#[cfg(not(target_os = "macos"))]
mod platform {
    use crate::input::PadReading;

    pub fn read() -> Option<(String, PadReading)> {
        None
    }
}
