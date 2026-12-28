//! Where gamepad readings come from: Apple's GameController framework on
//! macOS, which decodes every pad it knows (a DualSense among them, by cable
//! or Bluetooth) into one layout. No other system has a source yet.

use specs::{World, WorldExt};
use winit::window::Window;

use super::{Gamepad, PadReading};

/// Read the player's gamepad into the world's `Gamepad` for the frame about to
/// run; at rest unless `window` is in front, as the keyboard is. Call from the
/// main thread, whose run loop is what brings the framework its news.
pub fn read_into(world: &mut World, window: &Window) {
    let reading = if window.has_focus() {
        world
            .entry::<GamepadSource>()
            .or_insert_with(GamepadSource::default)
            .read()
    } else {
        None
    };
    world.write_resource::<Gamepad>().update(reading);
}

/// Reads whichever gamepad is connected at the time.
#[derive(Debug, Default)]
struct GamepadSource {
    /// Whether the last read found a gamepad, to log when that changes.
    connected: bool,
}

impl GamepadSource {
    /// The gamepad's state now, or `None` with none connected.
    fn read(&mut self) -> Option<PadReading> {
        let pad = platform::Pad::find();
        if pad.is_some() != self.connected {
            self.connected = pad.is_some();
            match &pad {
                Some(pad) => log::info!("Gamepad connected: {}", pad.name()),
                None => log::info!("Gamepad disconnected"),
            }
        }
        pad.map(|pad| pad.reading())
    }
}

#[cfg(target_os = "macos")]
mod platform {
    use nalgebra::Vector2;
    use objc2::rc::Retained;
    use objc2_game_controller::{
        GCController, GCControllerButtonInput, GCControllerDirectionPad, GCDevice,
        GCExtendedGamepad,
    };

    use crate::gamepad::{PadButton, PadReading};

    /// A connected gamepad.
    ///
    /// SAFETY, of every call here: plain property reads on objects the
    /// framework hands out retained, made on the main thread.
    pub struct Pad {
        controller: Retained<GCController>,
        layout: Retained<GCExtendedGamepad>,
    }

    impl Pad {
        /// The gamepad last used, or the first there is when none has been
        /// used yet.
        pub fn find() -> Option<Self> {
            unsafe {
                GCController::current()
                    .into_iter()
                    .chain(GCController::controllers())
                    .find_map(|controller| {
                        let layout = controller.extendedGamepad()?;
                        Some(Self { controller, layout })
                    })
            }
        }

        pub fn name(&self) -> String {
            unsafe { self.controller.vendorName() }
                .map_or_else(|| "unnamed".to_string(), |name| name.to_string())
        }

        pub fn reading(&self) -> PadReading {
            let pad = &self.layout;
            unsafe {
                let buttons = [
                    (PadButton::South, pad.buttonA()),
                    (PadButton::East, pad.buttonB()),
                    (PadButton::LeftShoulder, pad.leftShoulder()),
                    (PadButton::RightShoulder, pad.rightShoulder()),
                    (PadButton::DpadUp, pad.dpad().up()),
                    (PadButton::DpadDown, pad.dpad().down()),
                    (PadButton::Menu, pad.buttonMenu()),
                ];
                PadReading {
                    left_stick: tilt(&pad.leftThumbstick()),
                    right_stick: tilt(&pad.rightThumbstick()),
                    left_trigger: pad.leftTrigger().value(),
                    right_trigger: pad.rightTrigger().value(),
                    buttons: buttons
                        .into_iter()
                        .filter_map(|(button, input)| is_held(&input).then_some(button))
                        .collect(),
                }
            }
        }
    }

    fn is_held(button: &GCControllerButtonInput) -> bool {
        unsafe { button.isPressed() }
    }

    fn tilt(stick: &GCControllerDirectionPad) -> Vector2<f32> {
        unsafe { Vector2::new(stick.xAxis().value(), stick.yAxis().value()) }
    }
}

#[cfg(not(target_os = "macos"))]
mod platform {
    use crate::gamepad::PadReading;

    /// There are none to find.
    pub enum Pad {}

    impl Pad {
        pub fn find() -> Option<Self> {
            None
        }

        pub fn name(&self) -> String {
            match *self {}
        }

        pub fn reading(&self) -> PadReading {
            match *self {}
        }
    }
}
