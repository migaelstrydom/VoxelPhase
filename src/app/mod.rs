//! Application wiring: the window and frame loop, ECS dispatcher setup, world assembly, the spawnable library and the camera/player spawners.

mod app;
pub mod breakage;
pub(crate) mod creatures;
mod debug_snapshot;
mod dispatcher_builder;
mod event_handler;
mod frame;
mod game_world;
mod placer_recording;
mod restart;
pub(crate) mod sculpt;
pub(crate) mod sculptures;
mod slow_motion;
pub(crate) mod spawnables;
pub(crate) mod spawners;
mod system_timing;
pub(crate) mod world_builder;

pub use app::App;
pub use frame::{run_frame, FrameTiming};
pub use game_world::GameWorld;
pub use system_timing::{SystemTime, SystemTimings};
