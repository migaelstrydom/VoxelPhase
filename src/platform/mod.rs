//! Moving platforms: waypoint routes, thrust-and-drag seek motion, decks that tip under a load, and noses that keep to a heading or to the way they go.

pub mod components;
pub mod heading;
pub mod motor;
pub mod route;
pub mod seek;
pub mod suspension;
pub mod system;

pub use components::{MovingPlatform, DEFAULT_ROUTE_GAIN};
pub use heading::{Facing, Turning};
pub use motor::DeckMotor;
pub use route::{Route, RouteLoop};
pub use seek::{SeekMotion, SeekState};
pub use suspension::{DeckSuspension, DeckTuning, REFERENCE_LOAD_KG};
pub use system::MovingPlatformSystem;
