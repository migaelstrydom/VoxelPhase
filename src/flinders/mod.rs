//! Flinders: the small pieces of a break, flown outside the physics world
//! until they strike something.
//!
//! A chip of rock or a sliver of glass weighs too little to move anything it
//! meets, and as a body it would cost the solver more than the break did and
//! never settle. So it flies on its own: gravity, the air's drag, spin, and a
//! ray along each frame's motion against the terrain and every body. It ends
//! where it meets a body, or ground facing up, leaving what its source gave
//! it (a crumble of dust, a glitter of glass) and breaking into the shards it
//! was given, small flinders kicked out across the ground that end on their
//! next touch; it glances off steep ground. Nothing it meets feels it.
//!
//! ```text
//!   RubbleSpawnSystem: scree ──────────────┐
//!   FractureSystem: a piece of a compound  ├──▶ Flinder { Flight, ending, shards }
//!     that sheds debris, under the budget's│      + Position, Orientation,
//!     `flinder_volume` ────────────────────┘        a drawn model
//!
//!   FlinderSystem, per frame:
//!       Flight::step ── gravity, drag (Atmosphere), spin,
//!                       a ray: terrain (glance or end), bodies (end) ──▶
//!           Flying  ──▶ Position, Orientation
//!           Struck  ──▶ its ending placed there, its shards scattered
//!                       from there (Shards::scatter), its splash laid as
//!                       a stain if it struck ground, entity deleted
//!           Expired ──▶ entity deleted (out of time, or below the terrain)
//! ```

mod flight;
mod flinder;
mod shards;
mod system;

pub use flight::{surface_area, Flight, FlightRules, Landing, Outcome, Surroundings};
pub use flinder::{BodiesBut, Flinder};
pub use shards::{Scatter, Shard, Shards};
pub use system::FlinderSystem;
