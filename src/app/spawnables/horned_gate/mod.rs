//! The horned gate: a landmark marking the way into an area, after the
//! fountains of Bosch's garden. Two tapering horns of lapis rise from
//! plinths and meet in a pointed arch under a gilt solid, a gilt crescent
//! hanging in it.
//!
//! ```text
//!   def      HornedGateDef: the spawnable, its materials, where each piece stands
//!   layout   GateLayout: the horns' joints, on the line their weight takes
//!   stones   the pieces (`masonry`): plinths, drums, the crown and the crescent
//! ```
//!
//! It is loose masonry, as the temple is: every stone is a body of its own,
//! colliding as the flat-faced solid it is drawn as. Nothing holds it up but
//! its weight, so a blast at a plinth brings the horn down. The crescent
//! swings from a hook under the crown (`hanging`) until the crown gives way.

mod def;
mod layout;
#[cfg(all(test, feature = "physics_scenarios"))]
mod scenarios;
mod stones;

pub(crate) use def::sculptures;
pub use def::HornedGateDef;
