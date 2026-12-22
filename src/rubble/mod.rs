//! Terrain cut loose by a blast: graded, then crumbled to dust, sent falling as scree, or made a boulder; and chunks of what its crater dug out, thrown as flinders.
//!
//! `docs/terrain_rubble/DESIGN.md` is the plan. A boulder rests as a body until
//! the boulder budget crumbles it; it is never stamped back into the ground.

mod boulder;
mod budget;
mod cells;
mod clearance;
mod crack;
mod dust;
mod ejecta;
mod grade;
mod hulls;
mod parting;
mod shatter;
mod spawn;
mod works;

pub use boulder::{Boulder, PlacedBoulder};
pub use budget::{BoulderCullSystem, ResidentBoulder};
pub use cells::{Cell, CellCut, CellShaper, Forbidden, Shape};
pub(crate) use clearance::deepest_in;
pub use clearance::{BrokenFrom, Ground};
pub use crack::Cracker;
pub use dust::{Crumble, CrumbleSize};
pub use ejecta::{Ejecta, Ejected, Ejector};
pub use grade::{Grade, GradeRules, Measure};
pub use hulls::{BoulderHull, BoulderHulls, HullWrapper};
pub use parting::HullParter;
pub use shatter::Shatter;
pub(crate) use spawn::model_of;
pub use spawn::{Cut, Launch, Piece, Plan, RubblePlanner, RubbleQueue, RubbleSpawnSystem};
pub use works::{Rubble, RubbleInMaking, RubbleWorks};
