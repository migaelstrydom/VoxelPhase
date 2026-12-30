//! Creature AI runtime.
//!
//! A creature is a character whose intent comes from a brain instead of a
//! keyboard. Everything below the intent — the locomotion FSM, coyote time,
//! grounding, animation — is [`crate::character`], shared with the player.
//!
//! ```text
//!   PerceptionSystem ─► Perception ─► BrainSystem ─► CharacterIntent
//!         │                              │                 │
//!    sight cone,                     Behaviour FSM     CharacterControlSystem
//!    hearing, LOS,                   + steering              (shared)
//!    memory                          primitives
//! ```
//!
//! Perception answers "what is out there", the brain answers "what to do about
//! it", and steering answers "which way is that". Keeping the three apart is
//! what lets a new creature reuse two of them and rewrite only the third.
//!
//! Not every creature walks. A roller, a swimmer and a flyer each turn the
//! same intent into their own way of moving, and two creatures do not move
//! at all: a lobber throws bombs at what it perceives, and a snap trap bites
//! what steps into it.
//!
//! Every creature strikes with its own body: a melee blow, its wind-up
//! over, is a rush along the way the creature faces (`Rush`), and a roller
//! surges at its target once it is close (`Lunge`). The blow is the two
//! bodies meeting, which harm judges as it does any hit; a rush's gives what
//! its `Punch` says, however light the creature is. None strikes a
//! character that is down.
//!
//! Whom a creature may attack, and that it makes one attack at a time, is said
//! in one place for all of them (`Commitment`).
//!
//! A creature that hauls (`Haul`) hangs on to whom its blow landed on, and
//! drags them to the nearest water (`to_water`): it walks and they are pulled
//! along by its jaws, until they have tugged themselves free or it tires. A trap's hold is
//! broken by the same tugs (`hold`).
//!
//! A creature that slams (`Slam`) hops where it stands at a target too far off
//! to strike, and its landing sets off a ring of shock (`shock_ring`) that runs
//! out along the ground and knocks about what stands on it.
//!
//! A creature with a `Territory` notices nobody outside it, and goes home
//! when it has nothing to do.
//!
//! A creature that `KeepsOffEdges` feels for the ground ahead (`ground`) and
//! goes along an edge, or stops at it, rather than over; one without follows
//! the player off, which is how a bell-carrier is beaten.
//!
//! A creature that wears a shell (`Shell`) loses it in pieces to the blow
//! that kills it; a roller, all shell, splits in two.
//!
//! The definitions of individual creatures — geometry, materials, physics —
//! live in `crate::app::creatures`, mirroring the spawnables library.

mod alert_telegraph;
mod brain;
mod collectable;
mod commitment;
mod edges;
mod flyer;
mod ground;
mod haul;
mod hold;
mod lobber;
mod melee;
mod perception;
mod punch;
mod roller;
mod rush;
mod shell;
mod shock_ring;
mod slam;
mod snap_trap;
pub mod steering;
mod swimmer;
mod territory;
mod to_water;

pub use alert_telegraph::{AlertTelegraph, AlertTelegraphSystem};
pub use brain::{Behaviour, Brain, BrainSystem, Temperament};
pub use collectable::{Collectable, CollectionSystem, Reward};
pub use commitment::Commitment;
pub use edges::{EdgeSystem, KeepsOffEdges};
pub use flyer::{FlightPose, Flyer, FlyerLocomotionSystem, Wing, WingBeat};
pub use haul::{Haul, HaulConfig, HaulSystem};
pub use lobber::{
    Cheeks, Gaze, Lobber, LobberBody, LobberSystem, Puffing, Rider, Showing, Strut, Swell, Throw,
};
pub use melee::{MeleeAttack, MeleeAttackSystem, StrikePhase};
pub use perception::{PerceivedTarget, Perception, PerceptionSystem};
pub use punch::{Punch, PunchSystem};
pub use roller::{Drive, Lunge, LungePhase, Quarry, Roller, RollerLocomotionSystem};
pub use rush::{Meeting, Rush, RushAim};
pub use shell::{Cracks, Remains, Shell, ShellSystem};
pub use shock_ring::{ShockRing, ShockRingConfig, ShockRingSystem};
pub use slam::{Slam, SlamConfig, SlamSystem};
pub use snap_trap::{Caught, Cycle, Hinge, Moment, SnapTrap, SnapTrapSystem, TrapPart, TrapRig};
pub use swimmer::{Swimmer, SwimmerLocomotionSystem};
pub use territory::Territory;
