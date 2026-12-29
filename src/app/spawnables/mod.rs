//! Everything a level can place: each spawnable in its own file or
//! folder, and how to build one (looks as sculptures) in `README.md`.

mod apple;
mod archimedes;
mod banana;
mod barrel;
mod beach_ball;
mod blocks;
mod box_object;
mod brazier;
mod capsule;
pub(crate) mod catalogue;
mod cypress;
mod dodecahedron;
mod dolos;
mod domino;
mod fence_post;
mod fountain;
mod framed_window;
mod fruit;
mod glass_sheet;
mod glazed_orb;
mod glowing_orb;
mod hex_prism;
mod horned_gate;
mod house;
mod hover_sled;
mod ice;
mod icosahedron;
mod jack;
mod jar;
mod jenga;
mod masonry;
mod menhir;
mod metal_cube;
mod moving_platform;
mod octahedron;
mod outcrop;
mod oyster;
mod pearl;
mod pendulum;
mod plank_bridge;
mod plant;
mod platonic_solid;
mod play_wheel;
mod pomegranate;
mod pump;
mod pyramid;
mod rock;
mod scroll;
mod seesaw;
pub mod shared;
mod shrub;
mod spawnable;
mod stack;
mod stone;
mod table;
mod temple;
mod tetrahedron;
mod tower;
mod trampoline;
mod tree;
mod trilithon;
mod voussoir_arch;
mod wall;

pub use apple::{AppleDef, AppleKind};
pub use archimedes::{ArchimedesTombDef, BalanceDef, TurnedSolid, TurnedStoneDef};
pub use banana::BananaDef;
pub use barrel::{BarrelDef, BARREL_RADIUS};
pub use beach_ball::{BeachBallDef, RADIUS as BEACH_BALL_RADIUS};
pub use blocks::{AshlarDef, CoralDef, DrumDef, FleshStoneDef, TimberDef, WickerDef};
pub use box_object::{BoxDef, CrateDef, HeavyCrateDef, PlankDef};
pub use brazier::BrazierDef;
pub use capsule::CapsuleDef;
pub use cypress::CypressDef;
pub use dodecahedron::DodecahedronDef;
pub use dolos::DolosDef;
pub use domino::DominoDef;
pub use fence_post::FencePostDef;
pub use fountain::FountainDef;
pub use framed_window::FramedWindowDef;
pub use fruit::{FruitDef, FruitKind};
pub use glass_sheet::GlassSheetDef;
pub use glazed_orb::GlazedOrbDef;
pub use glowing_orb::GlowingOrbDef;
pub use hex_prism::{HexPrismDef, HoneycombWallDef};
pub use horned_gate::HornedGateDef;
pub use house::HouseDef;
pub use hover_sled::{
    pod_anchors as hover_sled_pod_anchors, sled_parts as hover_sled_parts, HoverSledDef,
};
/// Exported for the cleave system's tests, which break a real block rather
/// than a stand-in for one.
#[cfg(test)]
pub use ice::IceBlock;
pub use ice::{
    ice_block_mesh, ice_cleaving, ice_texture_spread, ice_uvs, ice_wedge_mesh, IceBoxDef,
    IceWallDef, IglooDef,
};
pub use icosahedron::IcosahedronDef;
pub use jack::JackDef;
pub use jar::{JarDef, JarKind};
pub use jenga::JengaDef;
pub use menhir::MenhirDef;
pub use metal_cube::{Metal, MetalCubeDef};
pub use moving_platform::{
    thistle_materials, thistle_states, DeckLook, MovingPlatformDef, PoweredBody,
};
pub use octahedron::OctahedronDef;
pub use outcrop::{OutcropDef, OutcropForm, OutcropStone};
pub use oyster::OysterShellDef;
pub use pearl::PearlDef;
pub use pendulum::PendulumDef;
pub use plank_bridge::PlankBridgeDef;
#[cfg(all(test, feature = "foliage_scenarios"))]
pub(crate) use plant::spawn_plant;
pub use plant::{bark_material, leaf_material};
pub use platonic_solid::PlatonicSolidDef;
pub use play_wheel::PlayWheelDef;
pub use pomegranate::PomegranateDef;
pub use pump::PumpDef;
pub use pyramid::PyramidDef;
pub use rock::RockDef;
pub use scroll::{Proposition, ScrollDef};
pub use seesaw::SeesawDef;
pub use shared::rose_stone::materials as rose_stone_materials;
pub use shrub::ShrubDef;
pub use spawnable::{MaterialCtx, Spawnable};
pub use stack::{StackDef, StackItemDef};
pub use stone::{
    stone_cleaving, weathered_stone, weathered_stone_box, StoneTexture, STONE as WEATHERED_STONE,
};
pub use table::TableDef;
pub use temple::{TempleDef, MARBLE as TEMPLE_MARBLE, MARBLE_PATTERN as TEMPLE_MARBLE_PATTERN};
pub use tetrahedron::TetrahedronDef;
pub use tower::TowerDef;
pub use trampoline::TrampolineDef;
pub use tree::TreeDef;
pub use trilithon::TrilithonDef;
pub use voussoir_arch::VoussoirArchDef;
pub use wall::BoxWallDef;
