//! A platform's deck: what it looks like and what of it is stood on, apart
//! from how it moves.
//!
//! ```text
//!   MovingPlatformDef ── look: DeckLook ──deck(half)──► dyn Deck
//!     route, motor,                          ├─ StripedDeck   a box
//!     suspension, what it carries            └─ ThistleDeck   a flying thistle
//! ```
//!
//! Every deck fills the same box and weighs what the box does, so a level
//! changes a platform's look without changing how it plays.

use nalgebra::Vector3;
use serde::Deserialize;
use specs::{Builder, EntityBuilder};

use super::thistle::ThistleDeck;
use crate::app::spawnables::box_object::{box_model, box_sculpted, create_box_material_for_style};
use crate::app::spawnables::shared::finish::ColliderSurface;
use crate::app::spawnables::MaterialCtx;
use crate::components::ModelInstance;
use crate::core::error::EngineResult;
use crate::level::BoxStyle;
use crate::physics::ColliderDesc;
use crate::rendering::material::MaterialId;
use crate::rendering::physical_finish::PhysicalSurface;

/// Every striped deck wears the same stripes.
///
/// The texture seed is a constant rather than something derived per platform
/// because a platform is equipment, not scenery: a player learns that a
/// yellow-and-black deck is a thing that carries them, and three decks with
/// three different looks teaches them nothing. The variety the seed buys is for
/// crates.
const STRIPES_SEED: u32 = 0;

/// Which deck a platform has.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
pub enum DeckLook {
    /// A box in yellow and black stripes.
    #[default]
    Striped,
    /// A flying thistle, whose floor is round-cornered.
    Thistle,
}

impl DeckLook {
    /// Every look there is.
    pub const ALL: [Self; 2] = [Self::Striped, Self::Thistle];

    /// The deck of this look that fills a box of `half` extents.
    pub fn deck(self, half: Vector3<f32>) -> Box<dyn Deck> {
        match self {
            Self::Striped => Box::new(StripedDeck { half }),
            Self::Thistle => Box::new(ThistleDeck::new(half)),
        }
    }
}

/// What a platform's deck is to look at and to stand on.
pub trait Deck {
    /// Why it cannot be built, if it cannot: a size it does not come in.
    fn validate(&self) -> Result<(), String> {
        Ok(())
    }

    /// How many materials it is drawn in.
    fn material_count(&self) -> usize;

    /// Its materials, for a deck of `surface`.
    fn create_materials(
        &self,
        surface: PhysicalSurface,
        ctx: &mut MaterialCtx,
    ) -> EngineResult<Vec<MaterialId>>;

    /// Make ahead whatever of it is slow to make.
    fn sculpt_look(&self);

    /// What it collides as, about its middle: its top half its box's height
    /// over that, and in all as heavy as the box, balanced on its middle.
    fn colliders(&self, surface: PhysicalSurface) -> Vec<ColliderDesc>;

    /// `body` with its look on, drawn in `materials`, for a platform that
    /// cruises at `cruise_speed` m/s.
    fn dress<'w>(
        &self,
        body: EntityBuilder<'w>,
        materials: &[MaterialId],
        cruise_speed: f32,
    ) -> EntityBuilder<'w>;
}

/// A box in yellow and black stripes, of `half` extents.
struct StripedDeck {
    half: Vector3<f32>,
}

impl Deck for StripedDeck {
    fn material_count(&self) -> usize {
        1
    }

    fn create_materials(
        &self,
        surface: PhysicalSurface,
        ctx: &mut MaterialCtx,
    ) -> EngineResult<Vec<MaterialId>> {
        let stripes = create_box_material_for_style(
            BoxStyle::Warning,
            surface,
            STRIPES_SEED,
            ctx.textures,
            ctx.materials,
        )?;
        Ok(vec![stripes])
    }

    fn sculpt_look(&self) {
        box_sculpted(self.half);
    }

    fn colliders(&self, surface: PhysicalSurface) -> Vec<ColliderDesc> {
        vec![ColliderDesc::box_shape(self.half).with_physical_surface(surface)]
    }

    fn dress<'w>(
        &self,
        body: EntityBuilder<'w>,
        materials: &[MaterialId],
        _: f32,
    ) -> EntityBuilder<'w> {
        body.with(ModelInstance::new(box_model(self.half, materials[0])))
    }
}
