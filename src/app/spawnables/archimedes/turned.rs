//! The three solids of the theorem, turned in stone to one bore: a sphere,
//! and the cylinder and the cone as wide and as high as it is.
//!
//! ```text
//!     ___
//!    /   \      /\      |‾‾‾|
//!   |     |    /  \     |   |     4/3 π r³ + 2/3 π r³ = 2 π r³
//!    \___/    /____\    |___|
//! ```
//!
//! They are weighed against each other, so each must have its true solid's
//! volume. A sphere collides as one. The others collide as prisms, whose
//! sides are set out as far as it takes to enclose what a circle does
//! ([`fair_radius`]): with corners on the circle instead, 24 sides leave
//! them 1% light, and the balance shows it.

use std::f32::consts::TAU;
use std::sync::{Arc, LazyLock};

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::quarry::{self, MATERIAL_COUNT, STONE, STONE_SLOT};
use crate::app::spawnables::masonry::{sculpture, Piece, Solid, Stone};
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::physics::{ColliderDesc, RigidBodyDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::rendering::substance::ColliderSubstance;
use crate::sculpture::{millimetres, Part, SculptCache, Sculpted, Sculpture};
use crate::shape::{Cylinder, Ellipsoid, Lathe, Ovoid};
use crate::systems::PhysicsResource;

/// Sides of the prisms that stand for the cylinder and the cone.
const SIDES: u32 = 32;
/// The share of its spin the sphere loses a second, so that it stops
/// somewhere.
const ROLLING_LOSS: f32 = 0.6;
/// The blow that cracks the cylinder or the cone, as a share of the one that
/// cracks a block. They are carried about and let fall: a drop from the hands
/// at the top of a bank a metre high must not spoil them, and a grenade must.
const TOUGHNESS: f32 = 1.6;

/// One of the three solids.
#[derive(Deserialize, Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TurnedSolid {
    Sphere,
    Cone,
    Cylinder,
}

/// A solid of `radius`, and twice that high, standing on `pos`.
#[derive(Deserialize)]
pub struct TurnedStoneDef {
    /// The middle of its foot.
    pub pos: (f32, f32, f32),
    pub solid: TurnedSolid,
    /// The sphere's radius, m. Only solids of one radius weigh against each
    /// other as the theorem has it.
    #[serde(default = "TurnedStoneDef::default_radius")]
    pub radius: f32,
}

/// The radius to the corners of a polygon of `sides` that encloses as much as
/// a circle of `radius`.
fn fair_radius(radius: f32, sides: u32) -> f32 {
    let side = TAU / sides as f32;
    radius * (side / side.sin()).sqrt()
}

static LOOKS: LazyLock<SculptCache<(TurnedSolid, i32)>> = LazyLock::new(SculptCache::new);

impl TurnedStoneDef {
    pub fn default_radius() -> f32 {
        0.28
    }

    /// The cylinder or the cone as a stone. `None` for the sphere, which no
    /// flat-faced stone is.
    fn stone(&self) -> Option<Stone> {
        let (radius, height) = (self.radius, 2.0 * self.radius);
        let corners = fair_radius(radius, SIDES);
        let stone = match self.solid {
            TurnedSolid::Sphere => return None,
            TurnedSolid::Cylinder => {
                let look = Cylinder::new(Vector3::zeros(), Vector3::y() * height, radius, 48);
                let solid = Solid::round(&[(0.0, corners), (height, corners)], SIDES);
                Stone::new(STONE, &solid).dressed(look.capped(), Isometry3::identity(), STONE_SLOT)
            }
            TurnedSolid::Cone => {
                // The edge of its foot is a crease.
                let profile = vec![(0.0, 0.0), (radius, 0.0), (radius, 0.0), (0.0, height)];
                Stone::new(STONE, &Solid::cone(corners, height, SIDES)).dressed(
                    Lathe::new(profile, 48),
                    Isometry3::identity(),
                    STONE_SLOT,
                )
            }
        };
        Some(stone.cracking_at(TOUGHNESS))
    }

    fn sculpture(&self) -> Sculpture {
        match self.stone() {
            Some(stone) => sculpture(&[stone]),
            None => {
                let ball = Ellipsoid::ball(self.radius, Vector3::zeros());
                let look = Ovoid::new(ball, Colour::WHITE).segments(48);
                Sculpture::new().part(Part::new().shape(look, STONE_SLOT))
            }
        }
    }

    fn sculpted(&self) -> Arc<Sculpted> {
        let key = (self.solid, millimetres(self.radius));
        LOOKS.get(key, || self.sculpture())
    }

    /// The sphere, which rolls and does not crack.
    fn spawn_sphere(&self, world: &mut World, materials: &[MaterialId]) -> Entity {
        let centre = self.foot() * nalgebra::Point3::from(Vector3::y() * self.radius);
        let body = {
            let physics = &mut world.write_resource::<PhysicsResource>().world;
            let body = physics.create_body(
                RigidBodyDesc::dynamic()
                    .position(centre)
                    .angular_damping(ROLLING_LOSS),
            );
            physics.attach_collider(body, ColliderDesc::sphere(self.radius).of(&STONE.substance));
            body
        };
        let model = self.sculpted().model(materials, Vector3::zeros());
        world
            .create_entity()
            .with(Position(centre.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation::default())
            .with(RigidBodyComponent(body))
            .with(ModelInstance::new(Arc::new(model)))
            .with(Renderable)
            .build()
    }

    /// The frame it is described in, standing where it is placed.
    fn foot(&self) -> Isometry3<f32> {
        let (x, y, z) = self.pos;
        Isometry3::from_parts(Translation3::new(x, y, z), UnitQuaternion::identity())
    }
}

impl Spawnable for TurnedStoneDef {
    fn validate(&self) -> Result<(), String> {
        if self.radius > 0.0 {
            Ok(())
        } else {
            Err(format!(
                "a turned stone's radius must be positive, not {}",
                self.radius
            ))
        }
    }

    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        quarry::materials(ctx)
    }

    fn sculpt_looks(&self) {
        self.sculpted();
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let entity = match self.stone() {
            None => self.spawn_sphere(world, materials),
            Some(stone) => Piece::new(&self.sculpted(), vec![stone], materials).spawn(
                world,
                self.foot(),
                STONE.breaks(materials[STONE_SLOT.0]),
            ),
        };
        vec![entity]
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    [
        ("turned_sphere", TurnedSolid::Sphere),
        ("turned_cone", TurnedSolid::Cone),
        ("turned_cylinder", TurnedSolid::Cylinder),
    ]
    .map(|(name, solid)| {
        let def = TurnedStoneDef {
            pos: (0.0, 0.0, 0.0),
            solid,
            radius: TurnedStoneDef::default_radius(),
        };
        (name, def.sculpture())
    })
    .into()
}

#[cfg(test)]
mod tests {
    use std::f32::consts::PI;

    use super::*;

    /// Archimedes, *On the Sphere and Cylinder*: the prisms enclose what the
    /// solids they stand for do, so the three weigh as he says.
    #[test]
    fn the_solids_have_their_true_volumes() {
        for radius in [0.1, 0.28, 1.0] {
            let corners = fair_radius(radius, SIDES);
            let height = 2.0 * radius;
            let cylinder = Solid::round(&[(0.0, corners), (height, corners)], SIDES);
            let cone = Solid::cone(corners, height, SIDES);
            let unit = PI * radius.powi(3);
            let share = |solid: Solid| solid.hull().compute_volume() / unit;
            let (cylinder, cone) = (share(cylinder), share(cone));
            assert!((cylinder - 2.0).abs() < 1e-3, "a cylinder of {cylinder}");
            assert!((cone - 2.0 / 3.0).abs() < 1e-3, "a cone of {cone}");
        }
    }
}
