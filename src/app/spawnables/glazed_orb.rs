//! A glazed orb: a lapis sphere banded and studded in gilt, with a finial
//! on top, the kind a painted garden floats on its lakes.
//!
//! ```text
//!   GlazedOrbDef ──model──▶ sculpture (one per radius) ──▶ Model
//!                ──spawn──▶ WeightedBall: one sphere, floating, finial up
//! ```
//!
//! `visual_bench fruit` shows it beside the fruit.

use std::f32::consts::TAU;
use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Entity, World};

use super::shared::weighted_ball::WeightedBall;
use super::{MaterialCtx, Spawnable};
use crate::core::error::EngineResult;
use crate::model::Model;
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{Material, MaterialId, SurfaceFinish};
use crate::rendering::physical_finish::PhysicalSurface;
use crate::sculpture::{
    millimetres, ContactShade, Mottle, Part, SculptCache, Sculpted, Sculpture, Slot,
};
use crate::shape::{Ellipsoid, Ovoid};
use crate::utils::noise::scatter;

/// Fired clay, hollow: hard, slick, and floating high.
const CERAMIC: PhysicalSurface = PhysicalSurface {
    restitution: 0.3,
    friction: 0.4,
    density: 450.0,
};

/// The glaze: a deep shine, softer than glass.
const GLAZE: SurfaceFinish = SurfaceFinish {
    roughness: 0.3,
    metallic: 0.0,
};

/// The glaze's microstructure: faint, so the highlight is not a mirror's.
const GLAZE_GRAIN: GrainSpec = GrainSpec::STONE.with_scale(1.0).with_strength(0.1);

/// Gilding. Half metallic reads as gold; fully metallic goes olive against
/// a blue sky.
const GILT: SurfaceFinish = SurfaceFinish {
    roughness: 0.35,
    metallic: 0.5,
};

/// How many materials [`GlazedOrbDef::materials`] makes.
const MATERIAL_COUNT: usize = 2;
/// Slots of its materials: the glaze and the gilt.
const GLAZE_SLOT: Slot = Slot(0);
const GILT_SLOT: Slot = Slot(1);

/// The lapis glaze and the gold (linear).
const LAPIS: Colour = Colour {
    r: 0.015,
    g: 0.06,
    b: 0.33,
    a: 1.0,
};
const GOLD: Colour = Colour {
    r: 1.0,
    g: 0.62,
    b: 0.18,
    a: 1.0,
};

/// Rings of studs: each ring's elevation above the equator, radians, and
/// how many studs it holds.
const STUD_RINGS: [(f32, usize); 2] = [(0.62, 10), (-0.62, 10)];

/// A stud's radius, as a share of the orb's.
const STUD_RADIUS: f32 = 0.06;

/// A glazed orb. `pos` is its centre.
#[derive(Deserialize)]
pub struct GlazedOrbDef {
    pub pos: (f32, f32, f32),
    /// Radius of the sphere it collides as, m.
    #[serde(default = "GlazedOrbDef::default_radius")]
    pub radius: f32,
}

impl GlazedOrbDef {
    pub fn default_radius() -> f32 {
        0.55
    }

    /// Its materials, in the order [`Self::model`] indexes them: the glaze
    /// and the gilt.
    pub fn materials() -> Vec<Material> {
        let plain = || Material::coloured(Colour::WHITE);
        vec![
            plain().with_finish(GLAZE).with_grain(GLAZE_GRAIN),
            plain().with_finish(GILT),
        ]
    }

    /// How an orb of `radius` looks, drawn in `materials` (registered from
    /// [`Self::materials`], in order), round its centre with its finial up.
    pub fn model(radius: f32, materials: &[MaterialId]) -> Model {
        Self::sculpted(radius).model(materials, Vector3::zeros())
    }

    /// An orb of `radius` sculpted, once a run for each size.
    fn sculpted(radius: f32) -> Arc<Sculpted> {
        static SCULPTED: LazyLock<SculptCache<i32>> = LazyLock::new(SculptCache::new);
        SCULPTED.get(millimetres(radius), || sculpture(radius))
    }
}

/// An orb of `radius` about its centre: a lapis ball, a gilt band round its
/// equator, rings of gilt studs, and a finial on its crown.
fn sculpture(radius: f32) -> Sculpture {
    let r = radius;
    let sphere = Ellipsoid::ball(r, Vector3::zeros());
    let scaled = |x: f32, y: f32, z: f32| (x * r, y * r, z * r);
    let gilt = |part: Part, shape: Ellipsoid| part.shape(Ovoid::new(shape, GOLD), GILT_SLOT);

    let mut part = Part::new();
    // A band round the equator.
    part = gilt(
        part,
        Ellipsoid::new(scaled(1.015, 0.075, 1.015), (0.0, 0.0, 0.0)),
    );
    // The finial: a collar on the crown, a stem, a ball and a point.
    for finial in [
        Ellipsoid::new(scaled(0.26, 0.06, 0.26), scaled(0.0, 0.975, 0.0)),
        Ellipsoid::new(scaled(0.04, 0.15, 0.04), scaled(0.0, 1.13, 0.0)),
        Ellipsoid::ball(0.09 * r, Vector3::y() * 1.3 * r),
        Ellipsoid::new(scaled(0.022, 0.1, 0.022), scaled(0.0, 1.45, 0.0)),
    ] {
        part = gilt(part, finial);
    }
    for (ring, &(elevation, count)) in STUD_RINGS.iter().enumerate() {
        for i in 0..count {
            let key = (ring * 64 + i) as u32;
            let azimuth = (i as f32 + 0.5 * ring as f32) / count as f32 * TAU;
            let (point, normal) = sphere.surface_at(azimuth, elevation);
            let stud = STUD_RADIUS * r * (1.0 + 0.15 * scatter(key, 0));
            part = gilt(part, Ellipsoid::ball(stud, point - normal * stud * 0.4));
        }
    }
    part = part.shape(Ovoid::new(sphere, LAPIS), GLAZE_SLOT);

    // Glaze pools unevenly: a little lighter and darker, no warmer.
    let mottle = Mottle {
        frequency: 1.6 / r,
        value: 0.3,
        warmth: 0.0,
        seed: 13,
    };
    Sculpture::new()
        .part(part.tint(GLAZE_SLOT, mottle).tint(GILT_SLOT, mottle))
        .contact_shade(ContactShade {
            reach: 0.07 * r,
            depth: 0.55,
            floor: 0.35,
        })
}

impl Spawnable for GlazedOrbDef {
    fn validate(&self) -> Result<(), String> {
        if self.radius > 0.0 {
            Ok(())
        } else {
            Err(format!(
                "an orb's radius must be positive, not {}",
                self.radius
            ))
        }
    }

    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(Self::materials()
            .into_iter()
            .map(|material| ctx.materials.register(material))
            .collect())
    }

    fn sculpt_looks(&self) {
        Self::sculpted(self.radius);
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let ball = WeightedBall {
            radius: self.radius,
            surface: CERAMIC,
        };
        let centre = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        vec![ball.spawn(world, centre, Self::model(self.radius, materials))]
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![("glazed_orb", sculpture(GlazedOrbDef::default_radius()))]
}
