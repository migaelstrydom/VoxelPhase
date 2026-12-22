//! A glazed orb: a lapis sphere banded and studded in gilt, with a finial
//! on top, the kind a painted garden floats on its lakes.
//!
//! ```text
//!   GlazedOrbDef ──model──▶ sculpture (one per radius) ──▶ Model
//!                     finial ──▶ HullFitter ──▶ its hulls (one per radius)
//!                ──spawn──▶ WeightedBall: one sphere, floating, finial up,
//!                           and the finial's hulls on it
//! ```
//!
//! It rolls and floats on the sphere; the finial, a kilogram or so, touches
//! what it meets and props the orb, which still turns upright off it.
//!
//! `visual_bench fruit` shows it beside the fruit.

use std::f32::consts::TAU;
use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Entity, World};

use super::shared::finish::ColliderSurface;
use super::shared::weighted_ball::WeightedBall;
use super::{MaterialCtx, Spawnable};
use crate::core::error::EngineResult;
use crate::fit::{mesh_triangles, Drawn, Fitted, Fitter, HullFitter, Tolerance};
use crate::model::Model;
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{Material, MaterialId, SurfaceFinish};
use crate::rendering::physical_finish::PhysicalSurface;
use crate::sculpture::{
    millimetres, ContactShade, MadeOnce, Mottle, Part, SculptCache, Sculpted, Sculpture, Slot,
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

    /// What the finial of an orb of `radius` collides as, about the orb's
    /// centre: hulls fitted to it, once a run for each size.
    fn fitted_finial(radius: f32) -> Arc<Fitted> {
        static FITTED: LazyLock<MadeOnce<i32, Fitted>> = LazyLock::new(MadeOnce::new);
        FITTED.get_or_make(millimetres(radius), || {
            let mut triangles = Vec::new();
            for shape in finial(radius) {
                mesh_triangles(&shape.primitive(GOLD, MaterialId(0)), &mut triangles);
            }
            HullFitter::default().fit(&Drawn::new(triangles), Tolerance::STANDING)
        })
    }

    /// The body of an orb of `radius`.
    fn ball(radius: f32) -> WeightedBall {
        WeightedBall {
            radius,
            surface: CERAMIC,
            fittings: Self::fitted_finial(radius)
                .colliders()
                .map(|collider| collider.with_physical_surface(CERAMIC))
                .collect(),
        }
    }
}

/// The finial of an orb of `radius`, about the orb's centre: a collar on the
/// crown, a stem, a ball and a point.
fn finial(radius: f32) -> [Ellipsoid; 4] {
    let scaled = |x: f32, y: f32, z: f32| (x * radius, y * radius, z * radius);
    [
        Ellipsoid::new(scaled(0.26, 0.06, 0.26), scaled(0.0, 0.975, 0.0)),
        Ellipsoid::new(scaled(0.04, 0.15, 0.04), scaled(0.0, 1.13, 0.0)),
        Ellipsoid::ball(0.09 * radius, Vector3::y() * 1.3 * radius),
        Ellipsoid::new(scaled(0.022, 0.1, 0.022), scaled(0.0, 1.45, 0.0)),
    ]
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
    part = finial(r).into_iter().fold(part, gilt);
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
        Self::fitted_finial(self.radius);
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let centre = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        let model = Self::model(self.radius, materials);
        let (orb, _) = Self::ball(self.radius).spawn(world, centre, model);
        vec![orb]
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![("glazed_orb", sculpture(GlazedOrbDef::default_radius()))]
}

#[cfg(test)]
mod tests {
    use nalgebra::UnitQuaternion;

    use super::*;
    use crate::debug::DebugLines;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::{
        PhysicsConfig, PhysicsWorld, RigidBodyHandle, SequentialStepper, Stepper,
    };

    const FRAME: f32 = 1.0 / 60.0;
    const RADIUS: f32 = 0.55;
    /// How high over the ball's centre the finial's tip is drawn, m.
    const TIP: f32 = 1.55 * RADIUS;

    /// An orb on flat ground, its finial turned `tipped` from straight up,
    /// touching the ground with whichever reaches lowest, ball or finial.
    struct Set {
        world: PhysicsWorld,
        orb: RigidBodyHandle,
        /// Where its body's origin lies from the ball's centre, in its frame.
        moved: Vector3<f32>,
    }

    impl Set {
        fn down(tipped: f32) -> Self {
            // Sleep would freeze it wherever it first slowed, at the top of
            // a rock.
            let mut config = PhysicsConfig::default();
            config.sleep.enabled = false;
            let mut world = PhysicsWorld::new(config);
            let (orb, moved) = GlazedOrbDef::ball(RADIUS).create_body(&mut world, Point3::origin());
            let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), tipped);
            let height = RADIUS.max(-TIP * tipped.cos()) + 0.005;
            let body = world.body_mut(orb).expect("the orb");
            body.set_rotation(turn);
            body.set_position(Point3::from(Vector3::y() * height + turn * moved));
            world.wake_body(orb);
            Self { world, orb, moved }
        }

        fn run(&mut self, seconds: f32) {
            let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
            let ground = FlatQuadGeometry::new(20.0);
            let mut debug = DebugLines::default();
            for _ in 0..(seconds / FRAME) as usize {
                stepper.step(&mut self.world, FRAME, &ground, &[], &[], &mut debug);
            }
        }

        /// How high the ball's centre is, m, and how far up its finial
        /// points: 1 for straight up.
        fn lies(&self) -> (f32, f32) {
            let body = self.world.body(self.orb).expect("the orb");
            let centre = body.position() - body.rotation() * self.moved;
            (centre.y, (body.rotation() * Vector3::y()).y)
        }
    }

    #[test]
    fn stood_on_its_finial_it_is_held_up_by_it() {
        let mut orb = Set::down(std::f32::consts::PI);
        orb.run(0.3);
        let (height, _) = orb.lies();
        assert!(
            height > 0.97 * TIP,
            "its ball is {height} m up, its finial {TIP} m long"
        );
    }

    #[test]
    fn it_turns_upright_from_its_side_from_its_finial_and_from_upside_down() {
        // Where it lies on ball and finial both.
        let on_both = std::f32::consts::FRAC_PI_2 + (RADIUS / TIP).asin();
        let upside_down = std::f32::consts::PI - 0.05;
        for tipped in [std::f32::consts::FRAC_PI_2, on_both, upside_down] {
            let mut orb = Set::down(tipped);
            orb.run(12.0);
            let (height, up) = orb.lies();
            assert!(up > 0.97, "set down at {tipped} rad, it points {up} up");
            assert!((height - RADIUS).abs() < 0.02, "it rests {height} m up");
        }
    }
}
