//! A giant garden banana, as long as a person: a peel swept along an arc
//! with a three-lobed section, capped at its cut stem and blossom tip, its
//! peel painted matte in ochre. It collides as a few hulls fitted to the peel
//! (`docs/COLLIDER_FIT.md`), its body's origin at their centre of mass.
//!
//! ```text
//!   BananaShape ──sculpture──▶ peel Sheet (round × along) + two cap Sheets,
//!                              mottled, valleys shaded ──sculpt (cached)──▶ Model
//!                                                           │ (by shape, cached)
//!                                   hulls ◀── HullFitter ◀──┘
//! ```
//!
//! `visual_bench fruit` shows it beside the other fruit.

use std::f32::consts::TAU;
use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector2, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::shared::finish::ColliderSurface;
use super::shared::juicy::JuicyLooks;
use super::shared::textures::seed_from_position;
use super::shared::textures::Rgb;
use super::{MaterialCtx, Spawnable};
use crate::burst::{Burstable, Juice};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::fit::{model_triangles, Drawn, Fitted, Fitter, HullFitter, HullLimits, Tolerance};
use crate::model::Model;
use crate::physics::RigidBodyDesc;
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{Material, MaterialId, SurfaceFinish};
use crate::rendering::physical_finish::PhysicalSurface;
use crate::resources::textures::TextureManager;
use crate::sculpture::{
    millimetres, MadeOnce, Mottle, Part, SculptCache, Sculpted, Sculpture, Slot, Spot, Tint,
};
use crate::shape::Sheet;
use crate::stains::StainKind;
use crate::systems::PhysicsResource;
use crate::utils::math::smoothstep;
use crate::utils::noise::fbm_2d_periodic;

const TEXTURE_SIZE: u32 = 512;

/// The peel's slot: the only one its look has.
const PEEL_SLOT: Slot = Slot(0);

/// What tells one shape from another: length and thickness in millimetres,
/// curvature in milliradians.
type ShapeKey = [i32; 3];

/// Bananas sculpted, by shape and the seed of their mottle.
static SCULPTED: LazyLock<SculptCache<(ShapeKey, u32)>> = LazyLock::new(SculptCache::new);

/// What bananas collide as, by shape: the mottle only tints the peel.
static FITTED: LazyLock<MadeOnce<ShapeKey, Fitted>> = LazyLock::new(MadeOnce::new);

/// What bounds its colliders: hulls enough to follow its arc, and corners
/// enough to be round in the belly. What is left is the inside of its curve,
/// which they bridge by up to 3.5 cm. To hold 2 cm all over takes twice the
/// hulls, each one more to test against whatever the fruit rolls into.
const LIMITS: HullLimits = HullLimits {
    hulls: 4,
    corners: 48,
};

/// The peel's finish: matte, like paint on a panel. It is set here and not
/// derived from the peel's low friction, which would make it shine.
const PEEL: SurfaceFinish = SurfaceFinish {
    roughness: 0.85,
    metallic: 0.0,
};

/// Its flesh's finish: soft and only a little glossy.
const FLESH_FINISH: SurfaceFinish = SurfaceFinish {
    roughness: 0.45,
    metallic: 0.0,
};

/// Its flesh's colour, linear.
const FLESH: Colour = Colour::new(0.7, 0.56, 0.28, 1.0);

/// What its juice is in the air, linear: a cream mush.
const SPRAY: Vector3<f32> = Vector3::new(0.6, 0.5, 0.25);

/// Its burst's size against its thickness: what its splat, spray and
/// pieces are scaled by, as a fruit's are by its radius.
const BURST_RADIUS: f32 = 2.0;

/// How much of its length its splat lies along, against its arc.
const CHORD: f32 = 0.9;

/// The peel's microstructure: fine and soft.
const PEEL_GRAIN: GrainSpec = GrainSpec::STONE.with_scale(1.4).with_strength(0.2);

/// Patches of the peel's paint along the fruit, per length of it, and how
/// far they lighten or darken and warm or cool it.
const MOTTLE_PATCHES: f32 = 3.5;
const MOTTLE_VALUE: f32 = 0.2;
const MOTTLE_WARMTH: f32 = 0.12;

/// How much light the valleys between the ridges lose, as a share.
const VALLEY_SHADE: f32 = 0.3;

/// Cross-sections along the body, and along the stem, each span of either
/// about as long as the other's.
const LENGTH_RINGS: u32 = 32;
/// Divisions around each cross-section.
const RADIAL_SEGMENTS: u32 = 20;

/// Radius of the blunt blossom tip, as a fraction of `thickness`.
const TIP_RADIUS_FRACTION: f32 = 0.09;
/// Radius of the shoulder the stem grows out of, as a fraction of `thickness`.
/// Much fatter than the blossom end — the body barely narrows before the stem.
const NECK_RADIUS_FRACTION: f32 = 0.34;
/// Exponent of the blossom-end taper. Lower values keep the body fat for longer.
const TAPER_POWER: f32 = 0.32;
/// Fraction of the body over which it swells from the neck to full thickness.
const NECK_SWELL_LENGTH: f32 = 0.4;
/// Depth of the three longitudinal ridges, as a fraction of the local radius.
const RIDGE_AMPLITUDE: f32 = 0.09;
/// Fraction of the body over which the ridges fade in from the neck.
const RIDGE_FADE: f32 = 0.25;

/// Length of the stem, in units of the body's normalised length. The stem
/// occupies `t` in `-STEM_SPAN..0`, continuing the same arc.
const STEM_SPAN: f32 = 0.2;
/// Spans of cross-sections along the stem.
const STEM_RINGS: u32 = 6;
/// Waist depth of the stem, as a fraction of its base radius.
const STEM_WAIST: f32 = 0.24;
/// Flare of the woody cut end, as a fraction of the stem's base radius.
const STEM_FLARE: f32 = 0.28;

#[derive(Deserialize)]
pub struct BananaDef {
    pub pos: (f32, f32, f32),
    /// Arc length of the centreline, in metres.
    #[serde(default = "BananaDef::default_length")]
    pub length: f32,
    /// Cross-section radius at the belly, in metres.
    #[serde(default = "BananaDef::default_thickness")]
    pub thickness: f32,
    /// Total sweep angle of the centreline arc, in radians. Larger is bendier.
    #[serde(default = "BananaDef::default_curvature")]
    pub curvature: f32,
    /// 0 = green and unripe, 1 = deeply spotted and brown.
    #[serde(default = "BananaDef::default_ripeness")]
    pub ripeness: f32,
    #[serde(default = "BananaDef::default_density")]
    pub density: f32,
    #[serde(default = "BananaDef::default_restitution")]
    pub restitution: f32,
    #[serde(default = "BananaDef::default_friction")]
    pub friction: f32,
}

impl BananaDef {
    pub fn default_length() -> f32 {
        2.2
    }
    pub fn default_thickness() -> f32 {
        0.26
    }
    pub fn default_curvature() -> f32 {
        1.5
    }
    pub fn default_ripeness() -> f32 {
        0.4
    }
    /// A banana is a little lighter than water: it floats, low.
    pub fn default_density() -> f32 {
        950.0
    }
    pub fn default_restitution() -> f32 {
        0.1
    }
    /// Bananas are famously bad at holding onto the floor.
    pub fn default_friction() -> f32 {
        0.15
    }

    fn shape(&self) -> BananaShape {
        BananaShape {
            length: self.length.max(0.05),
            thickness: self.thickness.max(0.005),
            curvature: self.curvature.clamp(0.05, 3.0),
        }
    }

    /// A banana at `pos`, everything else its default.
    pub fn at(pos: (f32, f32, f32)) -> Self {
        Self {
            pos,
            length: Self::default_length(),
            thickness: Self::default_thickness(),
            curvature: Self::default_curvature(),
            ripeness: Self::default_ripeness(),
            density: Self::default_density(),
            restitution: Self::default_restitution(),
            friction: Self::default_friction(),
        }
    }

    /// Its peel: the painted texture under a matte finish.
    pub fn material(&self, textures: &TextureManager) -> EngineResult<Material> {
        let pixels = peel_texture(
            self.ripeness.clamp(0.0, 1.0),
            seed_from_position(self.pos, 0),
        );
        let texture = textures.create_from_rgba(TEXTURE_SIZE, TEXTURE_SIZE, &pixels, true)?;
        Ok(Material::textured(texture)
            .with_finish(PEEL)
            .with_grain(PEEL_GRAIN))
    }

    /// How it looks, drawn in `material` (registered from
    /// [`Self::material`]), lying on its belly, its arc's middle at the
    /// origin.
    pub fn model(&self, material: MaterialId) -> Model {
        self.sculpted().model(&[material], Vector3::zeros())
    }

    /// It sculpted, once a run for each shape and seed.
    fn sculpted(&self) -> Arc<Sculpted> {
        let shape = self.shape();
        let seed = seed_from_position(self.pos, 1);
        SCULPTED.get((shape.key(), seed), || shape.sculpture(seed))
    }

    /// What it collides as, in the frame of [`Self::model`]: hulls fitted to
    /// the look, once a run for each shape.
    fn fitted(&self) -> Arc<Fitted> {
        FITTED.get_or_make(self.shape().key(), || {
            let mut triangles = Vec::new();
            model_triangles(&self.model(MaterialId(0)), &mut triangles);
            HullFitter::new(LIMITS).fit(&Drawn::new(triangles), Tolerance::STANDING)
        })
    }

    /// What it bursts into at `radius`, drawn in its peel and flesh
    /// `materials` (in [`Spawnable::create_materials`]'s order): cream mush
    /// and its peel lying open in long strips.
    fn juice(&self, radius: f32, materials: &[MaterialId]) -> Juice {
        self.juicy_looks(radius, materials).juice(radius)
    }

    /// How what it bursts into at `radius` looks, in its peel and flesh
    /// `materials`.
    fn juicy_looks(&self, radius: f32, materials: &[MaterialId]) -> JuicyLooks {
        JuicyLooks {
            skin: (Colour::WHITE, materials[0]),
            flesh: (FLESH, materials[1]),
            beaded: false,
            mottle: Mottle {
                frequency: 2.0 / radius,
                value: 0.12,
                warmth: 0.2,
                seed: seed_from_position(self.pos, 2),
            },
            stain: StainKind::Banana,
            spray: SPRAY,
        }
    }

    /// The radius it bursts at.
    fn burst_radius(&self) -> f32 {
        self.shape().thickness * BURST_RADIUS
    }

    /// What its colliders are made of.
    fn surface(&self) -> PhysicalSurface {
        PhysicalSurface {
            restitution: self.restitution,
            friction: self.friction,
            density: self.density,
        }
    }
}

impl Spawnable for BananaDef {
    fn material_count(&self) -> usize {
        2
    }

    /// Its peel, and its flesh for when it bursts.
    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(vec![
            ctx.materials.register(self.material(ctx.textures)?),
            ctx.materials
                .register(Material::coloured(Colour::WHITE).with_finish(FLESH_FINISH)),
        ])
    }

    fn sculpt_looks(&self) {
        self.fitted();
        self.sculpted();
        let radius = self.burst_radius();
        // The materials a burst is drawn in do not enter its pieces' sculptures.
        let looks = self.juicy_looks(radius, &[MaterialId(0); 2]);
        looks.pieces_sculpted(radius).for_each(drop);
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let initial_pos = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        let fitted = self.fitted();

        let (body_handle, moved) = {
            let mut physics = world.write_resource::<PhysicsResource>();

            let body_handle = physics.world.create_body(
                RigidBodyDesc::dynamic()
                    .position(initial_pos)
                    .gravity_scale(1.0)
                    .linear_damping(0.02)
                    .angular_damping(0.01),
            );

            for collider in fitted.colliders() {
                physics
                    .world
                    .attach_collider(body_handle, collider.with_physical_surface(self.surface()));
            }
            // The body's origin goes to its centre of mass, down in the belly
            // from the arc's middle; the look follows it.
            let moved = physics.world.recenter_on_colliders(body_handle);

            (body_handle, moved)
        };
        let model = self.sculpted().model(&materials[..1], moved);

        let radius = self.burst_radius();
        let burstable = Burstable::new(self.juice(radius, materials), radius)
            .long(Vector3::x_axis(), 0.5 * self.shape().length * CHORD);
        vec![world
            .create_entity()
            .with(Position(initial_pos.coords + moved))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation::default())
            .with(RigidBodyComponent(body_handle))
            .with(ModelInstance::new(Arc::new(model)))
            .with(Renderable)
            .with(burstable)
            .build()]
    }
}

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

/// The banana as a circular arc swept by a tapering, three-lobed cross-section.
///
/// The arc lies in the XY plane with its centre of curvature above, so the
/// fruit rests on its belly with both tips pointing up. The origin is at the
/// midpoint of the arc's vertical extent.
#[derive(Clone, Copy)]
struct BananaShape {
    length: f32,
    thickness: f32,
    curvature: f32,
}

impl BananaShape {
    fn key(&self) -> ShapeKey {
        [
            millimetres(self.length),
            millimetres(self.thickness),
            (self.curvature * 1000.0).round() as i32,
        ]
    }

    fn arc_radius(&self) -> f32 {
        self.length / self.curvature
    }

    /// Vertical distance from the belly to the tips.
    fn rise(&self) -> f32 {
        self.arc_radius() * (1.0 - (self.curvature * 0.5).cos())
    }

    /// Angle along the arc at normalised length `t` in 0..1.
    fn arc_angle(&self, t: f32) -> f32 {
        (t - 0.5) * self.curvature
    }

    /// Centreline point at normalised length `t`.
    fn centreline(&self, t: f32) -> Vector3<f32> {
        let a = self.arc_angle(t);
        let r = self.arc_radius();
        Vector3::new(r * a.sin(), r * (1.0 - a.cos()) - self.rise() * 0.5, 0.0)
    }

    /// Unit tangent of the centreline at normalised length `t`.
    fn tangent(&self, t: f32) -> Vector3<f32> {
        let a = self.arc_angle(t);
        Vector3::new(a.cos(), a.sin(), 0.0)
    }

    /// Cross-section radius at normalised length `t`, before ridge modulation.
    ///
    /// Negative `t` is the stem. Both the stem's waist and the body's swell use
    /// smoothstep, which flattens to zero slope at `t = 0`, so the two meet
    /// without a shoulder rather than merely without a step.
    fn radius(&self, t: f32) -> f32 {
        let neck = self.thickness * NECK_RADIUS_FRACTION;

        if t < 0.0 {
            let u = (-t / STEM_SPAN).clamp(0.0, 1.0);
            return neck * (1.0 - STEM_WAIST * smoothstep(0.0, 1.0, u) + STEM_FLARE * u.powi(4));
        }

        // The body swells out of the neck over the first stretch, then holds
        // full thickness until the blossom end tapers to a point.
        let swell = NECK_RADIUS_FRACTION
            + (1.0 - NECK_RADIUS_FRACTION) * smoothstep(0.0, 1.0, t / NECK_SWELL_LENGTH);
        let tip_taper = TIP_RADIUS_FRACTION
            + (1.0 - TIP_RADIUS_FRACTION)
                * (1.0 - (2.0 * t - 1.0).max(0.0).powi(2)).powf(TAPER_POWER);

        self.thickness * swell * tip_taper
    }

    /// Ridge depth at normalised length `t`. The ridges fade out towards the
    /// neck so the stem is a plain round shaft.
    fn ridge_amplitude(&self, t: f32) -> f32 {
        RIDGE_AMPLITUDE * (t / RIDGE_FADE).clamp(0.0, 1.0)
    }

    /// How open to the sky the surface is at `t` and `theta`: 1 on a ridge,
    /// less in the valley between two, as deep as the ridges stand there.
    fn valley_openness(&self, t: f32, theta: f32) -> f32 {
        let valley = 0.5 - 0.5 * (3.0 * theta).cos();
        1.0 - VALLEY_SHADE * valley * self.ridge_amplitude(t) / RIDGE_AMPLITUDE
    }

    /// Texture `v` coordinate for a point at normalised length `t`, mapping the
    /// stem and body together onto 0..1.
    fn texture_v(t: f32) -> f32 {
        (t + STEM_SPAN) / (1.0 + STEM_SPAN)
    }

    /// Surface point at normalised length `t` and cross-section angle `theta`.
    ///
    /// `theta = 0` faces the inside of the curve (the top of a resting banana).
    fn surface(&self, t: f32, theta: f32) -> Vector3<f32> {
        self.centreline(t) + self.rim_offset(t, theta)
    }

    /// Offset from the centreline out to the surface.
    fn rim_offset(&self, t: f32, theta: f32) -> Vector3<f32> {
        let a = self.arc_angle(t);
        let inward = Vector3::new(-a.sin(), a.cos(), 0.0);
        let side = Vector3::z();
        let radius = self.radius(t) * (1.0 + self.ridge_amplitude(t) * (3.0 * theta).cos());
        radius * (theta.cos() * inward + theta.sin() * side)
    }

    /// Outward surface normal, from finite differences of [`Self::surface`].
    fn normal(&self, t: f32, theta: f32) -> Vector3<f32> {
        const DELTA: f32 = 1e-3;
        let t_lo = (t - DELTA).max(-STEM_SPAN);
        let t_hi = (t + DELTA).min(1.0);

        let d_theta = self.surface(t, theta + DELTA) - self.surface(t, theta - DELTA);
        let d_t = self.surface(t_hi, theta) - self.surface(t_lo, theta);

        let normal = d_theta.cross(&d_t);
        if normal.magnitude_squared() < 1e-12 {
            return self.rim_offset(t, theta).normalize();
        }

        let normal = normal.normalize();
        if normal.dot(&self.rim_offset(t, theta)) < 0.0 {
            -normal
        } else {
            normal
        }
    }

    /// Its look: the peel round and along it, closed by a flat cap over
    /// the stem's cut end and one over the blossom tip, mottled with
    /// `seed` and shaded in the valleys between its ridges.
    fn sculpture(self, seed: u32) -> Sculpture {
        let peel = Part::new()
            .shape(self.peel(), PEEL_SLOT)
            .shape(self.cap(-STEM_SPAN), PEEL_SLOT)
            .shape(self.cap(1.0), PEEL_SLOT)
            .tint(
                PEEL_SLOT,
                Mottle {
                    frequency: MOTTLE_PATCHES / self.length,
                    value: MOTTLE_VALUE,
                    warmth: MOTTLE_WARMTH,
                    seed,
                },
            )
            .tint(PEEL_SLOT, Valleys(self));
        Sculpture::new().part(peel)
    }

    /// The peel, stem and body: `u` round it from the inside of the curve,
    /// `v` from the stem's cut end to the blossom tip, as its texture runs.
    fn peel(self) -> Sheet {
        Sheet::new(RADIAL_SEGMENTS, STEM_RINGS + LENGTH_RINGS, move |at| {
            let (t, theta) = (at.y * (1.0 + STEM_SPAN) - STEM_SPAN, at.x * TAU);
            (self.surface(t, theta), self.normal(t, theta))
        })
    }

    /// The flat cap closing the end at normalised length `t`, from the
    /// peel's edge (`v` 0) in to its middle (`v` 1), facing out along the
    /// fruit. Its texture is the end row of the peel's.
    fn cap(self, t: f32) -> Sheet {
        let outward = if t > 0.5 {
            self.tangent(t)
        } else {
            -self.tangent(t)
        };
        Sheet::new(RADIAL_SEGMENTS, 1, move |at| {
            let rim = self.rim_offset(t, at.x * TAU);
            (self.centreline(t) + rim * (1.0 - at.y), outward)
        })
        .uv_scale(Vector2::new(1.0, 0.0))
    }

    /// Where on the peel `point` lies: its normalised length `t` and its
    /// angle `theta` round the section, as [`Self::surface`] takes them.
    fn locate(&self, point: Vector3<f32>) -> (f32, f32) {
        let r = self.arc_radius();
        let centre = Vector3::new(0.0, r - self.rise() * 0.5, 0.0);
        let from = point - centre;
        let angle = from.x.atan2(-from.y);
        let t = (angle / self.curvature + 0.5).clamp(-STEM_SPAN, 1.0);
        let a = self.arc_angle(t);
        let inward = Vector3::new(-a.sin(), a.cos(), 0.0);
        let offset = point - self.centreline(t);
        (t, offset.z.atan2(offset.dot(&inward)))
    }
}

/// The shade in the valleys between the peel's ridges, as deep as the
/// ridges stand there.
struct Valleys(BananaShape);

impl Tint for Valleys {
    fn mark(&self, spot: &Spot) -> (Vector3<f32>, f32) {
        let (t, theta) = self.0.locate(spot.pos);
        (Vector3::repeat(self.0.valley_openness(t, theta)), 1.0)
    }
}

// ---------------------------------------------------------------------------
// Procedural peel texture
// ---------------------------------------------------------------------------

/// The peel as painted: ochre, olive when unripe, umber patches and dark
/// ends as it ripens, with the unevenness of pigment laid by hand. `u` wraps
/// round the circumference, `v` runs stem to tip. Colours are sRGB.
fn peel_texture(ripeness: f32, seed: u32) -> Vec<u8> {
    let size = TEXTURE_SIZE;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);

    let green = Rgb::new(0.46, 0.50, 0.19);
    let ochre = Rgb::new(0.86, 0.65, 0.19);
    // The warmer ground the ochre is laid over, showing through in patches.
    let ground = Rgb::new(0.78, 0.47, 0.17);
    let umber = Rgb::new(0.33, 0.20, 0.09);
    let stem = Rgb::new(0.34, 0.30, 0.14);
    let tip = Rgb::new(0.20, 0.13, 0.07);

    // Where the stem band ends, and how far the woody colour bleeds into the
    // peel across the neck.
    let stem_v = BananaShape::texture_v(0.0);
    const NECK_FADE: f32 = 0.12;
    // How far the ground shows through the ochre at most, and how much a
    // ridge's edge darkens.
    const GROUND_SHOW: f32 = 0.55;
    const RIDGE_LINE: f32 = 0.16;

    // Patches start appearing part-way through ripening, then spread quickly.
    let patch_threshold = 0.72 - 0.45 * (ripeness - 0.35).max(0.0) / 0.65;

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;

            let mut colour = green.lerp(ochre, ripeness.clamp(0.0, 1.0).powf(0.6));

            // Broad soft patches of the ground under the ochre.
            let under = fbm_2d_periodic(
                u * 3.0,
                v * 4.0,
                3,
                0.5,
                2.0,
                seed.wrapping_add(31),
                Some(3),
            );
            colour = colour.lerp(
                ground,
                GROUND_SHOW * ripeness * smoothstep(0.0, 1.0, 0.5 + under),
            );

            // Longitudinal fibre streaks running stem to tip.
            let streak = fbm_2d_periodic(u * 8.0, v * 2.0, 3, 0.5, 2.0, seed, Some(8));
            colour = colour.scale(0.92 + 0.14 * streak);

            // A darker line along each ridge's edge, as a painter draws one.
            let ridge = (0.5 + 0.5 * (3.0 * TAU * u).cos()).powi(12);
            colour = colour.scale(1.0 - RIDGE_LINE * ridge);

            // Blotchy ripening patches.
            let patches = fbm_2d_periodic(
                u * 10.0,
                v * 10.0,
                4,
                0.55,
                2.0,
                seed.wrapping_add(17),
                Some(10),
            );
            if patches > patch_threshold {
                let strength =
                    ((patches - patch_threshold) / (1.0 - patch_threshold)).clamp(0.0, 1.0);
                colour = colour.lerp(umber, smoothstep(0.0, 1.0, strength * 1.5) * 0.85);
            }

            // The stem band is woody, fading into the peel across the neck.
            let stem_blend = ((stem_v + NECK_FADE - v) / NECK_FADE).clamp(0.0, 1.0);
            colour = colour.lerp(stem, stem_blend.powf(0.7));

            // The blossom tip and the cut end of the stem both go near-black.
            let end_blend = if v > 0.95 {
                (v - 0.95) / 0.05
            } else {
                ((0.02 - v) / 0.02).max(0.0)
            };
            colour = colour.lerp(tip, end_blend.clamp(0.0, 1.0).powf(0.6));

            colour.write_rgba(&mut pixels);
        }
    }

    pixels
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    let banana = BananaDef::at((0.0, 0.0, 0.0));
    vec![(
        "banana",
        banana.shape().sculpture(seed_from_position(banana.pos, 1)),
    )]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::breakage;
    use crate::burst::{Blow, BurstThresholds, Rind, Verdict};
    use crate::collision::Triangle;
    use crate::debug::DebugLines;
    use crate::fit::{gauge, Collided, Shapes};
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::{RigidBodyHandle, SequentialStepper, Stepper};
    use crate::water::buoyancy::{lift, StillWater};

    /// The worst a banana dropped from `height` (its middle above flat
    /// ground) comes to, over the seconds it takes to land and settle.
    fn dropped(height: f32) -> Verdict {
        const FRAME: f32 = 1.0 / 60.0;
        let (world, body, _) = spawned(&BananaDef::at((0.0, height, 0.0)));
        let mut physics = world.write_resource::<PhysicsResource>();
        physics.world.wake_body(body);
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let ground = FlatQuadGeometry::new(20.0);
        let mut debug = DebugLines::default();
        let thresholds = BurstThresholds::default();
        let mut worst = Verdict::Holds;
        for _ in 0..(3.0 / FRAME) as usize {
            stepper.step(&mut physics.world, FRAME, &ground, &[], &[], &mut debug);
            if let Some(blow) = Blow::hardest(&physics.world, body, &thresholds) {
                match blow.verdict(&Rind::Whole, &thresholds) {
                    Verdict::Bursts => return Verdict::Bursts,
                    Verdict::Splits => worst = Verdict::Splits,
                    Verdict::Holds => {}
                }
            }
        }
        worst
    }

    #[test]
    fn a_banana_dropped_off_a_terrace_bursts() {
        assert_eq!(dropped(5.0), Verdict::Bursts);
    }

    #[test]
    fn a_banana_set_down_holds() {
        assert_eq!(dropped(0.6), Verdict::Holds);
    }

    #[test]
    fn a_banana_floats_low() {
        let (world, body, _) = spawned(&BananaDef::at((0.0, 0.0, 0.0)));
        let physics = world.read_resource::<PhysicsResource>();
        let deep = StillWater {
            surface: 10.0,
            floor: -10.0,
        };
        let weight = physics.world.body(body).unwrap().mass() * 9.81;
        let under = weight / lift(&physics.world, body, &deep);
        assert!((0.9..1.0).contains(&under), "{under} of it is under water");
    }

    #[test]
    fn a_banana_bursts_along_its_length() {
        let banana = BananaDef::at((0.0, 0.0, 0.0));
        let juice = banana.juice(0.5, &[MaterialId(0), MaterialId(1)]);
        assert_eq!(juice.stain, StainKind::Banana);
        assert!(!juice.pieces.is_empty());
    }

    /// The valley shade finds where on the peel a point is: the point
    /// at any `t` and `theta` is located back at them.
    #[test]
    fn a_point_on_the_peel_is_located() {
        let shape = test_shape();
        for t in [-0.15, 0.0, 0.3, 0.7, 0.95] {
            for theta in [-2.5f32, -1.0, 0.0, 0.5, 2.0] {
                let (found_t, found_theta) = shape.locate(shape.surface(t, theta));
                assert!((found_t - t).abs() < 1e-3, "t {t}: {found_t}");
                assert!(
                    (found_theta - theta).abs() < 1e-3,
                    "theta {theta}: {found_theta}"
                );
            }
        }
    }

    fn test_shape() -> BananaShape {
        BananaDef::at((0.0, 0.0, 0.0)).shape()
    }

    /// Every triangle must wind so its geometric normal agrees with the
    /// shaded vertex normals, or it gets back-face culled. Those meeting at
    /// a cap's middle have no area, and no facing.
    #[test]
    fn triangles_face_outward() {
        let mesh = test_shape().sculpture(0).sculpt().rest_mesh(0, PEEL_SLOT);
        let (vertices, indices) = (&mesh.vertices, &mesh.indices);

        for tri in indices.chunks(3) {
            let [a, b, c] = [tri[0], tri[1], tri[2]].map(|i| vertices[i as usize].pos.xyz());
            let geometric = (b - a).cross(&(c - a));
            if geometric.magnitude() < 1e-12 {
                continue;
            }

            let shaded: Vector3<f32> = tri
                .iter()
                .map(|&i| vertices[i as usize].normal)
                .sum::<Vector3<f32>>();
            assert!(
                geometric.normalize().dot(&shaded.normalize()) > 0.0,
                "triangle wound inward"
            );
        }
    }

    /// The stem must join the neck without a step in radius, and must stay a
    /// slim shaft over its whole length.
    #[test]
    fn stem_profile_is_continuous_and_slim() {
        let shape = test_shape();
        let neck = shape.radius(0.0);

        assert!(
            (shape.radius(-1e-4) - neck).abs() < 1e-4,
            "step at the neck"
        );

        for i in 0..=20 {
            let t = -STEM_SPAN * i as f32 / 20.0;
            let radius = shape.radius(t);
            assert!(
                radius > 0.0 && radius < neck * (1.0 + STEM_FLARE) + 1e-5,
                "stem radius {radius} out of range at t={t}"
            );
        }

        // No shoulder: the profile flattens out on both sides of the junction,
        // so the stem grows out of the body rather than being stuck onto it.
        let slope = |a: f32, b: f32| (shape.radius(b) - shape.radius(a)).abs() / (b - a);
        let gentle = 0.05 * shape.thickness;
        assert!(slope(-2e-3, -1e-3) < gentle, "stem side kinks at the neck");
        assert!(slope(1e-3, 2e-3) < gentle, "body side kinks at the neck");

        // The waist is thinner than both the neck and the flared cut end.
        assert!(shape.radius(-STEM_SPAN * 0.5) < neck);
        assert!(shape.radius(-STEM_SPAN * 0.5) < shape.radius(-STEM_SPAN));
    }

    /// Where the bananas below are placed.
    const AT: Vector3<f32> = Vector3::new(2.0, 1.0, -1.0);

    /// The banana as a level places it by default, and the test arena's two
    /// others: a straighter one and a short one.
    fn placed() -> [BananaDef; 3] {
        let default = || BananaDef::at((AT.x, AT.y, AT.z));
        [
            default(),
            BananaDef {
                ripeness: 0.05,
                curvature: 1.1,
                ..default()
            },
            BananaDef {
                ripeness: 0.95,
                length: 1.7,
                ..default()
            },
        ]
    }

    /// How near its look what it collides as stays: furthest out where it
    /// bridges the inside of its curve.
    const FITS_WITHIN: Tolerance = Tolerance {
        proud: 0.035,
        sunk: 0.025,
    };

    /// `banana` in a world of its own: its body, and what is drawn of it in
    /// the body's frame.
    fn spawned(banana: &BananaDef) -> (World, RigidBodyHandle, Vec<Triangle>) {
        let mut world = World::new();
        breakage::register(&mut world);
        world.insert(PhysicsResource::default());
        let entity = banana.spawn(&mut world, &[MaterialId(0), MaterialId(1)])[0];
        let body = world
            .read_storage::<RigidBodyComponent>()
            .get(entity)
            .unwrap()
            .0;
        let mut triangles = Vec::new();
        let looks = world.read_storage::<ModelInstance>();
        model_triangles(&looks.get(entity).unwrap().model, &mut triangles);
        drop(looks);
        (world, body, triangles)
    }

    #[test]
    fn a_banana_collides_as_it_is_drawn_out_to_its_blossom_tip() {
        for banana in placed() {
            let (world, body, drawn) = spawned(&banana);
            let physics = world.read_resource::<PhysicsResource>();
            let rigid = physics.world.body(body).unwrap();
            let collided = Shapes::new(rigid.colliders().iter().map(|&handle| {
                let collider = physics.world.collider(handle).unwrap();
                (*collider.offset(), collider.shape().solid().clone())
            }));

            let fit = gauge(&Drawn::new(drawn), &collided, FITS_WITHIN.spacing());
            assert!(FITS_WITHIN.holds(&fit), "{fit:?}");

            let tip = Point3::from(banana.shape().centreline(1.0)) + AT - rigid.position().coords;
            let bare = collided.outside(tip);
            assert!(bare < FITS_WITHIN.sunk, "{bare} m of the tip is bare");
        }
    }

    #[test]
    fn a_banana_turns_about_its_centre_of_mass_and_is_drawn_where_it_is_placed() {
        for banana in placed() {
            let (world, body, drawn) = spawned(&banana);
            let mut placed = Vec::new();
            model_triangles(&banana.model(MaterialId(0)), &mut placed);
            let mut physics = world.write_resource::<PhysicsResource>();
            let origin = physics.world.body(body).unwrap().position().coords;
            let strayed = drawn
                .iter()
                .zip(&placed)
                .map(|(drawn, placed)| (drawn.v0 + origin - (placed.v0 + AT)).norm())
                .fold(0.0, f32::max);
            assert!(strayed < 1e-4, "drawn {strayed} m off");

            let off = physics.world.recenter_on_colliders(body).norm();
            assert!(off < 1e-3, "its origin is {off} m off its centre of mass");
        }
    }
}
