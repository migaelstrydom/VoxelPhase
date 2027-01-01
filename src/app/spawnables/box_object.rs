//! Box-family spawnables: Box, Crate, HeavyCrate, Plank.
//!
//! All share one look, a plain box (`box_model`), and the box-style material
//! system; the other spawnables built of plain boxes (towers, walls, jenga,
//! dominoes, pyramids, the house, moving platforms) draw theirs with it too.

use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World};

use super::shared::finish::{ColliderSurface, MaterialSurface};
use super::shared::firewood::{BurnsApart, Firewood};
use super::shared::loose_block::LooseBlock;
use super::shared::orientation::Yaw;
use super::shared::textures::*;
use super::{MaterialCtx, Spawnable};
use crate::collision::ConvexShape;
use crate::core::error::EngineResult;
use crate::level::BoxStyle;
use crate::model::Model;
use crate::physics::ColliderDesc;
use crate::rendering::material::{Material, MaterialId, MaterialManagerBuilder};
use crate::rendering::physical_finish::PhysicalSurface;
use crate::resources::textures::TextureManager;
use crate::sculpture::{millimetres, Part, SculptCache, Sculpted, Sculpture, Slot};
use crate::shape::Block;
use crate::utils::noise::fbm_2d_periodic;

const TEXTURE_SIZE: u32 = 128;

/// The one material a plain box is drawn in.
const FACES: Slot = Slot(0);

/// Every box in the family shares this feel; only density separates them.
/// Densities here are gameplay values rather than physical ones — a crate at
/// 50 kg/m3 is a tenth of real timber — which is why none of them reads as
/// metal however metallic its texture looks.
const CRATE_RESTITUTION: f32 = 0.2;
const CRATE_FRICTION: f32 = 0.6;

/// A light wooden crate.
pub const CRATE_SURFACE: PhysicalSurface = PhysicalSurface {
    restitution: CRATE_RESTITUTION,
    friction: CRATE_FRICTION,
    density: 50.0,
};

/// The same crate, three times the mass.
pub const HEAVY_CRATE_SURFACE: PhysicalSurface = PhysicalSurface {
    restitution: CRATE_RESTITUTION,
    friction: CRATE_FRICTION,
    density: 150.0,
};

/// Solid timber, and the heaviest of the family.
pub const PLANK_SURFACE: PhysicalSurface = PhysicalSurface {
    restitution: CRATE_RESTITUTION,
    friction: CRATE_FRICTION,
    density: 500.0,
};

/// The crate feel at a caller-chosen density, for the spawnables that build
/// walls and towers out of boxes and let a level set how heavy they are.
pub const fn crate_surface_at(density: f32) -> PhysicalSurface {
    PhysicalSurface {
        restitution: CRATE_RESTITUTION,
        friction: CRATE_FRICTION,
        density,
    }
}

// ---------------------------------------------------------------------------
// Box styles — procedural texture generation
// ---------------------------------------------------------------------------

/// What a box is made of, as far as its look tells.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BoxKind {
    WoodenCrate,
    Cardboard,
    Metal,
    Gift,
    Stone,
    Brick,
    Warning,
}

/// How one box looks, a random one's style settled: its texture, and whether
/// fire takes what it is drawn as.
///
/// A pure function of its style and seed. They give the same box in any level,
/// in any order, however many other objects were built first — which is what
/// lets a level author rely on what a box looks like.
pub struct BoxLook {
    kind: BoxKind,
    /// What the rest of its texture is drawn from.
    rng: TextureRng,
}

impl BoxLook {
    /// A box of `style`, varied by `seed`.
    ///
    /// `seed` picks which of the style's variations this box gets. Derive it
    /// from something stable about the object — where it spawns, its index in
    /// a stack — so the same level file always produces the same level. A
    /// constant is the right answer for equipment that should all match.
    pub fn new(style: BoxStyle, seed: u32) -> Self {
        let mut rng = TextureRng::new(seed);
        let kind = match style {
            BoxStyle::WoodenCrate => BoxKind::WoodenCrate,
            BoxStyle::Cardboard => BoxKind::Cardboard,
            BoxStyle::Metal => BoxKind::Metal,
            BoxStyle::Gift => BoxKind::Gift,
            BoxStyle::Stone => BoxKind::Stone,
            BoxStyle::Brick => BoxKind::Brick,
            BoxStyle::Warning => BoxKind::Warning,
            BoxStyle::Random => match rng.pick(7) {
                0 => BoxKind::WoodenCrate,
                1 => BoxKind::Cardboard,
                2 => BoxKind::Metal,
                3 => BoxKind::Gift,
                4 => BoxKind::Stone,
                5 => BoxKind::Brick,
                _ => BoxKind::Warning,
            },
        };
        Self { kind, rng }
    }

    /// Whether it is drawn as something that burns.
    pub fn burns(&self) -> bool {
        match self.kind {
            BoxKind::WoodenCrate | BoxKind::Cardboard | BoxKind::Gift => true,
            BoxKind::Metal | BoxKind::Stone | BoxKind::Brick | BoxKind::Warning => false,
        }
    }

    /// Its material, finished as `surface` has it feel.
    pub fn material(
        self,
        surface: PhysicalSurface,
        textures: &TextureManager,
        materials: &mut MaterialManagerBuilder,
    ) -> EngineResult<MaterialId> {
        let pixels = self.pixels();
        let texture = textures.create_from_rgba(TEXTURE_SIZE, TEXTURE_SIZE, &pixels, true)?;
        let material = Material::textured(texture).with_derived_finish(surface);
        Ok(materials.register(material))
    }

    fn pixels(mut self) -> Vec<u8> {
        let rng = &mut self.rng;
        match self.kind {
            BoxKind::WoodenCrate => generate_wooden_crate(rng),
            BoxKind::Cardboard => generate_cardboard_box(rng),
            BoxKind::Metal => generate_metal_container(rng),
            BoxKind::Gift => generate_gift_box(rng),
            BoxKind::Stone => generate_stone_block(rng),
            BoxKind::Brick => generate_brick_block(rng),
            BoxKind::Warning => generate_warning_box(rng),
        }
    }
}

// ---------------------------------------------------------------------------
// The plain box's look
// ---------------------------------------------------------------------------

/// A plain box of `half` extents about its centre, drawn in `material`, the
/// texture once across each face: the look of every box-built spawnable.
/// Sculpted once a run for each size, to the millimetre.
pub fn box_model(half: Vector3<f32>, material: MaterialId) -> Arc<Model> {
    Arc::new(box_sculpted(half).model(&[material], Vector3::zeros()))
}

/// The plain box of `half` extents [`box_model`] draws, sculpted once a run
/// for each size, to the millimetre.
pub fn box_sculpted(half: Vector3<f32>) -> Arc<Sculpted> {
    static SCULPTED: LazyLock<SculptCache<[i32; 3]>> = LazyLock::new(SculptCache::new);
    SCULPTED.get(half.map(millimetres).into(), || box_sculpture(half))
}

/// A plain box of `half` extents about its centre, in one slot.
pub(crate) fn box_sculpture(half: Vector3<f32>) -> Sculpture {
    Sculpture::new().part(Part::new().shape(Block::new(half), FACES))
}

// ---------------------------------------------------------------------------
// Shared spawn helper
// ---------------------------------------------------------------------------

/// A plain box standing loose in the world.
pub struct LooseBox {
    pub centre: Point3<f32>,
    pub half_extents: Vector3<f32>,
    pub yaw: Yaw,
    pub material: MaterialId,
    pub surface: PhysicalSurface,
    /// Whether fire takes it ([`BoxLook::burns`]).
    pub burns: bool,
}

impl LooseBox {
    pub fn spawn(self, world: &mut World) -> Entity {
        let surface = self.surface;
        let look = box_sculpted(self.half_extents).looks(&[self.material]);
        let look = Arc::new(look.into_iter().next().expect("a box is one part"));
        if !self.burns {
            let (entity, _) = LooseBlock {
                centre: self.centre,
                rotation: self.yaw.rotation(),
                collider: ColliderDesc::box_shape(self.half_extents).with_physical_surface(surface),
                look,
            }
            .spawn(world);
            return entity.build();
        }
        Firewood {
            centre: self.centre,
            rotation: self.yaw.rotation(),
            shape: ConvexShape::Box {
                half_extents: self.half_extents,
            },
            look,
            bulk: None,
            burns: BurnsApart {
                inside: self.material,
                made_of: move |shape: ColliderDesc| shape.with_physical_surface(surface),
            },
        }
        .spawn(world)
    }
}

// ---------------------------------------------------------------------------
// BoxDef
// ---------------------------------------------------------------------------

#[derive(Deserialize)]
pub struct BoxDef {
    pub pos: (f32, f32, f32),
    pub half_extents: (f32, f32, f32),
    /// Rotation about `+Y`, in degrees. Meaningful for any box that is not a
    /// cube; a rotated segment adds its own yaw to this.
    #[serde(default)]
    pub yaw: f32,
    #[serde(default)]
    pub style: BoxStyle,
    #[serde(default = "BoxDef::default_density")]
    pub density: f32,
    #[serde(default = "BoxDef::default_restitution")]
    pub restitution: f32,
    #[serde(default = "BoxDef::default_friction")]
    pub friction: f32,
}

impl BoxDef {
    pub fn default_density() -> f32 {
        50.0
    }
    pub fn default_restitution() -> f32 {
        0.2
    }
    pub fn default_friction() -> f32 {
        0.6
    }

    /// Its half extents in its own frame, before yaw.
    fn half_extents(&self) -> Vector3<f32> {
        let (x, y, z) = self.half_extents;
        Vector3::new(x, y, z)
    }

    /// The one declaration of this box's physics, shading included.
    fn surface(&self) -> PhysicalSurface {
        PhysicalSurface {
            restitution: self.restitution,
            friction: self.friction,
            density: self.density,
        }
    }

    fn look(&self) -> BoxLook {
        BoxLook::new(self.style, seed_from_position(self.pos, 0))
    }
}

impl Spawnable for BoxDef {
    fn material_count(&self) -> usize {
        1
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let material = self
            .look()
            .material(self.surface(), ctx.textures, ctx.materials)?;
        Ok(vec![material])
    }

    fn sculpt_looks(&self) {
        box_sculpted(self.half_extents());
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let loose = LooseBox {
            centre: Point3::new(self.pos.0, self.pos.1, self.pos.2),
            half_extents: self.half_extents(),
            yaw: Yaw::degrees(self.yaw),
            material: materials[0],
            surface: self.surface(),
            burns: self.look().burns(),
        };
        vec![loose.spawn(world)]
    }
}

// ---------------------------------------------------------------------------
// CrateDef
// ---------------------------------------------------------------------------

#[derive(Deserialize)]
pub struct CrateDef {
    pub pos: (f32, f32, f32),
    /// Cube half-extent.
    pub size: f32,
}

impl CrateDef {
    fn look(&self) -> BoxLook {
        BoxLook::new(BoxStyle::WoodenCrate, seed_from_position(self.pos, 0))
    }
}

impl Spawnable for CrateDef {
    fn material_count(&self) -> usize {
        1
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let material = self
            .look()
            .material(CRATE_SURFACE, ctx.textures, ctx.materials)?;
        Ok(vec![material])
    }

    fn sculpt_looks(&self) {
        box_sculpted(Vector3::repeat(self.size));
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let loose = LooseBox {
            centre: Point3::new(self.pos.0, self.pos.1, self.pos.2),
            half_extents: Vector3::repeat(self.size),
            yaw: Yaw::default(),
            material: materials[0],
            surface: CRATE_SURFACE,
            burns: self.look().burns(),
        };
        vec![loose.spawn(world)]
    }
}

// ---------------------------------------------------------------------------
// HeavyCrateDef
// ---------------------------------------------------------------------------

#[derive(Deserialize)]
pub struct HeavyCrateDef {
    pub pos: (f32, f32, f32),
    pub size: f32,
}

impl HeavyCrateDef {
    fn look(&self) -> BoxLook {
        BoxLook::new(BoxStyle::Metal, seed_from_position(self.pos, 0))
    }
}

impl Spawnable for HeavyCrateDef {
    fn material_count(&self) -> usize {
        1
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let material = self
            .look()
            .material(HEAVY_CRATE_SURFACE, ctx.textures, ctx.materials)?;
        Ok(vec![material])
    }

    fn sculpt_looks(&self) {
        box_sculpted(Vector3::repeat(self.size));
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let loose = LooseBox {
            centre: Point3::new(self.pos.0, self.pos.1, self.pos.2),
            half_extents: Vector3::repeat(self.size),
            yaw: Yaw::default(),
            material: materials[0],
            surface: HEAVY_CRATE_SURFACE,
            burns: self.look().burns(),
        };
        vec![loose.spawn(world)]
    }
}

// ---------------------------------------------------------------------------
// PlankDef
// ---------------------------------------------------------------------------

/// Half a plank's thickness, in metres.
pub const PLANK_HALF_THICKNESS: f32 = 0.3;

#[derive(Deserialize)]
pub struct PlankDef {
    pub pos: (f32, f32, f32),
    /// Extent along the plank's own `+X` before yaw.
    pub length: f32,
    /// Extent along its own `+Z`.
    pub width: f32,
    /// Rotation about `+Y`, in degrees.
    #[serde(default)]
    pub yaw: f32,
}

impl PlankDef {
    /// Its half extents in its own frame, before yaw.
    fn half_extents(&self) -> Vector3<f32> {
        Vector3::new(self.length * 0.5, PLANK_HALF_THICKNESS, self.width * 0.5)
    }

    fn look(&self) -> BoxLook {
        BoxLook::new(BoxStyle::WoodenCrate, seed_from_position(self.pos, 0))
    }
}

impl Spawnable for PlankDef {
    fn material_count(&self) -> usize {
        1
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let material = self
            .look()
            .material(PLANK_SURFACE, ctx.textures, ctx.materials)?;
        Ok(vec![material])
    }

    fn sculpt_looks(&self) {
        box_sculpted(self.half_extents());
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let loose = LooseBox {
            centre: Point3::new(self.pos.0, self.pos.1, self.pos.2),
            half_extents: self.half_extents(),
            yaw: Yaw::degrees(self.yaw),
            material: materials[0],
            surface: PLANK_SURFACE,
            burns: self.look().burns(),
        };
        vec![loose.spawn(world)]
    }
}

// ---------------------------------------------------------------------------
// Texture generators (moved from old box_entity.rs)
// ---------------------------------------------------------------------------

fn generate_wooden_crate(rng: &mut TextureRng) -> Vec<u8> {
    let size = TEXTURE_SIZE;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);

    let hue = rng.range(-0.06, 0.06);
    let base = Rgb::new(0.62 + hue, 0.44 + hue * 0.5, 0.25);
    let seed_a = rng.u32();
    let seed_b = rng.u32();

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;

            let grain = fbm_2d_periodic(u * 8.0, v * 24.0, 4, 0.55, 2.0, seed_a, Some(8));
            let variation = fbm_2d_periodic(u * 4.0, v * 4.0, 3, 0.5, 2.0, seed_b, Some(4));

            let wood_factor = 0.75 + grain * 0.25;
            let hue_shift = (variation - 0.5) * 0.08;

            let mut c = Rgb::new(
                (base.r + hue_shift) * wood_factor,
                (base.g + hue_shift * 0.5) * wood_factor,
                base.b * wood_factor,
            );

            c = c.scale(1.0 - plank_border(u, v, 0.03) * 0.45);
            c = c.scale(1.0 - corner_bracket(u, v) * 0.5);
            c = c.scale(edge_vignette(u, v));

            c.write_rgba(&mut pixels);
        }
    }
    pixels
}

fn generate_cardboard_box(rng: &mut TextureRng) -> Vec<u8> {
    let size = TEXTURE_SIZE;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);

    let warmth = rng.range(-0.04, 0.04);
    let base = Rgb::new(0.76 + warmth, 0.65 + warmth, 0.48);
    let tape = Rgb::new(0.72, 0.62, 0.42);
    let seed = rng.u32();

    let tape_horizontal = rng.flip();

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;

            let fibre = fbm_2d_periodic(u * 16.0, v * 16.0, 3, 0.4, 2.5, seed, Some(16));
            let c_factor = 0.88 + fibre * 0.12;
            let mut c = base.scale(c_factor);

            let tape_coord = if tape_horizontal { v } else { u };
            let tape_dist = (tape_coord - 0.5).abs();
            if tape_dist < 0.06 {
                let tape_blend = 1.0 - (tape_dist / 0.06);
                c = c.lerp(tape, tape_blend * 0.7);
            }

            let ridge = ((v * size as f32 * 0.5).sin() * 0.5 + 0.5) * 0.05;
            c = c.scale(1.0 - ridge);

            let fold_v = fold_line(v, 0.18, 0.015);
            let fold_v2 = fold_line(v, 0.82, 0.015);
            c = c.scale(1.0 - (fold_v + fold_v2) * 0.25);

            c = c.scale(edge_vignette(u, v));
            c.write_rgba(&mut pixels);
        }
    }
    pixels
}

fn generate_metal_container(rng: &mut TextureRng) -> Vec<u8> {
    let size = TEXTURE_SIZE;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);

    let tint = rng.pick(3);
    let base = match tint {
        0 => Rgb::new(0.52, 0.55, 0.62),
        1 => Rgb::new(0.50, 0.58, 0.52),
        _ => Rgb::new(0.58, 0.55, 0.50),
    };
    let seed = rng.u32();

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;

            let brush = fbm_2d_periodic(u * 6.0, v * 30.0, 3, 0.5, 2.0, seed, Some(6));
            let scratches = fbm_2d_periodic(u * 20.0, v * 20.0, 2, 0.3, 2.0, seed + 7, Some(20));
            let c_factor = 0.82 + brush * 0.12 + scratches * 0.06;
            let mut c = base.scale(c_factor);

            let seam = plank_border(u, v, 0.02);
            c = c.scale(1.0 - seam * 0.35);

            let rivet = rivet_pattern(u, v, size);
            c = c.scale(1.0 - rivet * 0.3);

            c = c.scale(edge_vignette(u, v));
            c.write_rgba(&mut pixels);
        }
    }
    pixels
}

fn generate_gift_box(rng: &mut TextureRng) -> Vec<u8> {
    let size = TEXTURE_SIZE;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);

    let hue = rng.range(0.0, 6.0);
    let base = hue_to_rgb(hue, 0.65, 0.85);
    let ribbon = Rgb::new(0.95, 0.92, 0.55);
    let seed = rng.u32();

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;

            let pattern = fbm_2d_periodic(u * 12.0, v * 12.0, 2, 0.4, 2.0, seed, Some(12));
            let c_factor = 0.92 + pattern * 0.08;
            let mut c = base.scale(c_factor);

            let ribbon_h = (v - 0.5).abs() < 0.045;
            let ribbon_v = (u - 0.5).abs() < 0.045;
            if ribbon_h || ribbon_v {
                c = c.lerp(ribbon, 0.85);
            }

            let cx = (u - 0.5) * 2.0;
            let cy = (v - 0.5) * 2.0;
            let dist_sq = cx * cx + cy * cy;
            if dist_sq < 0.04 {
                let bow_blend = 1.0 - (dist_sq / 0.04).sqrt();
                c = c.lerp(ribbon.scale(1.1), bow_blend * 0.9);
            }

            c = c.scale(edge_vignette(u, v));
            c.write_rgba(&mut pixels);
        }
    }
    pixels
}

fn generate_stone_block(rng: &mut TextureRng) -> Vec<u8> {
    let size = TEXTURE_SIZE;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);

    let warmth = rng.range(-0.05, 0.05);
    let base = Rgb::new(0.58 + warmth, 0.56 + warmth, 0.54 + warmth);
    let seed = rng.u32();

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;

            let rock = fbm_2d_periodic(u * 8.0, v * 8.0, 5, 0.6, 2.0, seed, Some(8));
            let detail = fbm_2d_periodic(u * 16.0, v * 16.0, 3, 0.4, 2.0, seed + 3, Some(16));

            let c_factor = 0.70 + rock * 0.20 + detail * 0.10;
            let mut c = base.scale(c_factor);

            let crack = crack_pattern(u, v, seed + 11);
            c = c.scale(1.0 - crack * 0.4);

            let edge = border_band(u, v, 0.06);
            c = c.scale(1.0 - edge * 0.25);

            c = c.scale(edge_vignette(u, v));
            c.write_rgba(&mut pixels);
        }
    }
    pixels
}

fn generate_brick_block(rng: &mut TextureRng) -> Vec<u8> {
    let size = TEXTURE_SIZE;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);

    let hue = rng.range(-0.04, 0.04);
    let brick_colour = Rgb::new(0.72 + hue, 0.38 + hue * 0.3, 0.28);
    let mortar = Rgb::new(0.78, 0.75, 0.68);
    let seed = rng.u32();

    let rows = 4;
    let cols = 3;

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;

            let row = (v * rows as f32).floor() as i32;
            let offset = if row % 2 == 0 { 0.0 } else { 0.5 / cols as f32 };
            let brick_u = ((u + offset) * cols as f32).fract();
            let brick_v = (v * rows as f32).fract();

            let mortar_width = 0.06;
            let is_mortar = brick_u < mortar_width
                || brick_u > (1.0 - mortar_width)
                || brick_v < mortar_width
                || brick_v > (1.0 - mortar_width);

            let mut c = if is_mortar {
                let mortar_noise =
                    fbm_2d_periodic(u * 12.0, v * 12.0, 2, 0.3, 2.0, seed + 5, Some(12));
                mortar.scale(0.92 + mortar_noise * 0.08)
            } else {
                let brick_seed = hash_pair(((u + offset) * cols as f32).floor() as i32, row);
                let brick_var = (brick_seed as f32 / u32::MAX as f32) * 0.15 - 0.075;
                let noise = fbm_2d_periodic(u * 10.0, v * 10.0, 3, 0.5, 2.0, seed, Some(10));
                let factor = 0.85 + noise * 0.15;
                Rgb::new(
                    (brick_colour.r + brick_var) * factor,
                    (brick_colour.g + brick_var * 0.5) * factor,
                    brick_colour.b * factor,
                )
            };

            c = c.scale(edge_vignette(u, v));
            c.write_rgba(&mut pixels);
        }
    }
    pixels
}

fn generate_warning_box(rng: &mut TextureRng) -> Vec<u8> {
    let size = TEXTURE_SIZE;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);

    // Hazard yellow on black, and only that. The colourway is what the style
    // *means* — a blue stripe is not a warning — so it is not a thing to vary.
    // What varies with the seed is the wear and how coarse the stripes are.
    let colour_a = Rgb::new(0.90, 0.75, 0.15);
    let colour_b = Rgb::new(0.20, 0.20, 0.20);
    let seed = rng.u32();
    let num_stripes = rng.range(4.0, 8.0).round();

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;

            let stripe = ((u + v) * num_stripes).fract();
            let blend = if stripe < 0.5 { 0.0 } else { 1.0 };
            let mut c = colour_a.lerp(colour_b, blend);

            let wear = fbm_2d_periodic(u * 10.0, v * 10.0, 3, 0.5, 2.0, seed, Some(10));
            c = c.scale(0.88 + wear * 0.12);

            let border = border_band(u, v, 0.05);
            c = c.scale(1.0 - border * 0.3);

            c = c.scale(edge_vignette(u, v));
            c.write_rgba(&mut pixels);
        }
    }
    pixels
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`). One, the plain box, at a
/// crate's size; every box-built spawnable draws its boxes with it.
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![("box_object", box_sculpture(Vector3::repeat(0.5)))]
}

#[cfg(test)]
mod tests {
    use specs::WorldExt;

    use super::*;
    use crate::app::breakage;
    use crate::fire::components::Flammable;
    use crate::systems::PhysicsResource;

    /// What a box is drawn as is what it is: fire takes the crate, and leaves
    /// the metal one beside it.
    #[test]
    fn only_a_box_that_looks_as_if_it_burns_is_flammable() {
        let mut world = World::new();
        breakage::register(&mut world);
        world.insert(PhysicsResource::default());
        let mut burns = |style: BoxStyle| {
            let def = BoxDef {
                pos: (0.0, 1.0, 0.0),
                half_extents: (0.5, 0.5, 0.5),
                style,
                yaw: 0.0,
                density: BoxDef::default_density(),
                restitution: BoxDef::default_restitution(),
                friction: BoxDef::default_friction(),
            };
            let spawned = def.spawn(&mut world, &[MaterialId(0)])[0];
            world.read_storage::<Flammable>().contains(spawned)
        };
        assert!(burns(BoxStyle::WoodenCrate) && burns(BoxStyle::Cardboard));
        assert!(!burns(BoxStyle::Metal) && !burns(BoxStyle::Stone));
    }

    /// The property the whole seed exists for. Before it, every generator drew
    /// from the global `rand`, so a level's textures depended on how many
    /// objects had been baked before them — three platforms asking for the same
    /// hazard stripe came back yellow, red and blue, and adding an unrelated
    /// object to the level file reshuffled which got which.
    #[test]
    fn a_style_and_a_seed_are_all_a_box_texture_depends_on() {
        for style in [
            BoxStyle::WoodenCrate,
            BoxStyle::Cardboard,
            BoxStyle::Metal,
            BoxStyle::Gift,
            BoxStyle::Stone,
            BoxStyle::Brick,
            BoxStyle::Warning,
            BoxStyle::Random,
        ] {
            let first = BoxLook::new(style, 12345).pixels();
            // Bake something else in between: under the old scheme this is
            // exactly what moved the stream on and changed the answer.
            let _ = BoxLook::new(BoxStyle::Gift, 999).pixels();
            let again = BoxLook::new(style, 12345).pixels();
            assert_eq!(first, again, "{style:?} is not a function of its seed");
        }
    }

    /// And the seed must actually do something, or every crate in a wall would
    /// be the same crate.
    #[test]
    fn a_different_seed_is_a_different_box() {
        let a = BoxLook::new(BoxStyle::WoodenCrate, 1).pixels();
        let b = BoxLook::new(BoxStyle::WoodenCrate, 2).pixels();
        assert_ne!(a, b);
    }

    /// A warning stripe is yellow and black at every seed. The style names a
    /// meaning rather than a look, and the two colourways it used to also pick
    /// from — red on white, blue on white — do not carry that meaning.
    #[test]
    fn a_warning_box_is_hazard_yellow_whatever_its_seed() {
        for seed in [0, 1, 7, 4242, u32::MAX] {
            let pixels = BoxLook::new(BoxStyle::Warning, seed).pixels();
            let brightest_blue = pixels
                .chunks_exact(4)
                .map(|px| px[2])
                .max()
                .expect("texture is not empty");
            assert!(
                brightest_blue < 128,
                "seed {seed} produced a texture with blue in it ({brightest_blue}), \
                 which means a colourway other than hazard yellow"
            );
        }
    }

    /// Two objects in different places differ; the same object is itself again
    /// on the next load, whatever else the level gained in between.
    #[test]
    fn a_position_seeds_a_box_by_where_it_is() {
        assert_eq!(
            seed_from_position((1.0, 2.0, 3.0), 0),
            seed_from_position((1.0, 2.0, 3.0), 0)
        );
        assert_ne!(
            seed_from_position((1.0, 2.0, 3.0), 0),
            seed_from_position((1.0, 2.0, 4.0), 0)
        );
        assert_ne!(
            seed_from_position((1.0, 2.0, 3.0), 0),
            seed_from_position((1.0, 2.0, 3.0), 1)
        );
    }
}
