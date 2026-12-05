//! Fence post spawnable — terrain-anchored vertical cylinder.
//!
//! The post is pinned to the terrain surface via a Fixed constraint, with
//! its bottom third buried in terrain. While anchored it passes through the
//! ground, which only the weld stands in for; on release it meets the ground
//! again, whole.
//!
//! Uses two materials: bark (round its side) and cross-section (the end
//! grain of its caps, with wood rings).
//!
//! ```text
//!   half_height, radius ──▶ side (Cylinder) + two caps (Disc) ──▶ sculpture,
//!                           one per size (SculptCache)
//!                       ──▶ prism hull of the side's faces ──▶ collider
//! ```

use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::sync::{Arc, LazyLock};

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::shared::textures::seed_from_ground;
use super::shared::textures::Rgb;
use super::{MaterialCtx, Spawnable};
use crate::collision::convex_hull::prism_hull;
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, TerrainAnchored, Velocity,
};
use crate::core::error::EngineResult;
use crate::physics::{ColliderDesc, ConstraintKind, RigidBodyDesc};
use crate::rendering::material::MaterialId;
use crate::rendering::substance::{self, ColliderSubstance, Substance};
use crate::sculpture::{millimetres, Part, SculptCache, Sculpted, Sculpture, Slot};
use crate::shape::{Cylinder, Disc};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::utils::noise::fbm_2d_periodic;

const TEXTURE_SIZE: u32 = 256;
/// Sides round the post, drawn at its finest and in its collider.
const SIDES: u32 = 16;
/// Slots of its materials: the bark and the end grain.
const BARK: Slot = Slot(0);
const END_GRAIN: Slot = Slot(1);
/// Fraction of the post buried below the terrain surface.
const BURIED_FRACTION: f32 = 1.0 / 3.0;

#[derive(Deserialize)]
pub struct FencePostDef {
    /// Position (x, z). Y is determined by terrain surface height.
    pub pos: (f32, f32),
    #[serde(default = "FencePostDef::default_half_height")]
    pub half_height: f32,
    #[serde(default = "FencePostDef::default_radius")]
    pub radius: f32,
    #[serde(default = "FencePostDef::default_density")]
    pub density: f32,
}

impl FencePostDef {
    pub fn default_half_height() -> f32 {
        0.5
    }
    pub fn default_radius() -> f32 {
        0.08
    }
    pub fn default_density() -> f32 {
        800.0
    }

    /// The one declaration of what this object is made of. The collider takes
    /// the coefficients and the material takes the finish and grain, so the two
    /// cannot drift apart.
    ///
    /// Pine: a fence post is a softwood stake, and its grain runs along the
    /// post rather than being projected from the world — which the substance
    /// knows and the call site does not have to.
    fn substance(&self) -> Substance {
        substance::PINE.with_density(self.density)
    }

    /// The post sculpted, once a run for each size of post.
    fn sculpted(&self) -> Arc<Sculpted> {
        static SCULPTED: LazyLock<SculptCache<(i32, i32)>> = LazyLock::new(SculptCache::new);
        let key = (millimetres(self.half_height), millimetres(self.radius));
        SCULPTED.get(key, || sculpture(self.half_height, self.radius))
    }
}

impl Spawnable for FencePostDef {
    fn material_count(&self) -> usize {
        2
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let seed = seed_from_ground(self.pos, 0);

        let bark_pixels = generate_bark_texture(seed);
        let bark_tex =
            ctx.textures
                .create_from_rgba(TEXTURE_SIZE, TEXTURE_SIZE, &bark_pixels, true)?;
        let bark_mat = ctx.materials.register(self.substance().material(bark_tex));

        let cross_pixels = generate_cross_section_texture(seed);
        let cross_tex =
            ctx.textures
                .create_from_rgba(TEXTURE_SIZE, TEXTURE_SIZE, &cross_pixels, true)?;
        let cross_mat = ctx.materials.register(self.substance().material(cross_tex));

        Ok(vec![bark_mat, cross_mat])
    }

    fn sculpt_looks(&self) {
        self.sculpted();
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let surface_y = {
            let terrain = world.read_resource::<TerrainWorld>();
            terrain.mesh_surface_height_at(self.pos.0, self.pos.1)
        };

        let Some(surface_y) = surface_y else {
            return Vec::new();
        };

        let full_height = self.half_height * 2.0;
        let buried_depth = full_height * BURIED_FRACTION;

        // Body center is at the geometric center of the full post.
        let center_y = surface_y - buried_depth + self.half_height;
        let initial_pos = Point3::new(self.pos.0, center_y, self.pos.1);

        let model = Arc::new(self.sculpted().model(materials, Vector3::zeros()));

        // A prism of the mesh's own sides, not a capsule: a capsule's domed
        // top sits a full radius below the drawn flat one at its rim, and
        // anything set on the post would balance on the dome and roll off.
        let post = prism_hull(SIDES as u16, self.radius, self.half_height);
        let collider = ColliderDesc::convex_hull(Arc::new(post)).of(&self.substance());

        let (body_handle, anchor_handle, upright_handle) = {
            let mut physics = world.write_resource::<PhysicsResource>();

            // Welded with its foot in the ground, which it passes through
            // until released: the weld holds it where the ground would.
            let body_desc = RigidBodyDesc::dynamic()
                .position(initial_pos)
                .gravity_scale(1.0)
                .linear_damping(0.01)
                .angular_damping(0.05)
                .ignores_static(true);

            let body_handle = physics.world.create_body(body_desc);
            physics.world.attach_collider(body_handle, collider);

            // Pin the bottom of the post to its buried position.
            let local_anchor = Vector3::new(0.0, -self.half_height, 0.0);
            let world_anchor = Point3::new(self.pos.0, surface_y - buried_depth, self.pos.1);

            let fixed_handle = physics.world.create_constraint(ConstraintKind::world_fixed(
                body_handle,
                world_anchor,
                local_anchor,
                &UnitQuaternion::identity(),
                0.0,
                f32::MAX,
            ));

            (body_handle, fixed_handle, fixed_handle)
        };

        // Check terrain slightly below the surface so the sample is inside solid voxels.
        let anchor_check = Point3::new(self.pos.0, surface_y - 0.1, self.pos.1);

        vec![world
            .create_entity()
            .with(Position(Vector3::new(
                initial_pos.x,
                initial_pos.y,
                initial_pos.z,
            )))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation::default())
            .with(RigidBodyComponent(body_handle))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .with(TerrainAnchored {
                constraints: vec![anchor_handle, upright_handle],
                anchor_points: vec![anchor_check],
                released_model: None,
            })
            .build()]
    }
}

// ---------------------------------------------------------------------------
// Texture generation
// ---------------------------------------------------------------------------

/// Bark texture for the cylinder barrel.
///
/// Layers vertical fibrous grain with coarse bark ridges, knots, and
/// weathering to produce a rough, organic tree-trunk look.
fn generate_bark_texture(seed: u32) -> Vec<u8> {
    let size = TEXTURE_SIZE;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);

    // Colour palette: varied browns from pale heartwood to dark bark.
    let light_bark = Rgb::new(0.50, 0.36, 0.22);
    let mid_bark = Rgb::new(0.38, 0.25, 0.14);
    let dark_bark = Rgb::new(0.22, 0.14, 0.08);
    let ridge_colour = Rgb::new(0.18, 0.10, 0.06);

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;

            // Fine vertical grain: high horizontal frequency, low vertical.
            let fine_grain = fbm_2d_periodic(u * 20.0, v * 3.0, 3, 0.5, 2.0, seed, Some(20));

            // Coarse bark ridges: wide vertical bands that shift horizontally.
            let ridge_warp = fbm_2d_periodic(
                u * 3.0,
                v * 1.5,
                2,
                0.4,
                2.0,
                seed.wrapping_add(10),
                Some(3),
            );
            let ridge = ((u * 8.0 + ridge_warp * 1.5).sin() * 0.5 + 0.5).powi(3);

            // Large-scale colour variation across the surface.
            let broad_variation = fbm_2d_periodic(
                u * 2.0,
                v * 2.0,
                2,
                0.5,
                2.0,
                seed.wrapping_add(20),
                Some(2),
            );

            // Blend base colour from light to mid based on broad variation.
            let t_base = (broad_variation * 0.5 + 0.5).clamp(0.0, 1.0);
            let base = light_bark.lerp(mid_bark, t_base);

            // Apply fine grain darkening.
            let grain_factor = 0.80 + fine_grain * 0.20;
            let mut colour = base.scale(grain_factor);

            // Blend in dark bark ridges.
            let ridge_t = (ridge * 0.7).clamp(0.0, 1.0);
            colour = colour.lerp(ridge_colour, ridge_t);

            // Occasional dark patches (simulating damage, lichen, etc.).
            let patches = fbm_2d_periodic(
                u * 6.0,
                v * 6.0,
                3,
                0.6,
                2.0,
                seed.wrapping_add(30),
                Some(6),
            );
            if patches > 0.35 {
                let patch_t = ((patches - 0.35) / 0.3).clamp(0.0, 0.4);
                colour = colour.lerp(dark_bark, patch_t);
            }

            // Weathering: slight desaturation and lightening at the top (v≈0).
            let weather_gradient = (1.0 - v).powi(3) * 0.12;
            let weathered = Rgb::new(0.55, 0.48, 0.40);
            colour = colour.lerp(weathered, weather_gradient);

            colour.write_rgba(&mut pixels);
        }
    }
    pixels
}

/// Cross-section texture for the flat caps.
///
/// Concentric growth rings radiating from a slightly off-center pith,
/// with radial cracks and a paler heartwood colour.
fn generate_cross_section_texture(seed: u32) -> Vec<u8> {
    let size = TEXTURE_SIZE;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);

    let heartwood = Rgb::new(0.65, 0.50, 0.32);
    let ring_light = Rgb::new(0.58, 0.44, 0.28);
    let ring_dark = Rgb::new(0.40, 0.28, 0.16);
    let pith_colour = Rgb::new(0.50, 0.38, 0.24);

    // Slightly off-center pith for a natural look.
    let pith_noise = fbm_2d_periodic(0.5, 0.5, 1, 0.5, 2.0, seed.wrapping_add(50), Some(1));
    let pith_x = 0.5 + pith_noise * 0.06;
    let pith_y =
        0.5 + fbm_2d_periodic(0.3, 0.7, 1, 0.5, 2.0, seed.wrapping_add(51), Some(1)) * 0.06;

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;

            let dx = u - pith_x;
            let dy = v - pith_y;
            let dist = (dx * dx + dy * dy).sqrt();

            // Growth rings: sinusoidal bands that warp slightly.
            let angle = dy.atan2(dx);
            let ring_warp = fbm_2d_periodic(
                angle * 2.0 / TAU + 0.5,
                dist * 4.0,
                2,
                0.4,
                2.0,
                seed.wrapping_add(60),
                Some(2),
            ) * 0.02;
            let ring_dist = dist + ring_warp;
            let ring_phase = (ring_dist * 7.0).fract();
            // Sharper transition: thin dark line for each ring boundary.
            let ring_t = if ring_phase < 0.15 {
                (ring_phase / 0.15).powi(2)
            } else {
                1.0 - ((ring_phase - 0.15) / 0.85).powi(2) * 0.3
            };

            // Blend between light and dark ring colours.
            let ring_colour = ring_dark.lerp(ring_light, ring_t);

            // Blend heartwood toward center (paler, less ring contrast).
            let heartwood_t = (1.0 - (dist * 3.0).min(1.0)).powi(2);
            let mut colour = ring_colour.lerp(heartwood, heartwood_t * 0.5);

            // Pith: small dark spot at center.
            if dist < 0.03 {
                let pith_t = 1.0 - (dist / 0.03);
                colour = colour.lerp(pith_colour, pith_t * 0.6);
            }

            // Radial cracks: thin dark lines radiating from center.
            let crack_noise = fbm_2d_periodic(
                angle * 3.0 / TAU + 0.5,
                0.5,
                3,
                0.5,
                2.0,
                seed.wrapping_add(70),
                Some(3),
            );
            let crack_sharpness = (crack_noise - 0.42).abs();
            if crack_sharpness < 0.008 && dist > 0.05 {
                let crack_t = (1.0 - crack_sharpness / 0.008) * 0.5;
                let crack_fade = (dist * 2.5).min(1.0); // cracks widen toward edge
                colour = colour.lerp(ring_dark, crack_t * crack_fade);
            }

            // Mask to circle: darken outside the disc radius.
            let edge_dist = (dist - 0.45).max(0.0) / 0.05;
            if edge_dist > 0.0 {
                colour = colour.scale(1.0 - edge_dist.min(1.0) * 0.4);
            }

            // Subtle noise for natural variation.
            let noise = fbm_2d_periodic(
                u * 8.0,
                v * 8.0,
                2,
                0.3,
                2.0,
                seed.wrapping_add(80),
                Some(8),
            );
            colour = colour.scale(0.94 + noise * 0.06);

            colour.write_rgba(&mut pixels);
        }
    }
    pixels
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![(
        "fence_post",
        sculpture(
            FencePostDef::default_half_height(),
            FencePostDef::default_radius(),
        ),
    )]
}

/// A post of `half_height` and `radius` about its centre: bark round its
/// side, end grain on its caps.
///
/// The bark runs once round from +X towards +Z in `u` and from the top down
/// in `v`; each cap's end grain lies across it with `u` along +X and `v`
/// along +Z seen from above, and along -Z on the bottom cap.
fn sculpture(half_height: f32, radius: f32) -> Sculpture {
    let top = Vector3::y() * half_height;
    // A cylinder's texture runs from its start, round from its basis's
    // first axis: run from the top down and turned a quarter, round from
    // +X towards +Z.
    let side = Cylinder::new(top, -top, radius, SIDES);
    let side_turned = Isometry3::rotation(Vector3::y() * FRAC_PI_2);
    let cap = Disc::new(radius, SIDES);
    let bottom = Isometry3::from_parts(
        Translation3::from(-top),
        UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI),
    );
    Sculpture::new().part(
        Part::new()
            .shape_at(side, side_turned, BARK)
            .shape_at(
                cap.clone(),
                Isometry3::translation(0.0, half_height, 0.0),
                END_GRAIN,
            )
            .shape_at(cap, bottom, END_GRAIN),
    )
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector2;

    use super::*;
    use crate::geometry::widest_u_span;
    use crate::model::Mesh;

    const HALF_HEIGHT: f32 = 1.0;
    const RADIUS: f32 = 0.1;

    /// Each slot's finest mesh of a post 2 m tall.
    fn meshes() -> Vec<(Slot, Mesh)> {
        sculpture(HALF_HEIGHT, RADIUS)
            .sculpt()
            .meshes_at(0)
            .map(|(_, slot, mesh)| (slot, mesh.clone()))
            .collect()
    }

    /// The texture goes once round: no face spans more than its own share of
    /// u, the seam's included.
    #[test]
    fn the_texture_wraps_once_round_without_a_backwards_face() {
        let (_, side) = meshes()
            .into_iter()
            .find(|(slot, _)| *slot == BARK)
            .unwrap();
        assert!(widest_u_span(&side.vertices, &side.indices) <= 1.0 / SIDES as f32 + 1e-5);
    }

    /// The bark once round from +X towards +Z and from the top down; the
    /// end grain across each cap, `v` along +Z on top and -Z below.
    #[test]
    fn its_textures_lie_where_they_always_did() {
        for (slot, mesh) in meshes() {
            for vertex in &mesh.vertices {
                let p = vertex.pos;
                let expected = if slot == BARK {
                    let round = p.z.atan2(p.x).rem_euclid(TAU) / TAU;
                    Vector2::new(round, (HALF_HEIGHT - p.y) / (2.0 * HALF_HEIGHT))
                } else {
                    let across = p.z.signum() * vertex.normal.y.signum();
                    Vector2::new(
                        0.5 + 0.5 * p.x / RADIUS,
                        0.5 + 0.5 * across * p.z.abs() / RADIUS,
                    )
                };
                let mut found = vertex.tex_coords;
                if slot == BARK && found.x > 0.999 && expected.x < 0.001 {
                    found.x = 0.0;
                }
                assert!(
                    (found - expected).norm() < 1e-3,
                    "{slot:?} at {p:?}: {found:?}, not {expected:?}"
                );
            }
        }
    }
}
