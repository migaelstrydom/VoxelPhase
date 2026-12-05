//! Playground spinning wheel — terrain-anchored disc that spins freely.
//!
//! A flat disc pinned to the terrain via BallJoint + KeepUpright. Players can
//! spin it by pushing against it. When the terrain is destroyed, it breaks free
//! as a normal dynamic body.
//!
//! Uses three materials: painted top, painted bottom, and metallic rim.
//!
//! ```text
//!   radius, thickness ──▶ rim (Cylinder) + two faces (Disc) ──▶ sculpture,
//!                         one per size (SculptCache)
//!                     ──▶ prism hull ──▶ collider
//! ```

use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::sync::{Arc, LazyLock};

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, UnitVector3, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::shared::finish::{ColliderSurface, MaterialSurface};
use super::shared::models::{build_convex_hull, SolidFace};
use super::shared::textures::seed_from_ground;
use super::shared::textures::Rgb;
use super::{MaterialCtx, Spawnable};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, TerrainAnchored, Velocity,
};
use crate::core::error::EngineResult;
use crate::physics::{ColliderDesc, ConstraintKind, RigidBodyDesc};
use crate::rendering::material::{Material, MaterialId};
use crate::rendering::physical_finish::PhysicalSurface;
use crate::sculpture::{millimetres, Part, SculptCache, Sculpted, Sculpture, Slot};
use crate::shape::{Cylinder, Disc};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::utils::noise::fbm_2d_periodic;

const TEXTURE_SIZE: u32 = 256;
/// Sides round the drawn wheel at its finest.
const SIDES: u32 = 32;
const NUM_COLOUR_SEGMENTS: u32 = 6;

/// Restitution of the wheel's collider. Low bounce — it's meant to spin
/// freely, not bounce off the ground.
const RESTITUTION: f32 = 0.2;
/// Friction of the wheel's collider.
const FRICTION: f32 = 0.5;

/// Slots of its materials: the painted top, the painted bottom, the rim.
const TOP: Slot = Slot(0);
const BOTTOM: Slot = Slot(1);
const RIM: Slot = Slot(2);

#[derive(Deserialize)]
pub struct PlayWheelDef {
    /// Position (x, z). Y is determined by terrain surface height.
    pub pos: (f32, f32),
    #[serde(default = "PlayWheelDef::default_radius")]
    pub radius: f32,
    #[serde(default = "PlayWheelDef::default_thickness")]
    pub thickness: f32,
    #[serde(default = "PlayWheelDef::default_density")]
    pub density: f32,
    /// Height of the disc center above the terrain surface.
    #[serde(default = "PlayWheelDef::default_hub_height")]
    pub hub_height: f32,
}

impl PlayWheelDef {
    pub fn default_radius() -> f32 {
        1.0
    }
    pub fn default_thickness() -> f32 {
        0.06
    }
    pub fn default_density() -> f32 {
        2400.0
    }
    pub fn default_hub_height() -> f32 {
        0.4
    }

    /// The one declaration of this wheel's physics. The collider takes the
    /// coefficients and the material takes the finish they imply, so the two
    /// cannot drift apart.
    fn surface(&self) -> PhysicalSurface {
        PhysicalSurface {
            restitution: RESTITUTION,
            friction: FRICTION,
            density: self.density,
        }
    }

    /// The wheel sculpted, once a run for each size of wheel.
    fn sculpted(&self) -> Arc<Sculpted> {
        static SCULPTED: LazyLock<SculptCache<(i32, i32)>> = LazyLock::new(SculptCache::new);
        let key = (millimetres(self.radius), millimetres(self.thickness));
        SCULPTED.get(key, || sculpture(self.radius, self.thickness))
    }
}

impl Spawnable for PlayWheelDef {
    fn material_count(&self) -> usize {
        3
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let seed = seed_from_ground(self.pos, 0);

        let top_pixels = generate_wheel_face_texture(seed, false);
        let top_tex =
            ctx.textures
                .create_from_rgba(TEXTURE_SIZE, TEXTURE_SIZE, &top_pixels, true)?;
        let top_mat = ctx
            .materials
            .register(Material::textured(top_tex).with_derived_finish(self.surface()));

        let bot_pixels = generate_wheel_face_texture(seed, true);
        let bot_tex =
            ctx.textures
                .create_from_rgba(TEXTURE_SIZE, TEXTURE_SIZE, &bot_pixels, true)?;
        let bot_mat = ctx
            .materials
            .register(Material::textured(bot_tex).with_derived_finish(self.surface()));

        let rim_pixels = generate_rim_texture(seed);
        let rim_tex =
            ctx.textures
                .create_from_rgba(TEXTURE_SIZE, TEXTURE_SIZE, &rim_pixels, true)?;
        let rim_mat = ctx
            .materials
            .register(Material::textured(rim_tex).with_derived_finish(self.surface()));

        Ok(vec![top_mat, bot_mat, rim_mat])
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

        let half_thickness = self.thickness / 2.0;
        let center_y = surface_y + self.hub_height;
        let initial_pos = Point3::new(self.pos.0, center_y, self.pos.1);

        let model = Arc::new(self.sculpted().model(materials, Vector3::zeros()));

        let hull = build_disc_hull(self.radius, half_thickness);
        let collider =
            ColliderDesc::convex_hull(Arc::new(hull)).with_physical_surface(self.surface());

        let (body_handle, anchor_handle, upright_handle) = {
            let mut physics = world.write_resource::<PhysicsResource>();

            let body_desc = RigidBodyDesc::dynamic()
                .position(initial_pos)
                .gravity_scale(1.0)
                .linear_damping(0.01)
                .angular_damping(0.5);

            let body_handle = physics.world.create_body(body_desc);
            physics.world.attach_collider(body_handle, collider);

            let anchor_handle = physics
                .world
                .create_constraint(ConstraintKind::world_ball_joint(
                    body_handle,
                    initial_pos,
                    Vector3::zeros(),
                    0.0,
                    f32::MAX,
                ));

            let upright_handle = physics
                .world
                .create_constraint(ConstraintKind::KeepUpright {
                    body: body_handle,
                    target_up: UnitVector3::new_normalize(Vector3::y()),
                    compliance: 0.0,
                    max_impulse: f32::INFINITY,
                });

            (body_handle, anchor_handle, upright_handle)
        };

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
// Collider
// ---------------------------------------------------------------------------

/// Number of sides for the disc convex hull (top + bottom ring = 2× this).
const HULL_SIDES: usize = 16;

/// Build a regular polygon prism approximating a disc.
fn build_disc_hull(radius: f32, half_thickness: f32) -> crate::collision::ConvexHull {
    let mut vertices = Vec::with_capacity(HULL_SIDES * 2);

    // Bottom ring, then top ring.
    for ring in 0..2 {
        let y = if ring == 0 {
            -half_thickness
        } else {
            half_thickness
        };
        for i in 0..HULL_SIDES {
            let angle = i as f32 * TAU / HULL_SIDES as f32;
            vertices.push(Vector3::new(angle.cos() * radius, y, angle.sin() * radius));
        }
    }

    let n = HULL_SIDES;
    let mut faces = Vec::new();

    // Top face: indices n..2n, opposite vertex is any bottom vertex (e.g. 0).
    faces.push(SolidFace {
        vertex_indices: (n..2 * n).collect(),
        opposite_vertex: 0,
    });

    // Bottom face: indices 0..n (reversed winding), opposite vertex is any top (e.g. n).
    faces.push(SolidFace {
        vertex_indices: (0..n).rev().collect(),
        opposite_vertex: n,
    });

    // Side quads: each connects bottom[i], bottom[i+1], top[i+1], top[i].
    // Opposite vertex is the center of the opposite side — use the vertex
    // diametrically opposite on the same ring.
    for i in 0..n {
        let i_next = (i + 1) % n;
        let opposite = (i + n / 2) % n; // opposite side, bottom ring
        faces.push(SolidFace {
            vertex_indices: vec![i, i_next, i_next + n, i + n],
            opposite_vertex: opposite,
        });
    }

    build_convex_hull(&vertices, &faces)
}

// ---------------------------------------------------------------------------
// Look
// ---------------------------------------------------------------------------

/// A wheel of `radius` and `thickness` about its centre: a painted face on
/// top and below, a rim round it.
///
/// Each face's paint lies across it with `u` along +X and `v` along +Z seen
/// from above, along -Z on the bottom face; the rim's runs once round from
/// +X towards +Z in `u` and from the top down in `v`.
fn sculpture(radius: f32, thickness: f32) -> Sculpture {
    let half_thickness = thickness / 2.0;
    let top = Vector3::y() * half_thickness;
    // A cylinder's texture runs from its start, round from its basis's
    // first axis: run from the top down and turned a quarter, round from
    // +X towards +Z.
    let rim = Cylinder::new(top, -top, radius, SIDES);
    let rim_turned = Isometry3::rotation(Vector3::y() * FRAC_PI_2);
    let face = Disc::new(radius, SIDES);
    let below = Isometry3::from_parts(
        Translation3::from(-top),
        UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI),
    );
    Sculpture::new().part(
        Part::new()
            .shape_at(
                face.clone(),
                Isometry3::translation(0.0, half_thickness, 0.0),
                TOP,
            )
            .shape_at(face, below, BOTTOM)
            .shape_at(rim, rim_turned, RIM),
    )
}

// ---------------------------------------------------------------------------
// Texture generation
// ---------------------------------------------------------------------------

/// Colour palette for the wheel segments.
const SEGMENT_COLOURS: [Rgb; 6] = [
    Rgb {
        r: 0.85,
        g: 0.20,
        b: 0.18,
    }, // red
    Rgb {
        r: 0.95,
        g: 0.75,
        b: 0.15,
    }, // yellow
    Rgb {
        r: 0.20,
        g: 0.60,
        b: 0.85,
    }, // blue
    Rgb {
        r: 0.25,
        g: 0.75,
        b: 0.30,
    }, // green
    Rgb {
        r: 0.90,
        g: 0.50,
        b: 0.15,
    }, // orange
    Rgb {
        r: 0.65,
        g: 0.25,
        b: 0.75,
    }, // purple
];

/// Painted wheel face with coloured pie segments and a central hub.
fn generate_wheel_face_texture(seed: u32, flip: bool) -> Vec<u8> {
    let size = TEXTURE_SIZE;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);

    let hub_colour = Rgb::new(0.45, 0.45, 0.50);
    let divider_colour = Rgb::new(0.35, 0.35, 0.38);
    let bolt_colour = Rgb::new(0.60, 0.60, 0.65);

    let hub_radius = 0.12;
    let bolt_ring_radius = 0.08;
    let bolt_dot_radius = 0.015;
    let num_bolts = 6u32;

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;

            let dx = u - 0.5;
            let dy = v - 0.5;
            let dist = (dx * dx + dy * dy).sqrt();

            let raw_angle = if flip { (-dy).atan2(dx) } else { dy.atan2(dx) };
            let angle = (raw_angle + TAU) % TAU;

            let colour = if dist < hub_radius {
                // Central hub: metallic grey with bolt dots.
                let mut c = hub_colour;

                // Bolt pattern
                for b in 0..num_bolts {
                    let bolt_angle = b as f32 * TAU / num_bolts as f32;
                    let bx = 0.5 + bolt_ring_radius * bolt_angle.cos();
                    let by = 0.5 + bolt_ring_radius * bolt_angle.sin();
                    let bd = ((u - bx).powi(2) + (v - by).powi(2)).sqrt();
                    if bd < bolt_dot_radius {
                        let t = 1.0 - (bd / bolt_dot_radius);
                        c = c.lerp(bolt_colour, t * 0.8);
                    }
                }

                // Hub edge ring
                if dist > hub_radius - 0.015 {
                    let t = ((dist - (hub_radius - 0.015)) / 0.015).clamp(0.0, 1.0);
                    c = c.lerp(divider_colour, t * 0.5);
                }

                c
            } else if dist > 0.48 {
                // Outer edge darkening.
                let edge_t = ((dist - 0.48) / 0.02).clamp(0.0, 1.0);
                let seg_idx = (angle / TAU * NUM_COLOUR_SEGMENTS as f32) as usize
                    % NUM_COLOUR_SEGMENTS as usize;
                SEGMENT_COLOURS[seg_idx].scale(1.0 - edge_t * 0.35)
            } else {
                // Coloured pie segments.
                let segment_angle = TAU / NUM_COLOUR_SEGMENTS as f32;
                let seg_idx = (angle / TAU * NUM_COLOUR_SEGMENTS as f32) as usize
                    % NUM_COLOUR_SEGMENTS as usize;
                let seg_phase = (angle % segment_angle) / segment_angle;

                let mut c = SEGMENT_COLOURS[seg_idx];

                // Divider lines between segments.
                let divider_width = 0.03;
                if seg_phase < divider_width || seg_phase > (1.0 - divider_width) {
                    let edge_dist = seg_phase.min(1.0 - seg_phase) / divider_width;
                    let t = (1.0 - edge_dist).clamp(0.0, 1.0).powi(2);
                    c = c.lerp(divider_colour, t * 0.7);
                }

                // Subtle paint wear noise.
                let wear = fbm_2d_periodic(
                    u * 6.0,
                    v * 6.0,
                    2,
                    0.4,
                    2.0,
                    seed.wrapping_add(seg_idx as u32),
                    Some(6),
                );
                c = c.scale(0.88 + wear * 0.12);

                // Radial shading: slight darkening toward edge.
                let radial_shade = 1.0 - (dist - 0.15) * 0.15;
                c = c.scale(radial_shade.clamp(0.85, 1.0));

                c
            };

            colour.write_rgba(&mut pixels);
        }
    }
    pixels
}

/// Metallic rim texture with scuffs and wear.
fn generate_rim_texture(seed: u32) -> Vec<u8> {
    let size = TEXTURE_SIZE;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);

    let base_metal = Rgb::new(0.50, 0.50, 0.55);
    let dark_metal = Rgb::new(0.32, 0.32, 0.36);

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;

            // Brushed metal grain (horizontal).
            let grain = fbm_2d_periodic(
                u * 30.0,
                v * 3.0,
                2,
                0.4,
                2.0,
                seed.wrapping_add(100),
                Some(30),
            );
            let mut colour = base_metal.lerp(dark_metal, (grain * 0.5 + 0.5).clamp(0.0, 1.0));

            // Scuff marks.
            let scuffs = fbm_2d_periodic(
                u * 8.0,
                v * 8.0,
                3,
                0.6,
                2.0,
                seed.wrapping_add(110),
                Some(8),
            );
            if scuffs > 0.3 {
                let t = ((scuffs - 0.3) / 0.4).clamp(0.0, 0.3);
                colour = colour.scale(1.0 - t);
            }

            // Edge bevels (top and bottom of rim).
            let bevel = (v.min(1.0 - v) / 0.15).clamp(0.0, 1.0);
            colour = colour.scale(0.7 + bevel * 0.3);

            colour.write_rgba(&mut pixels);
        }
    }
    pixels
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![(
        "play_wheel",
        sculpture(
            PlayWheelDef::default_radius(),
            PlayWheelDef::default_thickness(),
        ),
    )]
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector2;

    use super::*;
    use crate::geometry::widest_u_span;
    use crate::model::Mesh;

    const RADIUS: f32 = 1.0;
    const THICKNESS: f32 = 0.2;

    /// Each slot's finest mesh of a wheel 2 m across.
    fn meshes() -> Vec<(Slot, Mesh)> {
        sculpture(RADIUS, THICKNESS)
            .sculpt()
            .meshes_at(0)
            .map(|(_, slot, mesh)| (slot, mesh.clone()))
            .collect()
    }

    /// The texture goes once round: no face spans more than its own share of
    /// u, the seam's included.
    #[test]
    fn the_texture_wraps_once_round_without_a_backwards_face() {
        let (_, rim) = meshes().into_iter().find(|(slot, _)| *slot == RIM).unwrap();
        assert!(widest_u_span(&rim.vertices, &rim.indices) <= 1.0 / SIDES as f32 + 1e-5);
    }

    /// The paint across each face, `v` along +Z on top and -Z below; the
    /// rim's once round from +X towards +Z and from the top down.
    #[test]
    fn its_textures_lie_where_they_always_did() {
        for (slot, mesh) in meshes() {
            for vertex in &mesh.vertices {
                let p = vertex.pos;
                let expected = match slot {
                    RIM => Vector2::new(
                        p.z.atan2(p.x).rem_euclid(TAU) / TAU,
                        (0.5 * THICKNESS - p.y) / THICKNESS,
                    ),
                    TOP => Vector2::new(0.5 + 0.5 * p.x / RADIUS, 0.5 + 0.5 * p.z / RADIUS),
                    _ => Vector2::new(0.5 + 0.5 * p.x / RADIUS, 0.5 - 0.5 * p.z / RADIUS),
                };
                let mut found = vertex.tex_coords;
                if slot == RIM && found.x > 0.999 && expected.x < 0.001 {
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
