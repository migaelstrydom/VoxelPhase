//! A cube of one solid metal, from the [`Metal`] list.
//!
//! The densities are the real ones, and they span forty-fold. A knee-high cube
//! of osmium or tungsten weighs over half a tonne; the player can lean on one
//! and it will not notice, and a blast that throws a crate across the level
//! only nudges it. The same cube of lithium weighs fourteen kilograms and
//! floats.
//!
//! Bevelled for the same reason ice is: a polished face shows the sun from one
//! direction only, and the narrow facets along the edges are what catch it
//! from every other. Its `+Z` face is stamped with the element it is made of.
//!
//! ```text
//!   MetalCubeDef ──▶ Metal ──┬──▶ substance ──┬──▶ ColliderDesc (box)
//!                            │                ├──▶ body material ──┐
//!                            └──▶ stamp ──────┴──▶ face material ──┤
//!   size ──▶ BevelledBox, its +Z flat split off ──▶ sculpture ─┴──▶ Model
//!                                                    (one per size)
//! ```

use std::f32::consts::PI;
use std::sync::{Arc, LazyLock};

use nalgebra::{Isometry3, Point3, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::super::shared::orientation::Yaw;
use super::super::shared::textures::seed_from_position;
use super::super::{MaterialCtx, Spawnable};
use super::metal::Metal;
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::model::Model;
use crate::physics::{ColliderDesc, RigidBodyDesc};
use crate::rendering::material::MaterialId;
use crate::rendering::pattern;
use crate::rendering::substance::ColliderSubstance;
use crate::sculpture::{millimetres, Part, SculptCache, Sculpted, Sculpture, Slot};
use crate::shape::BevelledBox;
use crate::systems::PhysicsResource;

const TEXTURE_SIZE: u32 = 128;

/// The stamped face's texture is finer than the body's: the smallest line of
/// the stamp has to hold its shape a couple of metres away.
const STAMP_TEXTURE_SIZE: u32 = 512;

/// The face the stamp is on, in the cube's own frame.
const STAMPED_FACE: Vector3<f32> = Vector3::new(0.0, 0.0, 1.0);

/// How far each edge is cut back, as a fraction of the half-edge. Finer than
/// ice's: machined metal has a small chamfer, and a wide one reads as a die.
const BEVEL_FRACTION: f32 = 0.08;

/// Slots of its materials: the metal, and the stamped face.
const BODY: Slot = Slot(0);
const STAMP: Slot = Slot(1);

#[derive(Deserialize)]
pub struct MetalCubeDef {
    pub pos: (f32, f32, f32),
    #[serde(default)]
    pub metal: Metal,
    /// Edge length, in metres.
    #[serde(default = "MetalCubeDef::default_size")]
    pub size: f32,
    /// Rotation about `+Y`, in degrees.
    #[serde(default)]
    pub yaw: f32,
}

impl MetalCubeDef {
    /// Knee height.
    pub fn default_size() -> f32 {
        0.3
    }

    fn half_extents(&self) -> Vector3<f32> {
        Vector3::repeat(self.size * 0.5)
    }
}

impl Spawnable for MetalCubeDef {
    fn material_count(&self) -> usize {
        2
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let substance = self.metal.substance();
        let seed = seed_from_position(self.pos, 0);
        Ok(vec![
            ctx.patterned(&substance, &pattern::POLISHED_METAL, seed, TEXTURE_SIZE)?,
            ctx.engraved(
                &substance,
                &pattern::POLISHED_METAL,
                seed,
                STAMP_TEXTURE_SIZE,
                &self.metal.stamp(),
            )?,
        ])
    }

    fn sculpt_looks(&self) {
        metal_cube_sculpted(self.half_extents());
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let centre = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        let rotation = Yaw::degrees(self.yaw).rotation();
        let half_extents = self.half_extents();
        let model = metal_cube_model(half_extents, materials);

        let body_handle = {
            let mut physics = world.write_resource::<PhysicsResource>();

            let body_handle = physics.world.create_body(
                RigidBodyDesc::dynamic()
                    .position(centre)
                    .rotation(rotation)
                    .gravity_scale(1.0)
                    .linear_damping(0.01)
                    .angular_damping(0.005),
            );

            // The full box, as ice does: the faces sit on it exactly and only
            // the chamfers fall a hair inside.
            physics.world.attach_collider(
                body_handle,
                ColliderDesc::box_shape(half_extents).of(&self.metal.substance()),
            );

            body_handle
        };

        vec![world
            .create_entity()
            .with(Position(centre.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation(rotation))
            .with(RigidBodyComponent(body_handle))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .build()]
    }
}

/// The cube as drawn, in the metal and its stamp, once a run for each size.
fn metal_cube_model(half_extents: Vector3<f32>, materials: &[MaterialId]) -> Arc<Model> {
    Arc::new(metal_cube_sculpted(half_extents).model(materials, Vector3::zeros()))
}

/// The cube [`metal_cube_model`] draws, sculpted once a run for each size.
fn metal_cube_sculpted(half_extents: Vector3<f32>) -> Arc<Sculpted> {
    static SCULPTED: LazyLock<SculptCache<[i32; 3]>> = LazyLock::new(SculptCache::new);
    let key = half_extents.map(millimetres).into();
    SCULPTED.get(key, || sculpture(half_extents))
}

/// The cube about its centre: bevelled, its texture laid across each face
/// at one scale, and the flat of its `+Z` face split off for the stamp.
///
/// The scale is the stamp's: once across that flat from edge to edge. The
/// box is turned over about X, which brings its own `-Z` face round to
/// `+Z` upside down, so there the texture's `u` runs along +X and its `v`
/// down.
fn sculpture(half_extents: Vector3<f32>) -> Sculpture {
    let bevel = half_extents.min() * BEVEL_FRACTION;
    let flat = half_extents - Vector3::repeat(bevel);
    let cube = BevelledBox::new(half_extents, bevel).uv_scale(0.5 / flat.x);
    let turned_over = Isometry3::rotation(Vector3::x() * PI);
    let face = half_extents.z * (1.0 - 1e-4);
    Sculpture::new().part(Part::new().shape_at(cube, turned_over, BODY).split(
        BODY,
        move |middle| middle.dot(&STAMPED_FACE) > face,
        STAMP,
    ))
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    let half = MetalCubeDef::default_size() * 0.5;
    vec![("metal_cube", sculpture(Vector3::repeat(half)))]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Mesh;

    /// The body's mesh and the stamp's, at the finest, of a cube of
    /// `half_extents`.
    fn metal_cube_meshes(half_extents: Vector3<f32>) -> (Mesh, Mesh) {
        let sculpted = sculpture(half_extents).sculpt();
        let slot = |wanted: Slot| {
            sculpted
                .meshes_at(0)
                .find(|(_, slot, _)| *slot == wanted)
                .map(|(_, _, mesh)| mesh.clone())
                .unwrap()
        };
        (slot(BODY), slot(STAMP))
    }

    /// The stamp gets one face, the flat of `+Z`, and all of it: two
    /// triangles whose texture runs corner to corner.
    #[test]
    fn the_stamp_covers_one_flat_face_exactly() {
        let (body, stamp) = metal_cube_meshes(Vector3::repeat(0.15));
        assert_eq!(stamp.indices.len(), 6);
        assert_eq!(body.indices.len() / 3, 6 * 2 + 12 * 2 + 8 - 2);
        for vertex in &stamp.vertices {
            assert!((vertex.normal - STAMPED_FACE).norm() < 1e-5);
            for uv in [vertex.tex_coords.x, vertex.tex_coords.y] {
                assert!(uv.abs() < 1e-5 || (uv - 1.0).abs() < 1e-5, "uv {uv}");
            }
        }
    }

    /// Seen from outside the face, `u` runs right and `v` runs down, or the
    /// stamp reads mirrored.
    #[test]
    fn the_stamp_reads_the_right_way_round() {
        let (_, stamp) = metal_cube_meshes(Vector3::repeat(0.15));
        for vertex in &stamp.vertices {
            // Looking down -Z at the +Z face, +X is to the right and +Y up.
            assert_eq!(vertex.tex_coords.x > 0.5, vertex.pos.x > 0.0);
            assert_eq!(vertex.tex_coords.y > 0.5, vertex.pos.y < 0.0);
        }
    }
}
