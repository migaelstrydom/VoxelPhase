//! Tetrahedron spawnable — regular tetrahedron with ConvexHull collider.

use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::shared::finish::{ColliderSurface, MaterialSurface};
use super::shared::models::{build_convex_hull, SolidFace};
use super::shared::textures::hue_to_rgb;
use super::shared::textures::seed_from_position;
use super::shared::textures::TextureRng;
use super::{MaterialCtx, Spawnable};
use crate::collision::convex_hull::ConvexHull;
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::physics::{ColliderDesc, RigidBodyDesc};
use crate::rendering::material::{Material, MaterialId};
use crate::rendering::physical_finish::PhysicalSurface;
use crate::sculpture::{millimetres, Part, SculptCache, Sculpted, Sculpture, Slot};
use crate::shape::{HullSolid, SurfaceUvs};
use crate::systems::PhysicsResource;
use crate::utils::noise::fbm_2d_periodic;

const TEXTURE_SIZE: u32 = 128;

/// Its one material, on every face.
const FACES: Slot = Slot(0);

#[derive(Deserialize)]
pub struct TetrahedronDef {
    pub pos: (f32, f32, f32),
    /// Edge length of the regular tetrahedron.
    #[serde(default = "TetrahedronDef::default_size")]
    pub size: f32,
    #[serde(default = "TetrahedronDef::default_density")]
    pub density: f32,
    #[serde(default = "TetrahedronDef::default_restitution")]
    pub restitution: f32,
    #[serde(default = "TetrahedronDef::default_friction")]
    pub friction: f32,
}

impl TetrahedronDef {
    pub fn default_size() -> f32 {
        1.0
    }
    pub fn default_density() -> f32 {
        500.0
    }
    pub fn default_restitution() -> f32 {
        0.2
    }
    pub fn default_friction() -> f32 {
        0.6
    }

    /// The one declaration of this object's physics. The collider takes the
    /// coefficients and the material takes the finish they imply, so the two
    /// cannot drift apart.
    fn surface(&self) -> PhysicalSurface {
        PhysicalSurface {
            restitution: self.restitution,
            friction: self.friction,
            density: self.density,
        }
    }
}

impl Spawnable for TetrahedronDef {
    fn material_count(&self) -> usize {
        1
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let pixels = faceted_texture(seed_from_position(self.pos, 0));
        let texture = ctx
            .textures
            .create_from_rgba(TEXTURE_SIZE, TEXTURE_SIZE, &pixels, true)?;
        let material = Material::textured(texture).with_derived_finish(self.surface());
        Ok(vec![ctx.materials.register(material)])
    }

    fn sculpt_looks(&self) {
        sculpted(self.size);
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let initial_pos = Point3::new(self.pos.0, self.pos.1, self.pos.2);

        let hull = Arc::new(tetrahedron_hull(self.size));
        let model = Arc::new(sculpted(self.size).model(materials, Vector3::zeros()));

        let body_handle = {
            let mut physics = world.write_resource::<PhysicsResource>();

            let body_desc = RigidBodyDesc::dynamic()
                .position(initial_pos)
                .gravity_scale(1.0)
                .linear_damping(0.01)
                .angular_damping(0.005);

            let body_handle = physics.world.create_body(body_desc);

            let collider_desc =
                ColliderDesc::convex_hull(hull).with_physical_surface(self.surface());

            physics.world.attach_collider(body_handle, collider_desc);

            body_handle
        };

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
            .build()]
    }
}

/// Vertices and faces of a regular tetrahedron with the given edge length.
fn tetrahedron_geometry(edge: f32) -> (Vec<Vector3<f32>>, Vec<SolidFace>) {
    let r = edge * (6.0f32).sqrt() / 4.0;
    let top = Vector3::new(0.0, r, 0.0);

    let y_base = -r / 3.0;
    let base_r = (r * r - y_base * y_base).sqrt();

    let v0 = Vector3::new(0.0, y_base, base_r);
    let v1 = Vector3::new(
        base_r * (2.0 * std::f32::consts::PI / 3.0).sin(),
        y_base,
        base_r * (2.0 * std::f32::consts::PI / 3.0).cos(),
    );
    let v2 = Vector3::new(
        base_r * (4.0 * std::f32::consts::PI / 3.0).sin(),
        y_base,
        base_r * (4.0 * std::f32::consts::PI / 3.0).cos(),
    );

    let vertices = vec![top, v0, v1, v2];
    let faces = vec![
        SolidFace {
            vertex_indices: vec![1, 2, 3],
            opposite_vertex: 0,
        },
        SolidFace {
            vertex_indices: vec![0, 2, 1],
            opposite_vertex: 3,
        },
        SolidFace {
            vertex_indices: vec![0, 3, 2],
            opposite_vertex: 1,
        },
        SolidFace {
            vertex_indices: vec![0, 1, 3],
            opposite_vertex: 2,
        },
    ];

    (vertices, faces)
}

/// Procedural texture with a crystalline/gemstone look.
fn faceted_texture(seed: u32) -> Vec<u8> {
    let rng = &mut TextureRng::new(seed);
    let size = TEXTURE_SIZE;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);

    let hue = rng.unit() * 6.0;
    let base = hue_to_rgb(hue, 0.50, 0.75);
    let seed = rng.u32();

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;

            let crystal = fbm_2d_periodic(u * 6.0, v * 6.0, 4, 0.5, 2.0, seed, Some(6));
            let factor = 0.80 + crystal * 0.20;
            let c = base.scale(factor);

            let edge = ((u - 0.5).abs().max((v - 0.5).abs()) * 4.0).min(1.0);
            let c = c.scale(0.92 + edge * 0.08);

            c.write_rgba(&mut pixels);
        }
    }
    pixels
}

/// The regular tetrahedron of edge `edge`, as it collides and as it is drawn.
fn tetrahedron_hull(edge: f32) -> ConvexHull {
    let (vertices, faces) = tetrahedron_geometry(edge);
    build_convex_hull(&vertices, &faces)
}

/// The tetrahedron of edge `size`, sculpted once a run for each size (to the
/// millimetre).
fn sculpted(size: f32) -> Arc<Sculpted> {
    static SCULPTED: LazyLock<SculptCache<i32>> = LazyLock::new(SculptCache::new);
    SCULPTED.get(millimetres(size), || sculpture(size))
}

/// Its look: the hull it collides as, its texture once across each face.
fn sculpture(size: f32) -> Sculpture {
    Sculpture::new().part(Part::new().shape(
        HullSolid::new(tetrahedron_hull(size), SurfaceUvs::Fitted),
        FACES,
    ))
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![("tetrahedron", sculpture(TetrahedronDef::default_size()))]
}
