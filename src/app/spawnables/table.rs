//! Table spawnable — compound body with top slab + 4 legs.
//!
//! On fire its legs burn off the top, which cracks.

use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::shared::finish::{ColliderSurface, MaterialSurface};
use super::shared::firewood::BurnsApart;
use super::shared::orientation::Yaw;
use super::shared::textures::seed_from_position;
use super::shared::textures::TextureRng;
use super::shared::textures::*;
use super::{MaterialCtx, Spawnable};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::fire::components::Flammable;
use crate::fracture::{Bond, CompoundFracture, PartGraph};
use crate::model::{PartLooks, Transform};
use crate::physics::{ColliderDesc, ColliderHandle, RigidBodyDesc};
use crate::rendering::material::{Material, MaterialId};
use crate::rendering::physical_finish::PhysicalSurface;
use crate::sculpture::{millimetres, Part, SculptCache, Sculpted, Sculpture, Slot};
use crate::shape::Block;
use crate::systems::PhysicsResource;
use crate::utils::noise::fbm_2d_periodic;

const TEXTURE_SIZE: u32 = 128;

/// The one material a table is made of.
const WOOD: Slot = Slot(0);

#[derive(Deserialize)]
pub struct TableDef {
    pub pos: (f32, f32, f32),
    /// Rotation about `+Y`, in degrees. A rotated segment adds its own yaw.
    #[serde(default)]
    pub yaw: f32,
    #[serde(default = "TableDef::default_top_half_extents")]
    pub top_half_extents: (f32, f32, f32),
    #[serde(default = "TableDef::default_leg_half_extents")]
    pub leg_half_extents: (f32, f32, f32),
    #[serde(default = "TableDef::default_density")]
    pub density: f32,
    #[serde(default = "TableDef::default_restitution")]
    pub restitution: f32,
    #[serde(default = "TableDef::default_friction")]
    pub friction: f32,
}

impl TableDef {
    pub fn default_top_half_extents() -> (f32, f32, f32) {
        (1.0, 0.1, 0.6)
    }
    pub fn default_leg_half_extents() -> (f32, f32, f32) {
        (0.12, 0.35, 0.12)
    }
    pub fn default_density() -> f32 {
        600.0
    }
    pub fn default_restitution() -> f32 {
        0.1
    }
    pub fn default_friction() -> f32 {
        0.5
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

impl TableDef {
    fn top_he(&self) -> Vector3<f32> {
        Vector3::new(
            self.top_half_extents.0,
            self.top_half_extents.1,
            self.top_half_extents.2,
        )
    }

    fn leg_he(&self) -> Vector3<f32> {
        Vector3::new(
            self.leg_half_extents.0,
            self.leg_half_extents.1,
            self.leg_half_extents.2,
        )
    }

    fn total_height(&self) -> f32 {
        self.leg_he().y * 2.0 + self.top_he().y * 2.0
    }

    /// Where the top sits in the frame the parts are laid out in.
    fn top_at(&self) -> Vector3<f32> {
        Vector3::new(0.0, self.total_height() * 0.5 - self.top_he().y, 0.0)
    }

    /// Where each leg sits in the frame the parts are laid out in.
    fn leg_positions(&self) -> [Vector3<f32>; 4] {
        let top_he = self.top_he();
        let leg_he = self.leg_he();
        let leg_y = -top_he.y;
        let leg_x = top_he.x - leg_he.x;
        let leg_z = top_he.z - leg_he.z;
        [
            Vector3::new(-leg_x, leg_y, -leg_z),
            Vector3::new(leg_x, leg_y, -leg_z),
            Vector3::new(-leg_x, leg_y, leg_z),
            Vector3::new(leg_x, leg_y, leg_z),
        ]
    }

    /// The table sculpted, once a run for each size of top and leg, to the
    /// millimetre.
    fn sculpted(&self) -> Arc<Sculpted> {
        static SCULPTED: LazyLock<SculptCache<[[i32; 3]; 2]>> = LazyLock::new(SculptCache::new);
        let key = [
            self.top_he().map(millimetres).into(),
            self.leg_he().map(millimetres).into(),
        ];
        SCULPTED.get(key, || sculpture(self))
    }

    /// A table of these sizes, as the level file's defaults leave the rest.
    fn sized(top_he: Vector3<f32>, leg_he: Vector3<f32>) -> Self {
        let tuple = |v: Vector3<f32>| (v.x, v.y, v.z);
        Self {
            pos: (0.0, 0.0, 0.0),
            yaw: 0.0,
            top_half_extents: tuple(top_he),
            leg_half_extents: tuple(leg_he),
            density: Self::default_density(),
            restitution: Self::default_restitution(),
            friction: Self::default_friction(),
        }
    }
}

impl Spawnable for TableDef {
    fn material_count(&self) -> usize {
        1
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let pixels = generate_table_wood(seed_from_position(self.pos, 0));
        let texture = ctx
            .textures
            .create_from_rgba(TEXTURE_SIZE, TEXTURE_SIZE, &pixels, true)?;
        let material = Material::textured(texture).with_derived_finish(self.surface());
        Ok(vec![ctx.materials.register(material)])
    }

    fn sculpt_looks(&self) {
        self.sculpted();
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let initial_pos = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        let top_he = self.top_he();
        let leg_he = self.leg_he();
        let leg_positions = self.leg_positions();
        // A look per part: the top, then each leg.
        let mut part_looks = self.sculpted().looks(materials).into_iter().map(Arc::new);
        let top_look = part_looks.next().expect("a table has a top");

        let rotation = Yaw::degrees(self.yaw).rotation();
        let mut physics = world.write_resource::<PhysicsResource>();
        let body_handle = physics.world.create_body(
            RigidBodyDesc::dynamic()
                .position(initial_pos)
                .rotation(rotation)
                .gravity_scale(1.0)
                .linear_damping(0.01)
                .angular_damping(0.005),
        );
        let mut looks = PartLooks::default();
        let top = physics.world.attach_collider(
            body_handle,
            ColliderDesc::box_shape(top_he)
                .offset_translation(self.top_at())
                .with_physical_surface(self.surface()),
        );
        if let Some(top) = top {
            looks.insert(top, top_look);
        }
        let legs: Vec<(ColliderHandle, Vector3<f32>)> = leg_positions
            .iter()
            .zip(part_looks)
            .filter_map(|(&pos, look)| {
                let leg = physics.world.attach_collider(
                    body_handle,
                    ColliderDesc::box_shape(leg_he)
                        .offset_translation(pos)
                        .with_physical_surface(self.surface()),
                )?;
                looks.insert(leg, look);
                Some((leg, pos))
            })
            .collect();

        // The body's origin is its centre of mass, which the heavy top
        // holds well above the frame the parts were laid out in.
        let centre_of_mass = physics.world.recenter_on_colliders(body_handle);
        let surface = self.surface();
        let top_cracks = BurnsApart {
            inside: materials[WOOD.0],
            made_of: move |shape: ColliderDesc| shape.with_physical_surface(surface),
        }
        .crack(&physics.world, &looks, top);
        let model = looks
            .drawn(&physics.world, body_handle)
            .expect("a table has something to draw");
        drop(physics);
        let centre = initial_pos + rotation * centre_of_mass;

        // Each leg is bonded to the top where it meets it.
        let (bond_threshold, bond_toughness) = (10.0, 10.0);
        let mut graph = PartGraph::default();
        if let Some(top) = top {
            let top = graph.add_part([top]);
            for (leg, at) in legs {
                let leg = graph.add_part([leg]);
                graph.bond(Bond {
                    a: top,
                    b: leg,
                    anchor: Point3::from(at + Vector3::new(0.0, leg_he.y, 0.0) - centre_of_mass),
                    reach: 2.0 * leg_he.norm(),
                    threshold: bond_threshold,
                    toughness: Some(bond_toughness),
                });
            }
        }

        vec![world
            .create_entity()
            .with(Position(centre.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation(rotation))
            .with(RigidBodyComponent(body_handle))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .with(looks)
            .with(CompoundFracture::new(graph))
            .with(top_cracks)
            .with(Flammable)
            .build()]
    }
}

// ---------------------------------------------------------------------------
// Procedural polished wood texture
// ---------------------------------------------------------------------------

fn generate_table_wood(seed: u32) -> Vec<u8> {
    let rng = &mut TextureRng::new(seed);
    let size = TEXTURE_SIZE;
    let mut pixels = Vec::with_capacity((size * size * 4) as usize);

    let tone = rng.pick(3);
    let base = match tone {
        0 => Rgb::new(0.55, 0.38, 0.20),
        1 => Rgb::new(0.35, 0.22, 0.12),
        _ => Rgb::new(0.68, 0.52, 0.28),
    };

    let hue_offset = rng.range(-0.04, 0.04);
    let seed_grain = rng.u32();
    let seed_rings = rng.u32();
    let seed_knots = rng.u32();

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;

            let grain = fbm_2d_periodic(u * 6.0, v * 28.0, 4, 0.5, 2.0, seed_grain, Some(6));
            let variation =
                fbm_2d_periodic(u * 3.0, v * 3.0, 3, 0.45, 2.0, seed_grain + 1, Some(3));

            let ring_distort = fbm_2d_periodic(u * 4.0, v * 4.0, 2, 0.4, 2.0, seed_rings, Some(4));
            let ring_u = u - 0.5 + ring_distort * 0.15;
            let ring_v = (v - 0.5) * 3.0;
            let ring_dist = (ring_u * ring_u + ring_v * ring_v).sqrt();
            let ring = ((ring_dist * 30.0).sin() * 0.5 + 0.5).powf(6.0) * 0.08;

            let knot_noise = fbm_2d_periodic(u * 2.0, v * 2.0, 3, 0.6, 2.0, seed_knots, Some(2));
            let knot = if knot_noise > 0.72 {
                (knot_noise - 0.72) / 0.28 * 0.2
            } else {
                0.0
            };

            let wood_factor = 0.80 + grain * 0.20;
            let hue_shift = (variation - 0.5) * 0.06 + hue_offset;

            let mut c = Rgb::new(
                (base.r + hue_shift) * wood_factor,
                (base.g + hue_shift * 0.5) * wood_factor,
                base.b * wood_factor,
            );

            c = c.scale(1.0 - ring);
            c = c.scale(1.0 - knot);

            let eu = (u - 0.5).abs() * 2.0;
            let ev = (v - 0.5).abs() * 2.0;
            let edge = ((eu.max(ev) - 0.90) / 0.10).clamp(0.0, 1.0);
            c = c.scale(1.0 - edge * 0.15);

            c.write_rgba(&mut pixels);
        }
    }
    pixels
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`): a table of the default size.
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    let (top, leg) = (
        TableDef::default_top_half_extents(),
        TableDef::default_leg_half_extents(),
    );
    let default = TableDef::sized(
        Vector3::new(top.0, top.1, top.2),
        Vector3::new(leg.0, leg.1, leg.2),
    );
    vec![("table", sculpture(&default))]
}

/// A table: its top, then its four legs, each a part placed where its
/// collider is laid out.
fn sculpture(table: &TableDef) -> Sculpture {
    let placed = |at: Vector3<f32>, half: Vector3<f32>| {
        Part::new()
            .transform(Transform {
                translation: at,
                ..Transform::default()
            })
            .shape(Block::new(half), WOOD)
    };
    table.leg_positions().into_iter().fold(
        Sculpture::new().part(placed(table.top_at(), table.top_he())),
        |sculpture, at| sculpture.part(placed(at, table.leg_he())),
    )
}
