//! A sealed wooden barrel: oak staves round a hollow of air.
//!
//! The barrel's hull is its contact envelope; its bulk is declared on it,
//! apart from its shape, as a shell of oak two centimetres thick. So it weighs what an empty
//! barrel weighs and floats as high as one does, where a hull of solid oak the
//! same size would weigh six times as much and float more than half under.
//!
//! ```text
//!   BarrelProfile ─┬─ hull(STAVES) ────────▶ contact collider (oak coefficients)
//!                  ├─ hull, inset(STAVE) ──▶ BulkShape::hollow ─▶ mass, buoyancy
//!                  └─ outline(RINGS) ─▶ staves (Lathe) + heads (Disc)
//!                                          ──▶ sculpture (stave and head slots)
//! ```

use std::f32::consts::{FRAC_PI_2, PI};
use std::sync::{Arc, OnceLock};

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector2, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::profile::BarrelProfile;
use super::texture::{head_texture, side_texture, HEAD_SIZE, SIDE_HEIGHT, SIDE_WIDTH, STAVES};
use crate::app::spawnables::shared::textures::seed_from_position;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::collision::ConvexShape;
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::physics::{BulkShape, ColliderDesc, ColliderShape, RigidBodyDesc, Volume};
use crate::rendering::material::MaterialId;
use crate::rendering::substance::{self, ColliderSubstance, Substance};
use crate::sculpture::{Part, Sculpted, Sculpture, Slot};
use crate::shape::{Disc, Lathe};
use crate::systems::PhysicsResource;

/// Radius at the belly, the barrel's widest point.
pub const BARREL_RADIUS: f32 = 0.30;

/// A small barrel: 0.9 m head to head, 0.6 m across the belly.
const PROFILE: BarrelProfile = BarrelProfile {
    half_height: 0.45,
    belly_radius: BARREL_RADIUS,
    head_radius: 0.26,
};

/// Thickness of the staves and heads.
const STAVE_THICKNESS: f32 = 0.02;

/// Seasoned oak, kg/m³: lighter than the library's green-timber figure.
const OAK_DENSITY: f32 = 600.0;

/// Rings of the contact hull from head to head. Five keeps the bulge to
/// within a couple of millimetres at 80 vertices.
const HULL_RINGS: usize = 5;
/// Sides round the drawn barrel at its finest, and rings of its outline
/// from head to head.
const SIDES: u32 = 48;
const RINGS: usize = 13;

/// Slots of its materials: the staves and the heads.
const STAVES_SLOT: Slot = Slot(0);
const HEADS_SLOT: Slot = Slot(1);

#[derive(Deserialize)]
pub struct BarrelDef {
    /// Centre of the barrel, standing on a head.
    pub pos: (f32, f32, f32),
}

impl BarrelDef {
    /// Oak's grip, bounce, finish and grain. The density here is what the
    /// collider carries, which the declared bulk overrides.
    fn substance(&self) -> Substance {
        substance::OAK.with_density(OAK_DENSITY)
    }
}

/// The barrel's bulk: an oak shell `STAVE_THICKNESS` thick, sealed round air.
///
/// The inner volume is the same shape inset, so the shell has the same wall
/// everywhere, and its mass and inertia are the outer solid's less the air's.
fn barrel_bulk() -> BulkShape {
    BulkShape::hollow(
        outer_volume(),
        Volume::centred(hull_shape(&PROFILE.inset(STAVE_THICKNESS))),
        OAK_DENSITY,
    )
}

/// Everything the barrel encloses, staves and air together: what it
/// displaces.
fn outer_volume() -> Volume {
    Volume::centred(hull_shape(&PROFILE))
}

/// A barrel profile as a hull shape, one flat face per stave.
fn hull_shape(profile: &BarrelProfile) -> ColliderShape {
    ColliderShape::Convex(ConvexShape::Hull {
        hull: Arc::new(profile.hull(STAVES, HULL_RINGS)),
    })
}

impl Spawnable for BarrelDef {
    fn material_count(&self) -> usize {
        2
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let seed = seed_from_position(self.pos, 0);

        let side =
            ctx.textures
                .create_from_rgba(SIDE_WIDTH, SIDE_HEIGHT, &side_texture(seed), true)?;
        let head =
            ctx.textures
                .create_from_rgba(HEAD_SIZE, HEAD_SIZE, &head_texture(seed), true)?;

        Ok(vec![
            ctx.materials.register(self.substance().material(side)),
            ctx.materials.register(self.substance().material(head)),
        ])
    }

    fn sculpt_looks(&self) {
        sculpted();
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let position = Point3::new(self.pos.0, self.pos.1, self.pos.2);

        let model = Arc::new(sculpted().model(materials, Vector3::zeros()));

        let body_handle = {
            let mut physics = world.write_resource::<PhysicsResource>();
            let body = physics.world.create_body(
                RigidBodyDesc::dynamic()
                    .position(position)
                    .gravity_scale(1.0)
                    .linear_damping(0.01)
                    .angular_damping(0.01),
            );
            physics.world.attach_collider(
                body,
                ColliderDesc::convex_hull(Arc::new(PROFILE.hull(STAVES, HULL_RINGS)))
                    .of(&self.substance())
                    .bulk(barrel_bulk()),
            );
            body
        };

        vec![world
            .create_entity()
            .with(Position(position.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation::default())
            .with(RigidBodyComponent(body_handle))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .build()]
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![("barrel", sculpture())]
}

/// The barrel sculpted, once a run.
fn sculpted() -> &'static Sculpted {
    static SCULPTED: OnceLock<Sculpted> = OnceLock::new();
    SCULPTED.get_or_init(|| sculpture().sculpt())
}

/// The barrel about its centre: staves turned from its outline, a head at
/// each end.
///
/// The side texture runs once round from +X towards +Z in `u` (its staves
/// on the hull's) and from the top head down in `v`; a head's lies across
/// it with `u` along +X and `v` along +Z.
fn sculpture() -> Sculpture {
    let outline = PROFILE.outline(RINGS);
    let walked: f32 = outline
        .windows(2)
        .map(|pair| Vector2::new(pair[1].0 - pair[0].0, pair[1].1 - pair[0].1).norm())
        .sum();
    let staves = Lathe::new(outline, SIDES).uv_per_metre(1.0 / walked);
    // A lathe's texture runs up from its first point and round from +Z
    // towards +X: stood on its head and turned a quarter, it runs from the
    // top head down and round from +X towards +Z.
    let staves_turned = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -FRAC_PI_2)
        * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI);
    let head = Disc::new(PROFILE.head_radius, SIDES);
    let top = Isometry3::translation(0.0, PROFILE.half_height, 0.0);
    // Facing down, and mirrored so its texture lies as the top head's does.
    let bottom = Isometry3::from_parts(
        Translation3::new(0.0, -PROFILE.half_height, 0.0),
        UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI),
    );
    Sculpture::new().part(
        Part::new()
            .shape_at(
                staves,
                Isometry3::from_parts(Translation3::identity(), staves_turned),
                STAVES_SLOT,
            )
            .shape_at(head.clone(), top, HEADS_SLOT)
            .shape_at(head.mirrored(), bottom, HEADS_SLOT),
    )
}

#[cfg(test)]
mod tests {
    use std::f32::consts::TAU;

    use super::*;
    use crate::debug::DebugLines;
    use crate::model::Mesh;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::{PhysicsConfig, PhysicsWorld, SubstepForceProvider};
    use crate::water::buoyancy::{lift, BuoyancyForceProvider, StillWater, FLUID_DENSITY};

    fn solid_bulk() -> BulkShape {
        BulkShape::solid(outer_volume(), OAK_DENSITY)
    }

    fn displaced_volume() -> f32 {
        outer_volume().shape.compute_mass(1.0)
    }

    #[test]
    fn an_empty_barrel_weighs_what_a_small_barrel_does() {
        let mass = barrel_bulk().mass().expect("the barrel declares its mass");
        assert!((15.0..25.0).contains(&mass), "the barrel weighs {mass} kg");
    }

    #[test]
    fn an_empty_barrel_is_far_lighter_than_a_solid_one() {
        let hollow = barrel_bulk().mass().unwrap();
        let solid = solid_bulk().mass().unwrap();
        assert!(
            solid > 4.0 * hollow,
            "solid {solid} kg against hollow {hollow} kg"
        );
    }

    /// Drop `bulk` on its side into still water, let it settle, and return
    /// the fraction of its outer volume left under the surface.
    fn settled_submerged_fraction(bulk: BulkShape) -> f32 {
        const DT: f32 = 1.0 / 240.0;
        const SURFACE: f32 = 5.0;

        let water = StillWater {
            surface: SURFACE,
            floor: SURFACE - 50.0,
        };
        // Sleep would freeze the barrel wherever it first slowed, mid-bob;
        // the game's sleep tracker asks the water, and this test has none.
        let mut config = PhysicsConfig::default();
        config.sleep.enabled = false;
        let mut world = PhysicsWorld::new(config);
        let on_side = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), FRAC_PI_2);
        let body = world.create_body(
            RigidBodyDesc::dynamic()
                .position(Point3::new(0.0, SURFACE, 0.0))
                .rotation(on_side),
        );
        world.attach_collider(
            body,
            ColliderDesc::convex_hull(Arc::new(PROFILE.hull(STAVES, HULL_RINGS))).bulk(bulk),
        );
        world.wake_body(body);

        let floor = FlatQuadGeometry::new(20.0);
        let buoyancy = BuoyancyForceProvider::new(&water, vec![body]);
        let providers: [&dyn SubstepForceProvider; 1] = [&buoyancy];
        let mut debug = DebugLines::default();
        for _ in 0..(5.0 / DT) as usize {
            world.update_contacts(DT, 1, &floor, &[], &mut debug);
            world.substep(DT, &floor, &providers);
        }

        let settled = world.body(body).expect("the barrel");
        assert!(
            settled.linear_velocity().norm() < 0.01,
            "still moving at {:?}",
            settled.linear_velocity()
        );

        lift(&world, body, &water) / (FLUID_DENSITY * 9.81 * displaced_volume())
    }

    /// Archimedes: at rest a floating body displaces its own mass of water.
    fn floating_fraction(bulk: &BulkShape) -> f32 {
        bulk.mass().unwrap() / (FLUID_DENSITY * displaced_volume())
    }

    #[test]
    fn an_empty_barrel_floats_high() {
        let fraction = settled_submerged_fraction(barrel_bulk());
        assert!(
            fraction < 0.2,
            "{:.0}% of the barrel is under water",
            fraction * 100.0
        );
        let expected = floating_fraction(&barrel_bulk());
        assert!(
            (fraction - expected).abs() < 0.01,
            "floats {fraction} under, where its mass says {expected}"
        );
    }

    #[test]
    fn a_solid_barrel_floats_low() {
        let fraction = settled_submerged_fraction(solid_bulk());
        assert!(
            fraction > 0.5,
            "{:.0}% of a solid barrel is under water",
            fraction * 100.0
        );
    }

    /// Where on its textures the barrel always put a point of it: the side
    /// once round from +X towards +Z and from the top head down, each head
    /// across with `u` along +X and `v` along +Z.
    fn texture_at(pos: Vector3<f32>, normal: Vector3<f32>) -> Vector2<f32> {
        if normal.y.abs() > 0.999 {
            let r = PROFILE.head_radius;
            Vector2::new(0.5 + 0.5 * pos.x / r, 0.5 + 0.5 * pos.z / r)
        } else {
            let round = pos.z.atan2(pos.x).rem_euclid(TAU);
            Vector2::new(
                round / TAU,
                (PROFILE.half_height - pos.y) / (2.0 * PROFILE.half_height),
            )
        }
    }

    #[test]
    fn its_textures_lie_where_they_always_did() {
        for (_, slot, mesh) in sculpted().meshes_at(0) {
            for vertex in &mesh.vertices {
                let expected = texture_at(vertex.pos, vertex.normal);
                let mut found = vertex.tex_coords;
                // The side's seam column says 1 where the angle says 0.
                if slot == STAVES_SLOT && found.x > 0.999 && expected.x < 0.001 {
                    found.x = 0.0;
                }
                assert!(
                    (found - expected).norm() < 2e-3,
                    "{slot:?} at {:?}: {found:?}, not {expected:?}",
                    vertex.pos
                );
            }
        }
    }

    #[test]
    fn the_staves_and_heads_close_it_facing_out() {
        let mut all = Mesh::default();
        for (_, _, mesh) in sculpted().meshes_at(0) {
            all.append(mesh.clone());
        }
        let volume: f32 = all
            .indices
            .chunks_exact(3)
            .map(|t| {
                let [a, b, c] = [0, 1, 2].map(|i| all.vertices[t[i] as usize].pos);
                a.dot(&b.cross(&c)) / 6.0
            })
            .sum();
        // The outline turned through SIDES flat sides: a stack of frusta.
        let section = |r: f32| 0.5 * SIDES as f32 * r * r * (TAU / SIDES as f32).sin();
        let solid: f32 = PROFILE
            .outline(RINGS)
            .windows(2)
            .map(|pair| {
                let (a, b) = (section(pair[0].0), section(pair[1].0));
                (pair[1].1 - pair[0].1) / 3.0 * (a + b + (a * b).sqrt())
            })
            .sum();
        assert!(
            (volume - solid).abs() < 1e-3 * solid,
            "encloses {volume} m³, not {solid}"
        );
    }
}
