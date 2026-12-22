//! The pomegranate as a level places it: its body, and what it comes to when
//! it is struck.

use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Unit, Vector3};
use serde::Deserialize;
use specs::{Entity, World, WorldExt};

use super::{form, rind};
use crate::app::spawnables::shared::finish::ColliderSurface;
use crate::app::spawnables::shared::rinds;
use crate::app::spawnables::shared::weighted_ball::WeightedBall;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::burst::{Burstable, HuskPiece, Juice, SplitLook};
use crate::core::error::EngineResult;
use crate::fit::{model_triangles, HullFitter, Tolerance};
use crate::model::Model;
use crate::physics::ColliderDesc;
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{Emission, Material, MaterialId, SurfaceFinish};
use crate::rendering::physical_finish::PhysicalSurface;
use crate::resources::textures::TextureManager;
use crate::sculpture::{
    millimetres, Clouds, MadeOnce, SculptCache, Sculpted, Sculpture, SkinPattern, Spots, Veins,
};
use crate::stains::StainKind;

/// The whole fruit: firm, and light enough to float.
const FIRM: PhysicalSurface = PhysicalSurface {
    restitution: 0.25,
    friction: 0.6,
    density: 700.0,
};

/// A piece of rind: light, as its hull closes over its hollow side.
const RIND: PhysicalSurface = PhysicalSurface {
    restitution: 0.15,
    friction: 0.65,
    density: 400.0,
};

/// Skin like polished leather, the dry pith under it, and wet seeds.
const LEATHER: SurfaceFinish = SurfaceFinish {
    roughness: 0.5,
    metallic: 0.0,
};
const LEATHER_GRAIN: GrainSpec = GrainSpec::STONE.with_scale(1.2).with_strength(0.12);
const DRY: SurfaceFinish = SurfaceFinish {
    roughness: 0.85,
    metallic: 0.0,
};
const GLASSY: SurfaceFinish = SurfaceFinish {
    roughness: 0.14,
    metallic: 0.0,
};

/// The light that comes through a seed: enough that it is ruby in the shade
/// and not black.
const THROUGH: Colour = Colour::new(1.0, 0.04, 0.09, 1.0);
const THROUGH_STRENGTH: f32 = 0.025;

/// Its juice in the air, linear.
const SPRAY: Vector3<f32> = Vector3::new(0.3, 0.006, 0.04);

/// How many seeds fly out of it, and how often each bounces.
const SEEDS: u32 = 32;
const SEED_BOUNCES: u32 = 3;

/// The skin's freckles and unevenness.
const PATTERN: SkinPattern = SkinPattern {
    width: 512,
    clouds: Clouds {
        frequency: 3.0,
        value: 0.16,
        seed: 71,
    },
    veins: Veins {
        frequency: 1.0,
        width: 0.0,
        tint: Vector3::new(1.0, 1.0, 1.0),
        seed: 0,
    },
    freckles: Spots {
        frequency: 5.0,
        presence: 0.35,
        radius: (0.12, 0.3),
        tint: Vector3::new(0.62, 0.55, 0.5),
        salt: 72,
    },
    pores: Spots {
        frequency: 20.0,
        presence: 0.35,
        radius: (0.1, 0.22),
        tint: Vector3::new(1.45, 1.5, 1.2),
        salt: 73,
    },
};

/// How many materials it is drawn in.
const MATERIAL_COUNT: usize = 3;

/// Its looks sculpted and its crown's hull wrapped, by radius in millimetres.
static WHOLE: LazyLock<SculptCache<i32>> = LazyLock::new(SculptCache::new);
static CRACKED: LazyLock<SculptCache<i32>> = LazyLock::new(SculptCache::new);
static BROKEN: LazyLock<SculptCache<i32>> = LazyLock::new(SculptCache::new);
static LOOSE_SEEDS: LazyLock<SculptCache<(i32, u32)>> = LazyLock::new(SculptCache::new);
static CROWN: LazyLock<MadeOnce<i32, Option<ColliderDesc>>> = LazyLock::new(MadeOnce::new);

/// A giant pomegranate. `pos` is its centre.
#[derive(Deserialize)]
pub struct PomegranateDef {
    pub pos: (f32, f32, f32),
    /// Radius of the sphere it collides as, m.
    #[serde(default = "PomegranateDef::default_radius")]
    pub radius: f32,
}

impl PomegranateDef {
    pub fn default_radius() -> f32 {
        0.55
    }

    /// Its materials, in the order its looks' slots index them.
    pub fn materials(textures: &TextureManager) -> EngineResult<Vec<Material>> {
        let texture =
            textures.create_from_rgba(PATTERN.width, PATTERN.height(), &PATTERN.texture(), true)?;
        let plain = || Material::coloured(Colour::WHITE);
        Ok(vec![
            Material::textured(texture)
                .with_finish(LEATHER)
                .with_grain(LEATHER_GRAIN),
            plain().with_finish(DRY),
            plain().with_finish(GLASSY).with_emission(Emission {
                colour: THROUGH,
                strength: THROUGH_STRENGTH,
                ..Emission::default()
            }),
        ])
    }

    /// How one of `radius` looks drawn in `materials`, about its centre with
    /// its crown up: whole, split, and as the pieces it bursts into.
    pub fn model(radius: f32, materials: &[MaterialId]) -> Model {
        whole(radius).model(materials, Vector3::zeros())
    }

    pub fn cracked_model(radius: f32, materials: &[MaterialId]) -> Model {
        cracked(radius).model(materials, Vector3::zeros())
    }

    pub fn broken_model(radius: f32, materials: &[MaterialId]) -> Model {
        broken(radius).model(materials, Vector3::zeros())
    }

    /// The seeds that fly out of one of `radius`.
    pub fn seeds(radius: f32, materials: &[MaterialId]) -> Vec<Arc<Model>> {
        let kinds: Vec<Arc<Model>> = (0..form::SEED_KINDS)
            .map(|kind| Arc::new(loose_seed(radius, kind).model(materials, Vector3::zeros())))
            .collect();
        kinds.into_iter().cycle().take(SEEDS as usize).collect()
    }

    fn ball(radius: f32) -> WeightedBall {
        WeightedBall {
            radius,
            surface: FIRM,
            fittings: crown_hull(radius).iter().cloned().collect(),
        }
    }

    /// The rind it leaves, in the frame of a body whose origin is at `origin`
    /// from its centre.
    fn husk(radius: f32, materials: &[MaterialId], origin: Vector3<f32>) -> Vec<HuskPiece> {
        rinds::husk(broken(radius).looks(materials), RIND, origin)
    }
}

fn whole(radius: f32) -> Arc<Sculpted> {
    WHOLE.get(millimetres(radius), || form::whole(radius))
}

fn cracked(radius: f32) -> Arc<Sculpted> {
    CRACKED.get(millimetres(radius), || form::cracked(radius))
}

fn broken(radius: f32) -> Arc<Sculpted> {
    BROKEN.get(millimetres(radius), || form::broken(radius))
}

fn loose_seed(radius: f32, kind: u32) -> Arc<Sculpted> {
    LOOSE_SEEDS.get((millimetres(radius), kind), || {
        form::loose_seed(radius, kind)
    })
}

/// What the crown of one of `radius` collides as, about the fruit's centre:
/// one hull, closed over its cup.
fn crown_hull(radius: f32) -> Arc<Option<ColliderDesc>> {
    CROWN.get_or_make(millimetres(radius), || {
        let ids = [MaterialId(0); MATERIAL_COUNT];
        let crown = form::crown_alone(radius)
            .sculpt()
            .model(&ids, Vector3::zeros());
        let mut triangles = Vec::new();
        model_triangles(&crown, &mut triangles);
        HullFitter::default()
            .wrap_triangles(triangles, Tolerance::STANDING)
            .map(|hull| hull.collider().with_physical_surface(RIND))
    })
}

impl Spawnable for PomegranateDef {
    fn validate(&self) -> Result<(), String> {
        if self.radius > 0.0 {
            Ok(())
        } else {
            Err(format!(
                "a pomegranate's radius must be positive, not {}",
                self.radius
            ))
        }
    }

    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        ctx.try_palette("pomegranate", Self::materials)
    }

    fn sculpt_looks(&self) {
        whole(self.radius);
        cracked(self.radius);
        broken(self.radius);
        crown_hull(self.radius);
        (0..form::SEED_KINDS).for_each(|kind| drop(loose_seed(self.radius, kind)));
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let radius = self.radius;
        let centre = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        let (fruit, moved) =
            Self::ball(radius).spawn(world, centre, Self::model(radius, materials));
        let juice = Juice {
            stain: StainKind::Pomegranate,
            spray: SPRAY,
            pieces: Self::seeds(radius, materials),
            bounces: SEED_BOUNCES,
        };
        let burstable = Burstable::new(juice, radius)
            .with_husk(Self::husk(radius, materials, moved))
            .splitting_to(SplitLook {
                model: Arc::new(Self::cracked_model(radius, materials).translated(-moved)),
                at: Unit::new_normalize(rind::gash()),
            });
        let _ = world.write_storage::<Burstable>().insert(fruit, burstable);
        vec![fruit]
    }
}

/// Every look made here, as sculptures: for the sculpture catalogue's tests
/// and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    let radius = PomegranateDef::default_radius();
    vec![
        ("pomegranate", form::whole(radius)),
        ("pomegranate_cracked", form::cracked(radius)),
        ("pomegranate_broken", form::broken(radius)),
        ("pomegranate_seed", form::loose_seed(radius, 0)),
    ]
}

#[cfg(test)]
mod tests {
    use std::f32::consts::FRAC_PI_2;

    use nalgebra::{Isometry3, UnitQuaternion};
    use rand::rngs::StdRng;
    use rand::SeedableRng;

    use super::*;
    use crate::burst::Bursting;
    use crate::debug::DebugLines;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::{PhysicsConfig, PhysicsWorld, SequentialStepper, Stepper};

    const RADIUS: f32 = 0.55;
    const IDS: [MaterialId; MATERIAL_COUNT] = [MaterialId(0), MaterialId(1), MaterialId(2)];

    fn run(world: &mut PhysicsWorld, seconds: f32) {
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let ground = FlatQuadGeometry::new(30.0);
        let mut debug = DebugLines::default();
        for _ in 0..(seconds * 60.0) as usize {
            stepper.step(world, 1.0 / 60.0, &ground, &[], &[], &mut debug);
        }
    }

    /// Its crown props it, and it still turns upright off it, unless it was
    /// stood square on the crown's points.
    #[test]
    fn it_comes_to_rest_crown_up() {
        for tipped in [FRAC_PI_2, 2.2, 2.7] {
            // Sleep would freeze it wherever it first slowed.
            let mut config = PhysicsConfig::default();
            config.sleep.enabled = false;
            let mut world = PhysicsWorld::new(config);
            let (fruit, _) = PomegranateDef::ball(RADIUS).create_body(&mut world, Point3::origin());
            let body = world.body_mut(fruit).unwrap();
            body.set_position(Point3::new(0.0, 1.35 * RADIUS, 0.0));
            body.set_rotation(UnitQuaternion::from_axis_angle(&Vector3::z_axis(), tipped));
            world.wake_body(fruit);
            run(&mut world, 12.0);
            let up = (world.body(fruit).unwrap().rotation() * Vector3::y()).y;
            assert!(up > 0.95, "set down at {tipped} rad, it points {up} up");
        }
    }

    /// Its rind flies a little way, lands and lies still.
    #[test]
    fn its_rind_comes_to_lie_round_where_it_burst() {
        let husk = PomegranateDef::husk(RADIUS, &IDS, Vector3::zeros());
        assert_eq!(husk.len(), 1 + 2 * rind::ROUND as usize);
        let mut world = PhysicsWorld::default();
        let mut rng = StdRng::seed_from_u64(5);
        let bursting = Bursting {
            pose: Isometry3::translation(0.0, RADIUS, 0.0),
            velocity: Vector3::new(1.0, -8.0, 0.0),
            blast: None,
        };
        let pieces: Vec<_> = husk
            .iter()
            .filter_map(|piece| piece.fling(&mut world, &bursting, &mut rng))
            .collect();
        assert_eq!(pieces.len(), husk.len());
        run(&mut world, 6.0);
        for (body, _) in pieces {
            let body = world.body(body).unwrap();
            let (at, speed) = (body.position(), body.linear_velocity().norm());
            assert!(at.y > 0.0 && at.y < 0.6, "a piece came to {at:?}");
            assert!(at.coords.xz().norm() < 6.0, "a piece flew to {at:?}");
            assert!(speed < 0.2, "a piece moves at {speed} m/s");
        }
    }
}
