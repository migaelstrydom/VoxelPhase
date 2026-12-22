//! The apple as a level places it: its body, and what it comes to when it is
//! struck.

use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Entity, World, WorldExt};

use super::form;
use super::kind::AppleKind;
use crate::app::spawnables::shared::rinds;
use crate::app::spawnables::shared::weighted_ball::WeightedBall;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::burst::{BurstThresholds, Burstable, HuskPiece, Juice};
use crate::core::error::EngineResult;
use crate::model::Model;
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{Emission, Material, MaterialId, SurfaceFinish};
use crate::rendering::physical_finish::PhysicalSurface;
use crate::resources::textures::TextureManager;
use crate::sculpture::{
    millimetres, Clouds, SculptCache, Sculpted, Sculpture, SkinPattern, Spots, Veins,
};
use crate::stains::StainKind;

/// Hard flesh: lively, and light enough to float.
const CRISP: PhysicalSurface = PhysicalSurface {
    restitution: 0.4,
    friction: 0.5,
    density: 650.0,
};

/// It never splits, so a knock short of snapping it does nothing: dropped
/// from 2 m it holds, where softer fruit is leaking, and from about 3 m it
/// snaps. What it springs back with counts towards the blow, so a knock's bar
/// is higher than it would be for something dead.
const SNAPS: BurstThresholds = BurstThresholds {
    split: 10.0,
    burst: 10.0,
    blast_split: 5.0,
    blast_burst: 5.0,
};

/// Flesh just cut: a little wet.
const CUT: SurfaceFinish = SurfaceFinish {
    roughness: 0.55,
    metallic: 0.0,
};
const CUT_GRAIN: GrainSpec = GrainSpec::STONE.with_scale(1.5).with_strength(0.14);
const POLISHED: SurfaceFinish = SurfaceFinish {
    roughness: 0.3,
    metallic: 0.0,
};

/// Its juice in the air, linear.
const SPRAY: Vector3<f32> = Vector3::new(0.75, 0.68, 0.4);

/// How many crumbs fly out of it.
const CRUMBS: u32 = 12;

/// How many materials it is drawn in.
const MATERIAL_COUNT: usize = 4;

/// Its looks sculpted, by kind and radius in millimetres.
static WHOLE: LazyLock<SculptCache<(AppleKind, i32)>> = LazyLock::new(SculptCache::new);
static WEDGES: LazyLock<SculptCache<(AppleKind, i32)>> = LazyLock::new(SculptCache::new);
static LOOSE_CRUMBS: LazyLock<SculptCache<(i32, u32)>> = LazyLock::new(SculptCache::new);

/// A giant apple. `pos` is its centre.
#[derive(Deserialize)]
pub struct AppleDef {
    pub pos: (f32, f32, f32),
    #[serde(default)]
    pub kind: AppleKind,
    /// Radius of the sphere it collides as, m.
    #[serde(default = "AppleDef::default_radius")]
    pub radius: f32,
}

impl AppleDef {
    pub fn default_radius() -> f32 {
        0.45
    }

    /// A `kind` of apple's materials, in the order its looks' slots index
    /// them.
    pub fn materials(kind: AppleKind, textures: &TextureManager) -> EngineResult<Vec<Material>> {
        let style = kind.style();
        let plain = || Material::coloured(Colour::WHITE);
        let pattern = pattern(style.dots);
        let texture =
            textures.create_from_rgba(pattern.width, pattern.height(), &pattern.texture(), true)?;
        let glow = Emission {
            colour: form::paint(style.ground),
            strength: style.glow,
            ..Emission::default()
        };
        Ok(vec![
            Material::textured(texture)
                .with_finish(style.finish)
                .with_emission(glow),
            plain().with_finish(style.stalk_finish).with_emission(glow),
            plain().with_finish(CUT).with_grain(CUT_GRAIN),
            plain().with_finish(POLISHED),
        ])
    }

    /// How a `kind` of apple of `radius` looks drawn in `materials`, about its
    /// centre with its stalk up.
    pub fn model(kind: AppleKind, radius: f32, materials: &[MaterialId]) -> Model {
        whole(kind, radius).model(materials, Vector3::zeros())
    }

    /// The wedges it snaps into, where they were in it.
    pub fn broken_model(kind: AppleKind, radius: f32, materials: &[MaterialId]) -> Model {
        wedges(kind, radius).model(materials, Vector3::zeros())
    }

    fn ball(radius: f32) -> WeightedBall {
        WeightedBall {
            radius,
            surface: CRISP,
            fittings: Vec::new(),
        }
    }

    /// The wedges it leaves, in the frame of a body whose origin is at
    /// `origin` from its centre.
    fn husk(
        kind: AppleKind,
        radius: f32,
        materials: &[MaterialId],
        origin: Vector3<f32>,
    ) -> Vec<HuskPiece> {
        rinds::husk(wedges(kind, radius).looks(materials), CRISP, origin)
    }

    /// What comes of breaking it, its body's origin at `origin` from its
    /// centre. `None` for one that does not break.
    fn burstable(&self, materials: &[MaterialId], origin: Vector3<f32>) -> Option<Burstable> {
        self.kind.style().wedges?;
        let crumbs: Vec<Arc<Model>> = (0..form::CRUMB_KINDS)
            .map(|kind| Arc::new(crumb(self.radius, kind).model(materials, Vector3::zeros())))
            .collect();
        let juice = Juice {
            stain: StainKind::Apple,
            spray: SPRAY,
            pieces: crumbs.into_iter().cycle().take(CRUMBS as usize).collect(),
            bounces: 1,
        };
        Some(
            Burstable::new(juice, self.radius)
                .giving_at(SNAPS)
                .with_husk(Self::husk(self.kind, self.radius, materials, origin)),
        )
    }
}

/// The skin's pale dots, showing `dots` (0 to 1) of the way.
fn pattern(dots: f32) -> SkinPattern {
    SkinPattern {
        width: 512,
        clouds: Clouds {
            frequency: 3.0,
            value: 0.08,
            seed: 81,
        },
        veins: Veins {
            frequency: 1.0,
            width: 0.0,
            tint: Vector3::new(1.0, 1.0, 1.0),
            seed: 0,
        },
        freckles: Spots {
            frequency: 1.0,
            presence: 0.0,
            radius: (0.1, 0.1),
            tint: Vector3::new(1.0, 1.0, 1.0),
            salt: 0,
        },
        pores: Spots {
            frequency: 13.0,
            presence: 0.4 * dots,
            radius: (0.08, 0.17),
            tint: Vector3::new(1.7, 1.9, 1.6),
            salt: 82,
        },
    }
}

fn whole(kind: AppleKind, radius: f32) -> Arc<Sculpted> {
    WHOLE.get((kind, millimetres(radius)), || {
        form::whole(radius, kind.style())
    })
}

fn wedges(kind: AppleKind, radius: f32) -> Arc<Sculpted> {
    WEDGES.get((kind, millimetres(radius)), || {
        form::wedges(radius, kind.style())
    })
}

fn crumb(radius: f32, kind: u32) -> Arc<Sculpted> {
    LOOSE_CRUMBS.get((millimetres(radius), kind), || form::crumb(radius, kind))
}

impl Spawnable for AppleDef {
    fn validate(&self) -> Result<(), String> {
        if self.radius > 0.0 {
            Ok(())
        } else {
            Err(format!(
                "an apple's radius must be positive, not {}",
                self.radius
            ))
        }
    }

    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        ctx.try_palette(self.kind.style().name, |textures| {
            Self::materials(self.kind, textures)
        })
    }

    fn sculpt_looks(&self) {
        whole(self.kind, self.radius);
        if self.kind.style().wedges.is_some() {
            wedges(self.kind, self.radius);
            (0..form::CRUMB_KINDS).for_each(|kind| drop(crumb(self.radius, kind)));
        }
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let centre = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        let model = Self::model(self.kind, self.radius, materials);
        let (apple, moved) = Self::ball(self.radius).spawn(world, centre, model);
        if let Some(burstable) = self.burstable(materials, moved) {
            let _ = world.write_storage::<Burstable>().insert(apple, burstable);
        }
        vec![apple]
    }
}

/// Every look made here, as sculptures: for the sculpture catalogue's tests
/// and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    let radius = AppleDef::default_radius();
    let kinds = AppleKind::ALL.into_iter().flat_map(|kind| {
        let style = kind.style();
        let broken = style.wedges.map(|name| (name, form::wedges(radius, style)));
        std::iter::once((style.name, form::whole(radius, style))).chain(broken)
    });
    kinds
        .chain([("apple_crumb", form::crumb(radius, 0))])
        .collect()
}

#[cfg(test)]
mod tests {
    use nalgebra::Isometry3;
    use rand::rngs::StdRng;
    use rand::SeedableRng;

    use super::*;
    use crate::burst::{Blow, Bursting, Rind, Verdict};
    use crate::debug::DebugLines;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::{PhysicsWorld, SequentialStepper, Stepper};

    const RADIUS: f32 = 0.45;
    const IDS: [MaterialId; MATERIAL_COUNT] =
        [MaterialId(0), MaterialId(1), MaterialId(2), MaterialId(3)];

    fn run(world: &mut PhysicsWorld, seconds: f32, mut each: impl FnMut(&PhysicsWorld)) {
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let ground = FlatQuadGeometry::new(30.0);
        let mut debug = DebugLines::default();
        for _ in 0..(seconds * 60.0) as usize {
            stepper.step(world, 1.0 / 60.0, &ground, &[], &[], &mut debug);
            each(world);
        }
    }

    /// Everything that comes of dropping one with its underside `height` over
    /// the ground, but for its holding.
    fn dropped(height: f32) -> Vec<Verdict> {
        let mut world = PhysicsWorld::default();
        let at = Point3::new(0.0, RADIUS + height, 0.0);
        let (apple, _) = AppleDef::ball(RADIUS).create_body(&mut world, at);
        world.wake_body(apple);
        let mut verdicts = Vec::new();
        run(&mut world, 2.0, |world| {
            if let Some(blow) = Blow::hardest(world, apple, &SNAPS) {
                verdicts.push(blow.verdict(&Rind::Whole, &SNAPS));
            }
        });
        verdicts.retain(|verdict| *verdict != Verdict::Holds);
        verdicts
    }

    #[test]
    fn it_holds_where_softer_fruit_splits() {
        assert_eq!(dropped(2.0), []);
    }

    #[test]
    fn it_snaps_without_splitting_first() {
        assert_eq!(dropped(4.0).first(), Some(&Verdict::Bursts));
    }

    #[test]
    fn nothing_breaks_a_golden_one() {
        let breaks = |kind| {
            let apple = AppleDef {
                pos: (0.0, 0.0, 0.0),
                kind,
                radius: RADIUS,
            };
            apple.burstable(&IDS, Vector3::zeros()).is_some()
        };
        assert!(breaks(AppleKind::Red) && breaks(AppleKind::Green));
        assert!(!breaks(AppleKind::Golden));
    }

    /// Its wedges fly a little way, land and lie still.
    #[test]
    fn its_wedges_come_to_lie_round_where_it_snapped() {
        let husk = AppleDef::husk(AppleKind::Red, RADIUS, &IDS, Vector3::zeros());
        assert_eq!(husk.len(), 6);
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
        run(&mut world, 6.0, |_| {});
        for (body, _) in pieces {
            let body = world.body(body).unwrap();
            let (at, speed) = (body.position(), body.linear_velocity().norm());
            assert!(at.y > 0.0 && at.y < 0.6, "a wedge came to {at:?}");
            assert!(at.coords.xz().norm() < 6.0, "a wedge flew to {at:?}");
            assert!(speed < 0.2, "a wedge moves at {speed} m/s");
        }
    }
}
