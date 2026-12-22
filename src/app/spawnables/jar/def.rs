//! The jar as a level places it: its body, what it collides as, and what it
//! comes to when it is struck.

use std::f32::consts::{FRAC_PI_2, PI};
use std::sync::{Arc, LazyLock};

use nalgebra::{Isometry3, Point3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::kind::JarKind;
use super::wall::Wall;
use super::{form, paint, sherds};
use crate::app::spawnables::shared::finish::ColliderSurface;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::burst::{BurstThresholds, Burstable, HuskPiece, Juice};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::fit::{
    look_triangles, model_triangles, Drawn, Fitted, Fitter, HullFitter, HullLimits, Tolerance,
};
use crate::model::Model;
use crate::physics::RigidBodyDesc;
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{Material, MaterialId, SurfaceFinish};
use crate::rendering::physical_finish::PhysicalSurface;
use crate::resources::textures::TextureManager;
use crate::sculpture::{millimetres, MadeOnce, SculptCache, Sculpted, Sculpture};
use crate::stains::StainKind;
use crate::systems::PhysicsResource;

/// A jar sealed over its wine, with air under the stopper: it floats low.
const SEALED: PhysicalSurface = PhysicalSurface {
    restitution: 0.1,
    friction: 0.6,
    density: 800.0,
};

/// A sherd: lighter than pottery, as its hull closes over its hollow side.
const SHERD: PhysicalSurface = PhysicalSurface {
    restitution: 0.1,
    friction: 0.6,
    density: 700.0,
};

/// Fired clay, with the slight sheen of burnished slip.
const FIRED: SurfaceFinish = SurfaceFinish {
    roughness: 0.62,
    metallic: 0.0,
};
const FIRED_GRAIN: GrainSpec = GrainSpec::STONE.with_scale(1.6).with_strength(0.15);

/// Hulls round enough that it rolls and does not trundle on its corners, and
/// enough of them to follow its neck and handles.
const LIMITS: HullLimits = HullLimits {
    hulls: 8,
    corners: 64,
};

/// Pottery gives sooner than fruit. Landing off its centre it is turned and
/// not stopped, so how it falls matters as much as how far: set down from
/// 30 cm it holds however it lands, from half a metre it cracks landing
/// square, from a metre it shatters so, and from 3 m however it lands. A
/// runner barging into it does not crack it.
const BRITTLE: BurstThresholds = BurstThresholds {
    split: 2.8,
    burst: 3.8,
    blast_split: 2.0,
    blast_burst: 3.5,
};

/// Wine in the air, linear.
const SPRAY: Vector3<f32> = Vector3::new(0.16, 0.006, 0.022);

/// What sizes its splash, in shares of its height: about its belly.
const SPLASH_RADIUS: f32 = 0.3;

/// How far a sherd's hull is drawn in about its middle, so that neighbours
/// come away from each other cleanly.
const SHERD_HULL: f32 = 0.94;

/// How far a lying jar is turned about its own axis, rad. Its hulls have
/// corners, so it rests at some turns and rolls on from others: every kind
/// rests at this one.
const LAID_ROLL: f32 = 150.0 * PI / 180.0;

/// How many materials it is drawn in.
const MATERIAL_COUNT: usize = 2;

/// A kind of jar and its height in millimetres.
type Size = (JarKind, i32);

/// Jars, their sherds and their chips sculpted, and what jars collide as,
/// by size.
static JARS: LazyLock<SculptCache<Size>> = LazyLock::new(SculptCache::new);
static SHERDS: LazyLock<SculptCache<Size>> = LazyLock::new(SculptCache::new);
static CHIPS: LazyLock<SculptCache<(Size, u32)>> = LazyLock::new(SculptCache::new);
static FITTED: LazyLock<MadeOnce<Size, Fitted>> = LazyLock::new(MadeOnce::new);

/// A sealed jar of wine: an amphora or a pithos. `pos` is its middle.
#[derive(Deserialize)]
pub struct JarDef {
    pub pos: (f32, f32, f32),
    #[serde(default)]
    pub kind: JarKind,
    /// Which way it lies, or its handles face, degrees about +Y.
    #[serde(default)]
    pub yaw: f32,
    /// Its height standing, foot to lip, m; its kind's own if not given.
    #[serde(default)]
    pub height: Option<f32>,
    /// Whether it stands on its foot, rather than lying on its side.
    #[serde(default)]
    pub standing: bool,
}

impl JarDef {
    /// A `kind` of jar at its own height, its middle at `pos`, lying.
    pub fn at(pos: (f32, f32, f32), kind: JarKind) -> Self {
        Self {
            pos,
            kind,
            yaw: 0.0,
            height: None,
            standing: false,
        }
    }

    /// Its height, foot to lip, m.
    fn height(&self) -> f32 {
        self.height.unwrap_or(self.kind.height())
    }

    /// A `kind` of jar's materials, in the order its looks' slots index them.
    pub fn materials(kind: JarKind, textures: &TextureManager) -> EngineResult<Vec<Material>> {
        let texture = textures.create_from_rgba(
            paint::WIDTH,
            paint::HEIGHT,
            &paint::texture(kind.style()),
            true,
        )?;
        Ok(vec![
            Material::textured(texture)
                .with_finish(FIRED)
                .with_grain(FIRED_GRAIN),
            Material::coloured(Colour::WHITE)
                .with_finish(FIRED)
                .with_grain(FIRED_GRAIN),
        ])
    }

    /// How it looks drawn in `materials`, about its middle, upright.
    pub fn model(&self, materials: &[MaterialId]) -> Model {
        jar(self.kind, self.height()).model(materials, middle(self.height()))
    }

    /// Its sherds where they were in it, about its middle, upright.
    pub fn broken_model(&self, materials: &[MaterialId]) -> Model {
        broken(self.kind, self.height()).model(materials, middle(self.height()))
    }

    /// How it is turned where it is placed: upright, or on its side as it
    /// comes to rest.
    pub fn rotation(&self) -> UnitQuaternion<f32> {
        let yaw = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), self.yaw.to_radians());
        if self.standing {
            return yaw;
        }
        let over = FRAC_PI_2 - Wall::new(self.kind.style(), self.height()).lean();
        yaw * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), over)
            * UnitQuaternion::from_axis_angle(&Vector3::y_axis(), LAID_ROLL)
    }

    fn fitted(&self) -> Arc<Fitted> {
        FITTED.get_or_make((self.kind, millimetres(self.height())), || {
            let mut triangles = Vec::new();
            let model = self.model(&[MaterialId(0); MATERIAL_COUNT]);
            model_triangles(&model, &mut triangles);
            HullFitter::new(LIMITS).fit(&Drawn::new(triangles), Tolerance::STANDING)
        })
    }

    /// Its wine, and the chips that fly with it.
    fn wine(&self, materials: &[MaterialId]) -> Juice {
        Juice {
            stain: StainKind::Wine,
            spray: SPRAY,
            pieces: (0..sherds::CHIPS)
                .map(|i| {
                    Arc::new(chip(self.kind, self.height(), i).model(materials, Vector3::zeros()))
                })
                .collect(),
        }
    }

    /// Its sherds, in the frame of a body whose origin is at `origin` in the
    /// jar standing on its foot.
    fn husk(&self, materials: &[MaterialId], origin: Vector3<f32>) -> Vec<HuskPiece> {
        let fitter = HullFitter::default();
        broken(self.kind, self.height())
            .looks(materials)
            .into_iter()
            .filter_map(|look| {
                let mut triangles = Vec::new();
                look_triangles(&look, &Isometry3::identity(), &mut triangles);
                let count = (3 * triangles.len()).max(1) as f32;
                let centre = triangles
                    .iter()
                    .flat_map(|t| [t.v0, t.v1, t.v2])
                    .fold(Vector3::zeros(), |sum, corner| sum + corner.coords)
                    / count;
                for corner in triangles
                    .iter_mut()
                    .flat_map(|t| [&mut t.v0, &mut t.v1, &mut t.v2])
                {
                    corner.coords = centre + (corner.coords - centre) * SHERD_HULL;
                }
                let wrapped = fitter.wrap_triangles(triangles, Tolerance::STANDING)?;
                let at = wrapped.frame.translation.vector;
                Some(HuskPiece::new(
                    wrapped
                        .collider()
                        .offset_translation(Vector3::zeros())
                        .with_physical_surface(SHERD),
                    Point3::from(at - origin),
                    Arc::new(look.moved(-at)),
                ))
            })
            .collect()
    }
}

/// The middle of a jar of `height`, in the frame it is sculpted in.
fn middle(height: f32) -> Vector3<f32> {
    Vector3::y() * 0.5 * height
}

fn jar(kind: JarKind, height: f32) -> Arc<Sculpted> {
    JARS.get((kind, millimetres(height)), || {
        form::sculpture(kind.style(), height)
    })
}

fn broken(kind: JarKind, height: f32) -> Arc<Sculpted> {
    SHERDS.get((kind, millimetres(height)), || {
        sherds::sculpture(kind.style(), height)
    })
}

fn chip(kind: JarKind, height: f32, i: u32) -> Arc<Sculpted> {
    CHIPS.get(((kind, millimetres(height)), i), || {
        sherds::chip(kind.style(), height, i)
    })
}

impl Spawnable for JarDef {
    fn validate(&self) -> Result<(), String> {
        if self.height() <= 0.0 {
            return Err(format!(
                "a jar's height must be positive, not {}",
                self.height()
            ));
        }
        if self.standing && !self.kind.style().stands {
            return Err(format!("a {:?} cannot stand on its toe", self.kind));
        }
        Ok(())
    }

    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        ctx.try_palette(self.kind.style().names[0], |textures| {
            Self::materials(self.kind, textures)
        })
    }

    fn sculpt_looks(&self) {
        self.fitted();
        broken(self.kind, self.height());
        (0..sherds::CHIPS).for_each(|i| drop(chip(self.kind, self.height(), i)));
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let placed = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        let rotation = self.rotation();
        let fitted = self.fitted();
        let (body, moved) = {
            let mut physics = world.write_resource::<PhysicsResource>();
            let body = physics.world.create_body(
                RigidBodyDesc::dynamic()
                    .position(placed)
                    .rotation(rotation)
                    .linear_damping(0.02)
                    .angular_damping(0.05),
            );
            for collider in fitted.colliders() {
                physics
                    .world
                    .attach_collider(body, collider.with_physical_surface(SEALED));
            }
            let moved = physics.world.recenter_on_colliders(body);
            (body, moved)
        };
        let origin = middle(self.height()) + moved;
        let burstable = Burstable::new(self.wine(materials), SPLASH_RADIUS * self.height())
            .giving_at(BRITTLE)
            .with_husk(self.husk(materials, origin));
        vec![world
            .create_entity()
            .with(Position(placed.coords + rotation * moved))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation(rotation))
            .with(RigidBodyComponent(body))
            .with(ModelInstance::new(Arc::new(
                jar(self.kind, self.height()).model(materials, origin),
            )))
            .with(Renderable)
            .with(burstable)
            .build()]
    }
}

/// Every look made here, as sculptures: for the sculpture catalogue's tests
/// and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    JarKind::ALL
        .into_iter()
        .flat_map(|kind| {
            let (style, height) = (kind.style(), kind.height());
            let [whole, broken, chip] = style.names;
            [
                (whole, form::sculpture(style, height)),
                (broken, sherds::sculpture(style, height)),
                (chip, sherds::chip(style, height, 0)),
            ]
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use rand::rngs::StdRng;
    use rand::SeedableRng;

    use super::*;
    use crate::burst::{Blow, Bursting, Rind, Verdict};
    use crate::debug::DebugLines;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::{PhysicsWorld, RigidBodyHandle, SequentialStepper, Stepper};
    use crate::water::buoyancy::{lift, StillWater};

    const FRAME: f32 = 1.0 / 60.0;
    /// A foot, a neck and two rings of four.
    const SHERDS: usize = 10;
    const IDS: [MaterialId; 2] = [MaterialId(0), MaterialId(1)];

    /// A jar lying with its middle at `height`, in a world of its own.
    fn lying(height: f32) -> (World, RigidBodyHandle, Burstable) {
        placed(JarKind::PaintedAmphora, height, false)
    }

    /// A jar, standing or lying, with its middle at `height`, in a world of
    /// its own.
    fn placed(kind: JarKind, height: f32, standing: bool) -> (World, RigidBodyHandle, Burstable) {
        let mut world = World::new();
        world.register::<Position>();
        world.register::<Velocity>();
        world.register::<Orientation>();
        world.register::<RigidBodyComponent>();
        world.register::<ModelInstance>();
        world.register::<Renderable>();
        world.register::<Burstable>();
        world.insert(PhysicsResource::default());
        let jar = JarDef {
            standing,
            ..JarDef::at((0.0, height, 0.0), kind)
        };
        let entity = jar.spawn(&mut world, &IDS)[0];
        let body = world
            .read_storage::<RigidBodyComponent>()
            .get(entity)
            .unwrap()
            .0;
        let burstable = world
            .read_storage::<Burstable>()
            .get(entity)
            .unwrap()
            .clone();
        world
            .write_resource::<PhysicsResource>()
            .world
            .wake_body(body);
        (world, body, burstable)
    }

    /// Step `world` over flat ground for `seconds`, `each` called after
    /// every frame.
    fn run(world: &mut PhysicsWorld, seconds: f32, mut each: impl FnMut(&PhysicsWorld)) {
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let ground = FlatQuadGeometry::new(30.0);
        let mut debug = DebugLines::default();
        for _ in 0..(seconds / FRAME) as usize {
            stepper.step(world, FRAME, &ground, &[], &[], &mut debug);
            each(world);
        }
    }

    /// The worst that comes of dropping a jar on its foot from `clear` of the
    /// ground: landing square, it is stopped whole.
    fn dropped_upright(clear: f32) -> Verdict {
        let kind = JarKind::PaintedAmphora;
        dropped(placed(kind, 0.5 * kind.height() + clear, true))
    }

    /// The worst that comes of letting go of a jar over the ground.
    fn dropped((world, body, burstable): (World, RigidBodyHandle, Burstable)) -> Verdict {
        let mut physics = world.write_resource::<PhysicsResource>();
        let mut worst = Verdict::Holds;
        run(&mut physics.world, 1.5, |world| {
            let verdict = Blow::hardest(world, body, &burstable.thresholds)
                .map_or(Verdict::Holds, |blow| {
                    blow.verdict(&Rind::Whole, &burstable.thresholds)
                });
            worst = match (worst, verdict) {
                (Verdict::Bursts, _) | (_, Verdict::Bursts) => Verdict::Bursts,
                (Verdict::Splits, _) | (_, Verdict::Splits) => Verdict::Splits,
                _ => Verdict::Holds,
            };
        });
        worst
    }

    #[test]
    fn a_jar_set_down_holds() {
        assert_eq!(dropped_upright(0.2), Verdict::Holds);
        assert_eq!(dropped(lying(0.5)), Verdict::Holds);
    }

    #[test]
    fn a_jar_dropped_from_knee_height_cracks() {
        assert_eq!(dropped_upright(0.45), Verdict::Splits);
    }

    #[test]
    fn a_jar_dropped_off_a_wall_shatters_however_it_lands() {
        assert_eq!(dropped_upright(1.5), Verdict::Bursts);
        assert_eq!(dropped(lying(3.5)), Verdict::Bursts);
    }

    /// Shoved square to their length, they swing round and do not run
    /// straight.
    #[test]
    fn a_shoved_amphora_rolls_in_a_curve() {
        for kind in [
            JarKind::PaintedAmphora,
            JarKind::DarkAmphora,
            JarKind::TransportAmphora,
        ] {
            let (world, body, _) = placed(kind, 0.28 * kind.height(), false);
            let mut physics = world.write_resource::<PhysicsResource>();
            run(&mut physics.world, 0.5, |_| {});
            let mass = physics.world.body(body).unwrap().mass();
            physics.world.apply_impulse(body, Vector3::x() * 2.0 * mass);
            let heading =
                |world: &PhysicsWorld| world.body(body).unwrap().rotation() * Vector3::y();
            let (mut before, mut turned, mut rolled) = (heading(&physics.world), 0.0f32, 0.0f32);
            run(&mut physics.world, 2.0, |world| {
                let now = heading(world);
                turned += before.cross(&now).y;
                before = now;
                rolled += world.body(body).unwrap().linear_velocity().norm() * FRAME;
            });
            assert!(rolled > 0.8, "a {kind:?} rolled only {rolled:.2} m");
            let round = rolled / turned.abs();
            assert!(
                round < 3.0 * kind.height(),
                "a {kind:?} rolled round a circle of {round:.1} m"
            );
        }
    }

    #[test]
    fn a_sealed_jar_floats() {
        let (world, body, _) = lying(0.0);
        let physics = world.read_resource::<PhysicsResource>();
        let deep = StillWater {
            surface: 10.0,
            floor: -10.0,
        };
        let weight = physics.world.body(body).unwrap().mass() * 9.81;
        let under = weight / lift(&physics.world, body, &deep);
        assert!((0.6..0.95).contains(&under), "{under} of it is under water");
    }

    /// Every kind's sherds fly a little way, land and lie still.
    #[test]
    fn sherds_come_to_lie_round_where_a_jar_broke() {
        for kind in JarKind::ALL {
            let (_, _, burstable) = placed(kind, 0.0, false);
            assert_eq!(burstable.husk.len(), SHERDS);
            let mut world = PhysicsWorld::default();
            let mut rng = StdRng::seed_from_u64(5);
            let bursting = Bursting {
                pose: Isometry3::translation(0.0, 0.5 * kind.height(), 0.0),
                velocity: Vector3::new(1.0, -6.0, 0.0),
                blast: None,
            };
            let bodies: Vec<RigidBodyHandle> = burstable
                .husk
                .iter()
                .filter_map(|piece| piece.fling(&mut world, &bursting, &mut rng))
                .map(|(body, _)| body)
                .collect();
            assert_eq!(bodies.len(), SHERDS);
            run(&mut world, 5.0, |_| {});
            for body in bodies {
                let body = world.body(body).unwrap();
                let (at, speed) = (body.position(), body.linear_velocity().norm());
                assert!(
                    at.y > 0.0 && at.y < 0.8,
                    "a {kind:?}'s sherd came to {at:?}"
                );
                assert!(
                    at.coords.xz().norm() < 6.0,
                    "a {kind:?}'s sherd flew to {at:?}"
                );
                assert!(speed < 0.2, "a {kind:?}'s sherd moves at {speed} m/s");
            }
        }
    }

    /// Laid on level ground, every kind stays as it was laid.
    #[test]
    fn a_lying_jar_is_at_rest_as_it_is_laid() {
        for kind in JarKind::ALL {
            let jar = JarDef::at((0.0, 0.0, 0.0), kind);
            let laid = jar.rotation();
            let mut drawn = Vec::new();
            model_triangles(&jar.model(&IDS), &mut drawn);
            let lowest = drawn
                .iter()
                .flat_map(|t| [t.v0, t.v1, t.v2])
                .map(|corner| (laid * corner).y)
                .fold(f32::MAX, f32::min);
            let (world, body, _) = placed(kind, 0.01 - lowest, false);
            let mut physics = world.write_resource::<PhysicsResource>();
            run(&mut physics.world, 4.0, |_| {});
            let now = physics.world.body(body).unwrap().rotation();
            let turned = laid.angle_to(&now).to_degrees();
            assert!(turned < 5.0, "a {kind:?} turned {turned:.0}°");
        }
    }
}
