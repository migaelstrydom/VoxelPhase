//! The piper as a spawnable: its body, its lobbing, and the model its
//! sculpture is put together into.
//!
//! ```text
//!   bag, pipes, head, limbs ──sculpture──▶ LOOK: BAG, LEGS, HEAD, EYES,
//!                                          DRONES, CHANTER, FOREARM, UPPER_ARM
//!   head ──cheeks──▶ Bulge: the cheeks blown out of the face, from a
//!                    sculpture of their own
//!   body() ──▶ LobberBody: which parts swell, ride the bag, puff and look
//!   spawn ──▶ a damped ball kept upright, a PosedModel in its own frame,
//!             its cheeks a ProceduralMesh, all-round perception, a
//!             Lobber, Harm
//! ```

use std::sync::Arc;

use nalgebra::{Point3, UnitVector3, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::bag::{COLLAR, CORE, THROAT};
use super::frame::{MUZZLE, RADIUS};
use super::pipes::Pipe;
use super::shaping::{surface, vector};
use super::slots::{BRASS, LIP_WOOD, PAINTS, WOOD};
use super::{bag, head, limbs, pipes};
use crate::animation::FootSide;
use crate::app::creatures::likeness;
use crate::app::creatures::look::Likeness;
use crate::app::creatures::palette::{self, Paint, BESTIARY};
use crate::app::creatures::sculpted::{all_round, Exhibit};
use crate::app::spawnables::shared::ground::named_ground;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::components::{
    Orientation, PoseFrame, PosedModel, Position, ProceduralMesh, Renderable, RigidBodyComponent,
    Velocity,
};
use crate::core::error::EngineResult;
use crate::creature::{
    Cheeks, Gaze, Lobber, LobberBody, Puffing, Rider, Showing, Strut, Swell, Throw,
};
use crate::damage::Ragdoll;
use crate::harm::{Band, Death, Harm, HarmConfig, FLESH_GIVE};
#[cfg(test)]
use crate::model::Model;
use crate::model::{Bulge, MeshPrimitive, Transform};
use crate::physics::{
    ColliderDesc, ConstraintHandle, ConstraintKind, PhysicsWorld, RigidBodyDesc, RigidBodyHandle,
};
use crate::rendering::material::MaterialId;
use crate::sculpture::{Part, Sculpture};
use crate::shape::Clay;
use crate::systems::PhysicsResource;
use crate::terrain::GroundSpot;

/// The name its cheeks are kept under.
const KIND: &str = "piper";

/// Its look: its parts at [`BAG`], [`LEGS`], [`HEAD`], [`EYES`],
/// [`DRONES`], [`CHANTER`], [`FOREARM`] and [`UPPER_ARM`], about the
/// middle of the ball it collides as. Its cheeks are apart from it
/// ([`head::cheeks`]).
static LOOK: Likeness = Likeness::new(sculpture, &PAINTS);

/// Kilograms to the cubic metre: a bag of air and skin.
const DENSITY: f32 = 500.0;

/// Nearest and furthest it throws, m, seconds between throws, and seconds a
/// bomb is in the air.
const RANGE: (f32, f32) = (4.0, 24.0);
const INTERVAL: f32 = 3.5;
const FLIGHT_TIME: f32 = 1.9;

/// How sudden a blow bursts it, m/s: a grenade within about 2 m, or a fall
/// of a metre or so.
const STRENGTH: f32 = 4.5;
/// Seconds it lies slumped before it is cleared away.
const CORPSE_SECONDS: f32 = 4.0;

/// The parts of its model, and how many there are: the bag; the legs it
/// squats on; the head with its neck and blowpipe; the eyes; the drones;
/// the chanter with the hand on it; the arm, in two, its elbow on a thigh.
const BAG: usize = 0;
const LEGS: usize = 1;
const HEAD: usize = 2;
const EYES: [usize; 2] = [3, 4];
const DRONES: [usize; 3] = [5, 6, 7];
const CHANTER: usize = 8;
const FOREARM: usize = 9;
const UPPER_ARM: usize = 10;
const PARTS: usize = 11;

/// The bag's size just after a throw and as the next is due, as scales of
/// the size it is sculpted.
const SLACK: (f32, f32, f32) = (0.94, 0.84, 0.94);
const TIGHT: (f32, f32, f32) = (1.07, 1.09, 1.07);
/// How far its cheeks are blown between puffs and at the top of the
/// hardest, as shares of the way from let down to as sculpted.
const CHEEKS_SLACK: f32 = 0.3;
const CHEEKS_TIGHT: f32 = 1.05;

/// A piper.
#[derive(Deserialize)]
pub struct PiperDef {
    /// The ground it squats on.
    pub pos: GroundSpot,
}

impl PiperDef {
    /// The ball it collides as, its middle at `at`, and what keeps it
    /// upright while it lives.
    fn create_body(
        physics: &mut PhysicsWorld,
        at: Point3<f32>,
    ) -> (RigidBodyHandle, ConstraintHandle) {
        // It sits where it is put: heavy damping, so a shove rocks it and
        // it settles.
        let body = physics.create_body(
            RigidBodyDesc::dynamic()
                .position(at)
                .linear_damping(0.4)
                .angular_damping(0.98),
        );
        physics.attach_collider(
            body,
            ColliderDesc::sphere(RADIUS)
                .density(DENSITY)
                .friction(1.2)
                .restitution(0.0)
                .give(FLESH_GIVE),
        );
        // A ball rolls off down any slope, drones and all. Kept upright
        // while it lives; let go when it bursts, so it slumps.
        let keep_upright = physics.create_constraint(ConstraintKind::KeepUpright {
            body,
            target_up: UnitVector3::new_normalize(Vector3::y()),
            compliance: 0.0,
            max_impulse: f32::INFINITY,
        });
        (body, keep_upright)
    }

    /// How blows befall it: any hard enough bursts it at once, a blast's
    /// too, since nothing knocks it down.
    fn harm() -> Harm {
        Harm {
            config: HarmConfig {
                heavy: STRENGTH,
                deadly: STRENGTH,
                shove_at_worst: Band::Deadly,
                death_beat: 0.0,
                ..HarmConfig::default()
            },
            death: Death::Dies {
                lingers: CORPSE_SECONDS,
            },
            ..Harm::default()
        }
    }

    /// The parts of its model that show a throw coming, its cheeks blown
    /// out of its face as `cheeks`.
    fn body(cheeks: Arc<Bulge>) -> LobberBody {
        let sockets = head::sockets();
        let eye = |which: usize| {
            Some(Gaze {
                part: EYES[which],
                socket: sockets[which].0,
                ahead: sockets[which].1,
                swivel: 0.6,
            })
        };
        let belly = bag::belly();
        let small = Self::small_pipes(&belly);
        let mut riders: Vec<Rider> = pipes::drones(&belly)
            .iter()
            .zip(DRONES)
            .map(|(drone, part)| fastened(&belly, part, drone.foot))
            .collect();
        riders.push(fastened(&belly, CHANTER, small[0].foot));
        // The arm rests its elbow on a thigh, and its forearm turns there
        // to keep hold of the chanter, its upper arm to stay in the bag.
        let joints = limbs::arm_joints(&small[0]);
        let struts = vec![
            Strut {
                part: FOREARM,
                pivot: joints.elbow,
                reach: joints.wrist,
                held_by: Some(CHANTER),
            },
            Strut {
                part: UPPER_ARM,
                pivot: joints.elbow,
                reach: joints.shoulder,
                held_by: None,
            },
        ];
        LobberBody {
            bag: Swell {
                part: BAG,
                seat: Vector3::new(0.0, -RADIUS, 0.0),
                slack: vector(SLACK),
                tight: vector(TIGHT),
            },
            // Its neck is gathered in the bag's mouth, at the top of the
            // collar, which stands out of the belly as the belly does there.
            head: Some(Rider {
                part: HEAD,
                anchor: vector(THROAT),
                out: fastened(&belly, HEAD, vector(COLLAR)).out,
            }),
            cheeks: Some(Cheeks {
                bulge: cheeks,
                slack: CHEEKS_SLACK,
                tight: CHEEKS_TIGHT,
            }),
            eyes: [eye(0), eye(1)],
            riders,
            struts,
            frame: Some(LEGS),
        }
    }

    /// The chanter and the blowpipe's two lengths.
    fn small_pipes(belly: &Clay) -> [Pipe; 3] {
        let lips = head::in_head(head::LIPS);
        let blow = head::bow() * Vector3::new(0.0, -0.5, 0.87).normalize();
        pipes::small_pipes(belly, lips, blow)
    }

    /// Its model against the palette's slots, every level, about the
    /// middle of the ball it collides as: for the test that every sculpted
    /// creature is whole. Its cheeks are apart from it ([`head::cheeks`]).
    #[cfg(test)]
    pub fn sculpt() -> Model {
        LOOK.exhibited().as_ref().clone()
    }

    /// Its parts' poses and its cheeks, blown out of `cheeks`, `fullness`
    /// of the way from one throw to the next, its cheeks `blown`, watching
    /// `target` (in its own frame).
    fn poses(
        cheeks: Arc<Bulge>,
        fullness: f32,
        blown: f32,
        target: Option<Vector3<f32>>,
    ) -> (Vec<Transform>, Vec<MeshPrimitive>) {
        let mut poses = vec![Transform::default(); PARTS];
        let mut shaped = Vec::new();
        let now = Showing {
            throw: Throw {
                fullness,
                since: None,
                until: None,
            },
            clock: 0.0,
            blown,
            target,
        };
        Self::body(cheeks).pose(&mut poses, &mut shaped, &now);
        (poses, shaped)
    }

    /// The states it is shown in by tools.
    pub fn exhibits() -> Vec<Exhibit> {
        let model = LOOK.exhibited();
        let cheeks = likeness::bulge_sculpted(KIND, head::cheeks);
        // Whoever is looking at it, it is looking back.
        let watcher = Some(Vector3::new(2.4, 1.0, 3.6));
        let shown =
            |name: &'static str, (poses, shaped): (Vec<Transform>, Vec<MeshPrimitive>)| Exhibit {
                name,
                model: model.clone(),
                poses,
                shaped,
                lift: RADIUS,
                reach: 1.3,
            };
        let mut spent = (vec![Transform::default(); PARTS], Vec::new());
        Self::body(cheeks.clone()).slump(&mut spent.0, &mut spent.1);
        vec![
            shown("slack", Self::poses(cheeks.clone(), 0.0, 0.0, watcher)),
            shown("swollen", Self::poses(cheeks, 1.0, 1.0, watcher)),
            shown("spent", spent),
        ]
    }
}

/// A rider of `part` fastened into the bag at `at`: standing out of the
/// belly as the belly does there.
fn fastened(belly: &Clay, part: usize, at: Vector3<f32>) -> Rider {
    let core = vector(CORE);
    Rider {
        part,
        anchor: at,
        out: surface(belly, core, at - core).1,
    }
}

impl Spawnable for PiperDef {
    fn material_count(&self) -> usize {
        Paint::ALL.len()
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(ctx.palette(BESTIARY, palette::materials))
    }

    fn sculpt_looks(&self) {
        LOOK.sculpted();
        likeness::bulge_sculpted(KIND, head::cheeks);
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let Some(ground) = named_ground(world, self.pos) else {
            return Vec::new();
        };
        let at = Point3::new(self.pos.x, ground + RADIUS, self.pos.z);
        let (body, keep_upright) = {
            let mut physics = world.write_resource::<PhysicsResource>();
            Self::create_body(&mut physics.world, at)
        };
        let cheeks = likeness::bulge(KIND, materials, head::cheeks);
        let lobber = Lobber {
            range: RANGE,
            interval: INTERVAL,
            remaining: INTERVAL,
            since_throw: None,
            flight_time: FLIGHT_TIME,
            muzzle: Vector3::y() * MUZZLE,
            body: Some(Self::body(cheeks.clone())),
            puffing: Puffing::default(),
        };
        // Posed as it starts, so that a level looked at without being run
        // shows it.
        let (poses, shaped) = Self::poses(cheeks, lobber.fullness(), 0.0, None);
        vec![world
            .create_entity()
            .with(Position(at.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation::default())
            .with(RigidBodyComponent(body))
            .with(PosedModel {
                model: LOOK.model(materials),
                poses,
                frame: PoseFrame::Entity,
            })
            .with(ProceduralMesh {
                primitives: shaped,
                ..Default::default()
            })
            .with(Renderable)
            .with(all_round(RANGE.1))
            .with(lobber)
            .with(Self::harm())
            .with(Ragdoll::new(vec![keep_upright]))
            .build()]
    }
}

/// How it looks, against its slots: one part to each part of its model.
fn sculpture() -> Sculpture {
    let belly = bag::belly();
    let drones = pipes::drones(&belly);
    let small = PiperDef::small_pipes(&belly);
    let stocks: Vec<&Pipe> = drones
        .iter()
        .chain(&small)
        .filter(|pipe| pipe.stock.is_some())
        .collect();
    let form = bag::form(&belly, &stocks);

    // In the order of the model's parts, BAG to UPPER_ARM.
    let bag = bag::add_thread(bag::add_hide(Part::new(), form), &belly);
    let legs = limbs::add_leg(limbs::add_leg(Part::new(), FootSide::Left), FootSide::Right);
    // The blowpipe is held in the lips: it goes where the head goes, its
    // stock sliding in and out of the bag.
    let head = small[1].add_to(head::add_head(Part::new()), WOOD, BRASS);
    let head = small[2].add_to(head, LIP_WOOD, BRASS);
    let mut sculpture = Sculpture::new().part(bag).part(legs).part(head);
    for _ in EYES {
        sculpture = sculpture.part(head::add_eye(Part::new()));
    }
    for drone in &drones {
        sculpture = sculpture.part(drone.add_to(Part::new(), WOOD, BRASS));
    }
    let chanter = small[0].add_to(Part::new(), WOOD, BRASS);
    sculpture
        .part(limbs::add_hand(chanter, &small[0]))
        .part(limbs::forearm(&small[0]))
        .part(limbs::upper_arm(&small[0]))
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![
        ("piper", sculpture()),
        ("piper_cheeks", head::cheeks_sculpture()),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::creatures::piper::slots::{CHEEKS, LEGS as LEG_SLOTS};
    use crate::debug::DebugLines;
    use crate::explosion::Explosion;
    use crate::harm::worst_blow;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::{PhysicsConfig, PhysicsImpulse, SequentialStepper, Stepper};
    use crate::sculpture::Sculpted;

    /// The finest triangles of each part of `sculpted`.
    fn triangles(sculpted: &Sculpted) -> Vec<usize> {
        let mut each = Vec::new();
        for (part, _, mesh) in sculpted.meshes_at(0) {
            each.resize(each.len().max(part + 1), 0);
            each[part] += mesh.indices.len() / 3;
        }
        each
    }

    #[test]
    fn it_is_tens_of_thousands_of_triangles_with_a_pose_for_every_part() {
        let each = triangles(LOOK.sculpted());
        assert_eq!(each.len(), PARTS);
        for (count, name) in each.iter().zip([
            "bag",
            "legs",
            "head",
            "eye",
            "eye",
            "bass",
            "tenor",
            "stump",
            "chanter",
            "forearm",
            "upper arm",
        ]) {
            println!("  {name}: {count}");
        }
        let cheeks = head::CHEEK_LOOK
            .sculpted()
            .rest_mesh(0, CHEEKS)
            .indices
            .len()
            / 3;
        println!("  cheeks: {cheeks}");
        let triangles = each.iter().sum::<usize>() + cheeks;
        println!("a piper is {triangles} triangles");
        assert!(
            (30_000..200_000).contains(&triangles),
            "{triangles} triangles"
        );
    }

    #[test]
    fn its_tallest_drone_ends_at_the_muzzle_and_it_sits_on_the_ground() {
        let sculpted = LOOK.sculpted();
        let belly = bag::belly();
        let bass = &pipes::drones(&belly)[0];
        let rim = sculpted
            .rest_mesh(DRONES[0], BRASS)
            .vertices
            .iter()
            .map(|vertex| vertex.pos.y)
            .fold(f32::MIN, f32::max);
        assert!((rim - MUZZLE).abs() < 0.02, "its mouth is at {rim}");
        assert!(bass.tip.xz().norm() < 1e-6);

        let low = LEG_SLOTS
            .iter()
            .flatten()
            .flat_map(|slot| sculpted.rest_mesh(LEGS, *slot).vertices)
            .map(|vertex| vertex.pos.y)
            .fold(f32::MAX, f32::min);
        assert!((low + RADIUS).abs() < 0.015, "its feet are at {low}");
    }

    #[test]
    fn its_bag_is_bigger_swollen_than_slack_and_never_leaves_the_ground() {
        let cheeks = Arc::new(head::cheeks());
        let posed = |fullness: f32| PiperDef::poses(cheeks.clone(), fullness, 0.5, None).0;
        let bag = |fullness: f32| posed(fullness)[BAG].clone();
        let (slack, swollen) = (bag(0.0), bag(1.0));
        assert!(swollen.scale.y > slack.scale.y + 0.1);
        assert!(swollen.scale.x > slack.scale.x);
        for pose in [slack, swollen] {
            let seat = pose
                .to_matrix()
                .transform_point(&Point3::new(0.0, -RADIUS, 0.0));
            assert!((seat.y + RADIUS).abs() < 1e-5, "it sits at {}", seat.y);
        }
        // Its eyes are in its head, not where they were modelled.
        let poses = posed(0.5);
        for eye in EYES {
            assert!((poses[eye].translation - vector(head::HEAD)).norm() < 0.15);
        }
    }

    /// Whether a piper dropped from `height` m, a grenade going off
    /// `blast` from its middle as it is let go, bursts within `seconds`.
    fn bursts(height: f32, blast: Option<Vector3<f32>>, seconds: f32) -> bool {
        const DT: f32 = 1.0 / 60.0;
        let mut physics = PhysicsWorld::new(PhysicsConfig::default());
        // Clear of the ground's diagonal.
        let at = Point3::new(3.0, RADIUS + height, 1.0);
        let (body, _) = PiperDef::create_body(&mut physics, at);
        physics.wake_body(body);
        let ground = FlatQuadGeometry::new(50.0);
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let config = PiperDef::harm().config;
        let mut blasts: Vec<PhysicsImpulse> = blast
            .map(|offset| Explosion::new(at + offset).physics_impulse())
            .into_iter()
            .collect();
        (0..(seconds / DT) as usize).any(|_| {
            let rigid = physics.body(body).unwrap();
            let (mass, before) = (rigid.mass(), rigid.linear_velocity());
            stepper.step(
                &mut physics,
                DT,
                &ground,
                &blasts,
                &[],
                &mut DebugLines::default(),
            );
            blasts.clear();
            worst_blow(&physics, body, mass, before, false, &[], &config)
                .is_some_and(|blow| blow.band(&config) == Band::Deadly)
        })
    }

    #[test]
    fn a_grenade_close_by_bursts_it_and_one_further_off_does_not() {
        let beside = |distance: f32| Some(Vector3::new(distance, -0.3, 0.0));
        assert!(bursts(0.0, beside(1.5), 0.5));
        assert!(!bursts(0.0, beside(3.0), 0.5));
    }

    #[test]
    fn a_fall_off_its_perch_bursts_it_and_settling_does_not() {
        assert!(bursts(2.0, None, 2.0));
        assert!(!bursts(0.3, None, 2.0));
    }
}
