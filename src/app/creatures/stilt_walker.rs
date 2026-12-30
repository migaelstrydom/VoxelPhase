//! Spawning a stilt walker: the body, drive and wits every creature that
//! walks on the stilt rig shares.
//!
//! ```text
//!   StiltWalker { rig, dress, speed, sight, peck, slam, harm, brain }
//!        │ spawn
//!        ▼
//!   capsule body held upright ── StiltAnimator ──poses──▶ PosedModel (the dress)
//!   CharacterIntent ◀── Brain ◀── Perception        MeleeAttack, Harm
//! ```
//!
//! A def says what its creature is (its proportions, its dress, how fast
//! and how hardy it is) and this builds it, so that a new walker is a new
//! sculpture and a handful of numbers.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, UnitQuaternion, Vector3};
use specs::{Builder, Entity, World, WorldExt};

use super::anatomy::{self, LIMB_GRAIN};
use crate::animation::stilts::{Dress, Joint, StiltAnimator, StiltRigConfig, Worn};
use crate::animation::FootSide;
use crate::app::spawnables::shared::ground::named_ground;
use crate::character::locomotion::DownConfig;
use crate::character::{
    AttitudeControl, CharacterIntent, CharacterState, Grounding, LocomotionConfig,
};
use crate::collision::ConvexShape;
use crate::components::{
    Orientation, PoseFrame, PosedModel, Position, ProceduralMesh, Renderable, RigidBodyComponent,
    Rotation, Velocity,
};
use crate::creature::{
    Brain, Commitment, Haul, HaulConfig, KeepsOffEdges, MeleeAttack, Perception, Punch, Rush,
    RushAim, Shell, Slam, SlamConfig,
};
use crate::damage::Ragdoll;
use crate::drive::{Actuator, Allowance, BodyMotion, DriveIntent};
use crate::harm::{Death, Harm, HarmConfig, FLESH_GIVE};
use crate::physics::{
    BulkShape, ColliderDesc, ConstraintKind, FrictionModel, RigidBodyDesc, Volume,
};
use crate::sculpture::{Part, Sculpture, Slot};
use crate::sensing::{ContactCandidates, SensorSet};
use crate::systems::PhysicsResource;
use crate::terrain::GroundSpot;

/// Half-width of the thing a walker strikes at, m: the player's, with room
/// to spare, so that it holds station clear of them.
const TARGET_HALF_WIDTH: f32 = 0.45;

/// How hard a walker's legs drive it into a lunge, m/s²: about what its
/// traction drive gives it on the lawn, where a bell carrier gains its
/// 4 m/s in under a fifth of a second ([`Rush::grip`]).
const LUNGE_GRIP: f32 = 22.0;

/// How hard a walker counts on braking before an edge, m/s²: well under what
/// its legs give it on good ground.
const BRAKES: f32 = 8.0;

/// How far past its standoff a walker still throws its blow, as a share of
/// it: as far as its brain lets it drift while it circles.
const REACH_PAST_STANDOFF: f32 = 0.2;

/// Seconds a walker's body lies where it fell before it is cleared away.
const CORPSE_SECONDS: f32 = 6.0;

/// The slots a walker's sculpted bare legs are drawn in.
#[derive(Clone, Copy, Debug)]
pub struct LegSlots {
    pub thigh: Slot,
    pub shin: Slot,
    pub foot: Slot,
}

/// A pair of bare human legs for a walker of proportions `rig`, as
/// [`bare_legs`] makes them, as sculpture parts: a thigh, a shin and a foot
/// to each side, each a part of its own worn on its bone.
pub fn sculpted_legs(
    rig: &StiltRigConfig,
    girth: f32,
    foot: f32,
    slots: LegSlots,
) -> Vec<(Worn, Part)> {
    let thigh = anatomy::thigh(rig.upper_leg_length, girth).grain(LIMB_GRAIN);
    let shin = anatomy::shin(rig.lower_leg_length, girth).grain(LIMB_GRAIN);
    let mut legs = Vec::new();
    for side in [FootSide::Left, FootSide::Right] {
        let here = Isometry3::identity();
        legs.push((
            Worn::on(Joint::Thigh(side)),
            anatomy::add_flesh(Part::new(), thigh.clone(), here, slots.thigh),
        ));
        legs.push((
            Worn::on(Joint::Shin(side)),
            anatomy::add_flesh(Part::new(), shin.clone(), here, slots.shin),
        ));
        legs.push((
            Worn::on(Joint::Foot(side)),
            anatomy::add_foot(Part::new(), foot, side, here, slots.foot),
        ));
    }
    legs
}

/// A walker's sculpture: one part to each of `pieces`, in order, each
/// modelled about the joint it is worn on.
pub fn dress_sculpture(pieces: Vec<(Worn, Part)>) -> Sculpture {
    pieces
        .into_iter()
        .fold(Sculpture::new(), |sculpture, (_, part)| {
            sculpture.part(part)
        })
}

/// How each part of the sculpture [`dress_sculpture`] makes of `pieces` is
/// worn.
pub fn dress_worn(pieces: Vec<(Worn, Part)>) -> Vec<Worn> {
    pieces.into_iter().map(|(worn, _)| worn).collect()
}

/// How a walker throws its body into its strike.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Thrown {
    /// Along the ground, from a run-up away.
    Lunge,
    /// Through the air, from about `from` metres off and up to `reach`.
    Pounce { from: f32, reach: f32 },
}

/// A walker's strike: its head thrown at what it attacks, and its body
/// behind it ([`Rush`]).
#[derive(Clone, Copy, Debug)]
pub struct Peck {
    /// Hit points it takes off.
    pub damage: f32,
    /// The speed it lunges at, m/s: what its legs drive its body toward,
    /// along the way it faces, as it throws the blow. Their grip on the
    /// ground decides how soon it gets there. Pouncing, its speed over the
    /// ground.
    pub lunge: f32,
    /// Along the ground, or through the air.
    pub thrown: Thrown,
    /// What its blow gives what it lands on.
    pub punch: Punch,
    /// Seconds of rearing back before it lands: the warning.
    pub windup: f32,
    /// Seconds before it can strike again.
    pub recovery: f32,
    /// How it hauls off whom the blow lands on; `None` for one that does
    /// not hang on.
    pub haul: Option<HaulConfig>,
}

/// A creature on the stilt rig, ready to spawn.
pub struct StiltWalker {
    /// The ground it stands on.
    pub at: GroundSpot,
    /// Its proportions.
    pub rig: StiltRigConfig,
    /// What it is seen as, in the level's materials.
    pub dress: Arc<Dress>,
    /// Top speed on the flat, m/s.
    pub speed: f32,
    /// How far it sees, m.
    pub sight_range: f32,
    /// Density of the capsule it collides as, kg/m³.
    pub density: f32,
    /// How hard it can turn, rad/s².
    pub turn_authority: f32,
    /// Its strike. A walker without one only crowds its target.
    pub peck: Option<Peck>,
    /// How it slams the ground at a target its strike does not reach; `None`
    /// for one that does not. Only a walker with a strike (`peck`) slams.
    pub slam: Option<SlamConfig>,
    /// How the blows it takes are judged; `None` for one nothing harms.
    pub harm: Option<HarmConfig>,
    /// Its shell, if it wears one, which the blow that kills it breaks off
    /// in shards: the parts of its dress worn brittle.
    pub shell: Option<Shell>,
    /// Whether it stops at an edge rather than follow someone over it.
    pub keeps_off_edges: bool,
    /// Its wits, given the distance it holds from what it attacks.
    pub brain: fn(f32) -> Brain,
}

/// What water and wind see of a stilt walker: two stilts, a haunch, a neck and a
/// head, and not the air between them that the capsule round it also holds.
///
/// It weighs what the capsule says, which is far more than this displaces,
/// so it wades on its stilts until the water reaches its eye, and past that
/// walks the bottom. The legs are straight and the neck upright: a rest pose
/// is all a rigid body can carry.
fn stilts_and_head(rig: &StiltRigConfig, clearance: f32) -> BulkShape {
    // Heights above the foot centres, which sit `clearance` below the
    // capsule's centre.
    let hip = rig.standing_height();
    let shoulder = hip + rig.haunch_height;
    let crown = shoulder + rig.neck_length;
    let at = |height: f32, across: f32| Vector3::new(across, height - clearance, 0.0);
    let capsule = |length: f32, radius: f32| ConvexShape::Capsule {
        half_height: 0.5 * length + radius,
        radius,
    };
    let stilt = capsule(hip, rig.leg_radius);
    BulkShape::displacing(vec![
        Volume::at(stilt.clone(), at(0.5 * hip, -0.5 * rig.hip_width)),
        Volume::at(stilt, at(0.5 * hip, 0.5 * rig.hip_width)),
        Volume::at(
            capsule(rig.haunch_height, rig.haunch_radius),
            at(hip + 0.5 * rig.haunch_height, 0.0),
        ),
        Volume::at(
            capsule(rig.neck_length, rig.neck_radius),
            at(shoulder + 0.5 * rig.neck_length, 0.0),
        ),
        Volume::at(
            ConvexShape::Sphere {
                radius: rig.head_radius,
            },
            at(crown, 0.0),
        ),
    ])
}

impl StiltWalker {
    /// Stand it on the ground at its place. Nothing, if there is no ground
    /// there: the level moved and its spot went with it, and dropping it
    /// silently beats spawning something that falls forever.
    pub fn spawn(self, world: &mut World) -> Vec<Entity> {
        let rig = self.rig;
        // The capsule covers the whole creature, so its centre — and with
        // it the character's ground clearance — sits at half its height.
        let clearance = rig.body_height() * 0.5;
        let radius = rig.head_radius;
        let mut locomotion = LocomotionConfig::creature(self.speed, radius, clearance);
        if let Some(peck) = self.peck {
            locomotion.sprint_speed_mul = peck.lunge / self.speed;
        }
        let (air_steer_speed, jump_speed) = (locomotion.air_steer_speed, locomotion.jump_speed);

        let Some(surface_y) = named_ground(world, self.at) else {
            return Vec::new();
        };

        let initial_pos = Point3::new(self.at.x, surface_y + clearance, self.at.z);
        let animator =
            StiltAnimator::new(rig, initial_pos, clearance, 0.0).wearing(self.dress.clone());
        // Posed as it stands, so that a level looked at without being run
        // shows it.
        let posed = PosedModel {
            model: self.dress.model.clone(),
            poses: animator.poses_from(&initial_pos.coords),
            frame: PoseFrame::Position,
        };
        let drape = self.dress.drape.is_some().then(|| {
            let mut mesh = ProceduralMesh::default();
            animator.drape_into(
                &initial_pos.coords,
                &UnitQuaternion::identity(),
                &mut mesh.primitives,
            );
            mesh
        });

        // It holds station a run-up away from touching its target: what
        // its legs need to bring its body up to its lunge speed. Any nearer
        // and its blow is a push; it backs off to there before it throws
        // one, and throws it from anywhere about there.
        let contact = radius + TARGET_HALF_WIDTH;
        let rush = |peck: Peck, carry: f32| Rush {
            speed: peck.lunge,
            grip: LUNGE_GRIP,
            carry,
            radius,
            half_height: clearance,
            aim: match peck.thrown {
                Thrown::Lunge => RushAim::Facing,
                Thrown::Pounce { .. } => RushAim::Leap,
            },
        };
        let (standoff, reach) = match self.peck {
            Some(Peck {
                thrown: Thrown::Pounce { from, reach },
                ..
            }) => (from, reach),
            peck => {
                let run_up = peck.map_or(0.0, |peck| rush(peck, 0.0).run_up());
                let standoff = contact + run_up;
                (standoff, standoff * (1.0 + REACH_PAST_STANDOFF))
            }
        };
        // It keeps the room from its kin that the two of them need to turn
        // aside from each other at a walk.
        let spacing = 2.0 * radius + self.speed * self.speed / LUNGE_GRIP;

        let (body_handle, upright, tipping) = {
            let mut physics = world.write_resource::<PhysicsResource>();
            let body_handle = physics.world.create_body(
                RigidBodyDesc::dynamic()
                    .position(initial_pos)
                    .gravity_scale(1.0)
                    .linear_damping(0.0)
                    .angular_damping(0.95),
            );
            physics.world.attach_collider(
                body_handle,
                ColliderDesc::capsule(clearance, radius)
                    .density(self.density)
                    .restitution(0.0)
                    .give(FLESH_GIVE)
                    .friction_model(FrictionModel::Isotropic(0.8))
                    .bulk(stilts_and_head(&rig, clearance)),
            );
            // A capsule has nothing to resist a torque about its long axis,
            // so without this it topples the first time it clips a rock. Let
            // go when it is knocked down (`AttitudeControl`), as the
            // player's is, and for good when it dies.
            let upright = physics
                .world
                .create_constraint(ConstraintKind::KeepAttitude {
                    body: body_handle,
                    pitch: 0.0,
                    compliance: 0.0,
                    max_impulse: f32::INFINITY,
                    righting: None,
                });
            // It gets up as the player does, however heavy and tall it is.
            let mass = physics
                .world
                .body(body_handle)
                .map_or(0.0, |body| body.mass());
            let gravity = physics.world.config().gravity.norm();
            let tipping = mass * gravity * clearance;
            locomotion.down = DownConfig::tipped_at(tipping);
            (body_handle, upright, tipping)
        };

        let mut entity = world
            .create_entity()
            // Intent is the seam: `BrainSystem` writes it, the shared
            // character control chain reads it. Neither knows about the
            // other, and neither knows what this one has for a head.
            .with(CharacterIntent::default())
            .with(CharacterState::default())
            .with(locomotion)
            .with(Grounding::default())
            .with(AttitudeControl::new(upright, tipping))
            .with(animator)
            .with(posed)
            .with(Position(initial_pos.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Rotation(0.0))
            .with(Orientation::default())
            .with(Renderable)
            .with(SensorSet::default())
            .with(ContactCandidates::default())
            .with(RigidBodyComponent(body_handle))
            .with(
                Actuator::character()
                    .with_non_support_grip(0.0)
                    .with_drive_gain(5.0)
                    // It stands on two feet apart, not on the point its
                    // capsule touches at: driving against what will not give
                    // way, a point off its axis would whirl it round.
                    .with_patch_radius(radius)
                    .with_allowance(Allowance::character(
                        air_steer_speed,
                        self.turn_authority,
                        jump_speed,
                    )),
            )
            .with(DriveIntent::default())
            .with(BodyMotion::default())
            .with(Perception::ground_creature(self.sight_range))
            .with((self.brain)(standoff).keeping_apart(spacing));
        if let Some(peck) = self.peck {
            entity = entity
                .with(
                    MeleeAttack::new(peck.damage, reach, rush(peck, reach), peck.punch)
                        .with_timing(peck.windup, peck.recovery),
                )
                .with(Commitment::default());
            if let Some(haul) = peck.haul {
                entity = entity.with(Haul::new(haul));
            }
        }
        if let Some(slam) = self.slam {
            entity = entity.with(Slam::new(slam));
        }
        if self.keeps_off_edges {
            entity = entity.with(KeepsOffEdges::new(radius, BRAKES));
        }
        if let Some(config) = self.harm {
            entity = entity
                .with(Harm {
                    config,
                    death: Death::Dies {
                        lingers: CORPSE_SECONDS,
                    },
                    ..Harm::default()
                })
                .with(Ragdoll::new(vec![upright]));
        }
        if let Some(drape) = drape {
            entity = entity.with(drape);
        }
        if let Some(shell) = self.shell {
            entity = entity.with(Shell {
                parts: self.dress.brittle_parts(),
                ..shell
            });
        }
        vec![entity.build()]
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Point3;

    use super::*;

    /// The lightest walker's density, kg/m³: the peeper's.
    const PEEPER_DENSITY: f32 = 300.0;
    use crate::physics::{PhysicsWorld, RigidBodyHandle};
    use crate::water::buoyancy::{lift, StillWater};

    /// A peeper's body standing with its feet on a floor at zero.
    fn walker(world: &mut PhysicsWorld) -> RigidBodyHandle {
        let rig = StiltRigConfig::default();
        let clearance = rig.body_height() * 0.5;
        let body =
            world.create_body(RigidBodyDesc::dynamic().position(Point3::new(0.0, clearance, 0.0)));
        world.attach_collider(
            body,
            ColliderDesc::capsule(clearance, rig.head_radius)
                .density(PEEPER_DENSITY)
                .bulk(stilts_and_head(&rig, clearance)),
        );
        body
    }

    #[test]
    fn a_walker_as_light_as_a_peeper_wades_on_its_stilts_and_is_never_floated_off_them() {
        let mut world = PhysicsWorld::default();
        let body = walker(&mut world);
        let weight = world.body(body).unwrap().mass() * 9.81;
        let rig = StiltRigConfig::default();

        // Knee deep, the capsule round it would already have floated it.
        let knee_deep = StillWater {
            surface: 0.5 * rig.standing_height(),
            floor: 0.0,
        };
        assert!(lift(&world, body, &knee_deep) < 0.05 * weight);
        // Over its eye, it still keeps its feet.
        let drowned = StillWater {
            surface: 2.0 * rig.body_height(),
            floor: 0.0,
        };
        let fully = lift(&world, body, &drowned);
        assert!(fully < weight, "lift {fully} N against weight {weight} N");
    }
}
