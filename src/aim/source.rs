//! What the player is currently aiming.

use nalgebra::{Point3, Vector3};

use crate::character::grab::{self, GrabConfig};
use crate::character::{ArmState, Throws};
use crate::physics::{CollisionFilter, PhysicsWorld, RigidBodyHandle};
use crate::projectile::{grenade_launch, GrenadeBelt, GrenadeConfig};

use super::launch::Launch;

/// Which throw a prediction belongs to.
///
/// The HUD reads this rather than inferring from the arm: what is being aimed
/// is the aim module's decision, and a second reader of the arm state would be
/// a second place to keep the rule.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AimKind {
    /// A grenade, thrown along the camera's look direction.
    Grenade,
    /// Whatever the character is holding, thrown along its facing.
    HeldObject,
}

/// Everything a source needs to state its launch.
pub struct AimContext<'a> {
    /// The physics world, for the bodies a source may need to weigh.
    pub physics: &'a PhysicsWorld,
    /// The character doing the throwing.
    pub thrower: RigidBodyHandle,
    /// The thrower's position (pelvis).
    pub position: Point3<f32>,
    /// The thrower's horizontal facing, unit length.
    pub facing: Vector3<f32>,
    /// The direction the camera looks, as a Y rotation.
    pub look_angle: f32,
    /// Camera pitch, positive looking down.
    pub camera_pitch: f32,
    /// What the arm is doing, which is what decides whether there is anything
    /// in hand to throw.
    pub arm: &'a ArmState,
}

/// Something the player can throw.
///
/// Each source owns two things and nothing else: the arc its throw produces,
/// and the bodies that arc must not be allowed to hit. Adding a weapon means
/// adding an impl here — the prediction system, the cursor and the flight
/// integrator stay untouched.
pub trait AimSource {
    /// Which throw this is, for whoever draws the result.
    fn kind(&self) -> AimKind;

    /// The arc a throw right now would fly, or `None` when this source has
    /// nothing to throw.
    fn launch(&self, ctx: &AimContext) -> Option<Launch>;

    /// Bodies the predicted flight must ignore: the thrower it starts inside,
    /// and anything that is about to become the projectile.
    fn ignored_bodies(&self, ctx: &AimContext) -> Vec<RigidBodyHandle> {
        vec![ctx.thrower]
    }

    /// The projectile as a collider: its predicted flight touches what it
    /// would.
    fn projectile(&self, ctx: &AimContext) -> CollisionFilter;
}

/// Aiming a grenade. Has nothing to throw once the belt is empty and the last
/// grenade off it has left the hand.
pub struct GrenadeAim<'a> {
    config: &'a GrenadeConfig,
    /// The grenades the thrower carries, if it carries any.
    belt: Option<&'a GrenadeBelt>,
    /// The throws it has in hand, if it throws at all.
    throws: Option<&'a Throws>,
}

impl<'a> GrenadeAim<'a> {
    pub fn new(
        config: &'a GrenadeConfig,
        belt: Option<&'a GrenadeBelt>,
        throws: Option<&'a Throws>,
    ) -> Self {
        Self {
            config,
            belt,
            throws,
        }
    }

    /// Whether there is a grenade to aim: one on the belt, or one in the hand,
    /// which flies where the aim is as it leaves.
    fn has_grenade(&self) -> bool {
        self.belt.is_some_and(|belt| belt.count(self.config) > 0)
            || self
                .throws
                .is_some_and(|throws| !throws.strokes().is_empty())
    }
}

impl AimSource for GrenadeAim<'_> {
    fn kind(&self) -> AimKind {
        AimKind::Grenade
    }

    fn launch(&self, ctx: &AimContext) -> Option<Launch> {
        self.has_grenade().then(|| {
            grenade_launch(
                self.config,
                ctx.position,
                ctx.look_angle,
                ctx.camera_pitch,
                ctx.physics.config().gravity,
            )
        })
    }

    fn projectile(&self, _ctx: &AimContext) -> CollisionFilter {
        CollisionFilter::DEFAULT
    }
}

/// Aiming whatever is in hand. Has nothing to throw unless the arm is holding
/// something.
pub struct HeldObjectAim<'a> {
    config: &'a GrabConfig,
}

impl<'a> HeldObjectAim<'a> {
    pub fn new(config: &'a GrabConfig) -> Self {
        Self { config }
    }

    /// The body in hand, if there is one.
    fn held_body(ctx: &AimContext) -> Option<RigidBodyHandle> {
        match ctx.arm {
            ArmState::Holding { target_body, .. } => Some(*target_body),
            _ => None,
        }
    }
}

impl AimSource for HeldObjectAim<'_> {
    fn kind(&self) -> AimKind {
        AimKind::HeldObject
    }

    fn launch(&self, ctx: &AimContext) -> Option<Launch> {
        let body = Self::held_body(ctx)?;
        grab::throw_launch(ctx.physics, body, ctx.facing, &self.config.throw)
    }

    fn projectile(&self, ctx: &AimContext) -> CollisionFilter {
        Self::held_body(ctx).map_or(CollisionFilter::DEFAULT, |body| ctx.physics.filter_of(body))
    }

    fn ignored_bodies(&self, ctx: &AimContext) -> Vec<RigidBodyHandle> {
        match Self::held_body(ctx) {
            Some(body) => vec![ctx.thrower, body],
            None => vec![ctx.thrower],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::RigidBodyDesc;

    /// Whether a thrower with `belt` and `throws` has a grenade's arc to show.
    fn has_an_arc(belt: &GrenadeBelt, throws: &Throws) -> bool {
        let mut physics = PhysicsWorld::default();
        let thrower = physics.create_body(RigidBodyDesc::dynamic());
        let ctx = AimContext {
            physics: &physics,
            thrower,
            position: Point3::origin(),
            facing: Vector3::z(),
            look_angle: 0.0,
            camera_pitch: 0.0,
            arm: &ArmState::Idle,
        };
        GrenadeAim::new(&GrenadeConfig::default(), Some(belt), Some(throws))
            .launch(&ctx)
            .is_some()
    }

    fn empty_belt() -> GrenadeBelt {
        let mut belt = GrenadeBelt::default();
        while belt.take(&GrenadeConfig::default()) {}
        belt
    }

    #[test]
    fn a_stocked_belt_has_an_arc_and_an_empty_one_has_none() {
        assert!(has_an_arc(&GrenadeBelt::default(), &Throws::default()));
        assert!(!has_an_arc(&empty_belt(), &Throws::default()));
    }

    /// The last grenade keeps its arc until it leaves the hand.
    #[test]
    fn the_last_grenade_has_an_arc_while_it_is_in_the_hand() {
        const WIND_UP: f32 = 0.1;
        let belt = empty_belt();
        let mut throws = Throws::default();
        throws.advance(0.0, Some(Vector3::z()), WIND_UP);
        assert!(has_an_arc(&belt, &throws));
        throws.advance(WIND_UP, None, WIND_UP);
        assert!(!has_an_arc(&belt, &throws));
    }
}
