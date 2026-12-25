//! What a hung body hangs from.

use nalgebra::{Point3, Vector3};
use specs::{Component, VecStorage};

use crate::physics::{
    ColliderHandle, ConstraintHandle, ConstraintKind, PhysicsWorld, RigidBodyHandle,
};

/// How far its hook may be carried from where it was hung before the body
/// comes off it, m. Early, so that the body falls clear of what is coming
/// down over it: let go at 0.3 m, the horned gate's crescent caught between
/// its falling horns, and three arches in ten jammed half way down.
const GIVES_WAY: f32 = 0.1;
/// How far the hook moves before the anchor follows it, m: more than a
/// resting body's jitter.
const STIRRED: f32 = 1e-3;
/// How far to the side of its hook a body's middle may be for it to hang
/// still, m.
const PLUMB: f32 = 0.01;

/// A body hanging on a ball joint from a collider of another.
#[derive(Component)]
#[storage(VecStorage)]
pub struct Hanging {
    /// The joint, from the world to the hung body.
    joint: ConstraintHandle,
    /// The body it hangs from.
    from: RigidBodyHandle,
    /// The collider of that body it hangs from.
    hook: ColliderHandle,
    /// The point it hangs by, in the hook's frame.
    on_hook: Point3<f32>,
    /// Where that point was when it was hung, in the world.
    hung_at: Point3<f32>,
}

/// Where a hook is and how it moves.
struct HookMotion {
    at: Point3<f32>,
    velocity: Vector3<f32>,
}

impl Hanging {
    /// Hangs `body` from `hook`, a collider of `from`, by the point `at` of
    /// the world. `None` if either is not there.
    pub fn hang(
        physics: &mut PhysicsWorld,
        body: RigidBodyHandle,
        from: RigidBodyHandle,
        hook: ColliderHandle,
        at: Point3<f32>,
    ) -> Option<Self> {
        let holder = physics.body(from)?;
        let hook_frame = physics
            .collider(hook)?
            .world_transform(holder.position(), holder.rotation());
        let hung = physics.body(body)?;
        let on_body = hung.rotation().inverse() * (at - hung.position());
        let joint = ConstraintKind::world_ball_joint(body, at, on_body, 0.0, f32::MAX);
        Some(Self {
            joint: physics.create_constraint(joint),
            from,
            hook,
            on_hook: hook_frame.inverse_transform_point(&at),
            hung_at: at,
        })
    }

    /// Carries the joint's anchor along with the hook. False if the hook has
    /// given way.
    pub(super) fn follow(&self, physics: &mut PhysicsWorld) -> bool {
        let Some(hook) = self.hook_motion(physics) else {
            return false;
        };
        if (hook.at - self.hung_at).norm() > GIVES_WAY {
            return false;
        }
        let Some(joint) = physics.constraint_mut(self.joint) else {
            return false;
        };
        let ConstraintKind::BallJoint {
            body_b,
            local_anchor_a,
            anchor_velocity,
            ..
        } = &mut joint.kind
        else {
            unreachable!("a body hangs on a ball joint");
        };
        let body = *body_b;
        if (hook.at.coords - *local_anchor_a).norm() > STIRRED {
            *local_anchor_a = hook.at.coords;
            *anchor_velocity = hook.velocity;
            physics.wake_body(body);
        } else {
            *anchor_velocity = Vector3::zeros();
        }
        self.keep_swinging(physics, body, hook.at);
        true
    }

    /// Keeps `body` awake until it hangs plumb: at the end of each swing it
    /// is slow enough for long enough to fall asleep there, leaning.
    fn keep_swinging(&self, physics: &mut PhysicsWorld, body: RigidBodyHandle, hook: Point3<f32>) {
        let aside = physics
            .body(body)
            .map_or(0.0, |hung| (hung.position() - hook).xz().norm());
        if aside > PLUMB {
            physics.wake_body(body);
        }
    }

    /// Lets `body`, the hung one, go.
    pub(super) fn let_go(&self, physics: &mut PhysicsWorld, body: RigidBodyHandle) {
        physics.remove_constraint(self.joint);
        physics.wake_body(body);
    }

    /// Where the hook is now. `None` once it is off the body it was on.
    fn hook_motion(&self, physics: &PhysicsWorld) -> Option<HookMotion> {
        let holder = physics.body(self.from)?;
        if !holder.colliders().contains(&self.hook) {
            return None;
        }
        let at = physics
            .collider(self.hook)?
            .world_transform(holder.position(), holder.rotation())
            * self.on_hook;
        Some(HookMotion {
            at,
            velocity: holder.velocity_at(at),
        })
    }
}
