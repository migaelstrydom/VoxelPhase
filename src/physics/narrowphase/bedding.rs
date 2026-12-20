//! Ground does not push out what already stood in it: it holds it there.
//!
//! A collider whose body comes to meet static geometry while it stands in it
//! (a stone let go of in its socket) is *bedded* as deep as it stands. Its
//! contacts with static geometry claim only what is deeper than that, so it
//! is held up where it is, goes no further in, and comes out freely. Bedding
//! only ever shrinks, with the depth the collider is found at:
//!
//! ```text
//!     let go      lifted a little   let down again      clear
//!   ──┌──┐──        ┌──┐              ┌──┐              ┌──┐
//!   ▓▓│  │▓▓      ──│  │──          ──│  │──            └──┘
//!   ▓▓└──┘▓▓      ▓▓└──┘▓▓          ▓▓└──┘▓▓          ──────────
//!    bedded d      bedded d' < d     held at d'        not bedded
//! ```

use crate::collision::contact::ContactManifold;
use crate::physics::collider::Collider;

/// Take what `collider` is bedded by off the depths of `manifold`, its
/// contacts with static geometry now, having let the bedding shrink to the
/// deepest of them. A contact that is less deep is left the rest as a gap,
/// as a speculative contact has: the ground arrests the collider there once
/// it is as deep as it was anywhere.
///
/// With no contacts it is clear, or so deep that no surface passes through
/// it (`is_buried`), and then stays bedded as it was until one does.
pub(super) fn hold_bedded(
    collider: &mut Collider,
    manifold: Option<&mut ContactManifold>,
    is_buried: impl FnOnce() -> bool,
) {
    let Some(manifold) = manifold else {
        if !is_buried() {
            collider.set_bedding(0.0);
        }
        return;
    };
    let deepest = manifold
        .points
        .iter()
        .map(|point| point.raw_depth)
        .fold(0.0, f32::max);
    let bedding = collider.bedding().min(deepest);
    collider.set_bedding(bedding);
    if bedding <= 0.0 {
        return;
    }
    for point in &mut manifold.points {
        point.raw_depth -= bedding;
        point.depth = point.raw_depth.max(0.0);
        point.gap = (-point.raw_depth).max(0.0);
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Point3, Vector3};

    use super::*;
    use crate::collision::contact::{ContactPoint, FeatureId};
    use crate::physics::collision_filter::CollisionFilter;
    use crate::physics::ColliderDesc;

    /// A collider just let go of where it stands.
    fn let_go() -> Collider {
        let mut collider = Collider::new(ColliderDesc::sphere(1.0), CollisionFilter::default());
        collider.set_bedding(f32::INFINITY);
        collider
    }

    /// What `collider`, found in the ground by `raw` at each contact, is left
    /// claiming there: its solver depths and gaps.
    fn found(collider: &mut Collider, raw: &[f32]) -> Vec<(f32, f32)> {
        let contact =
            |&raw| ContactPoint::new(Point3::origin(), Vector3::y(), raw, FeatureId::SINGLE);
        let mut manifold = ContactManifold {
            points: raw.iter().map(contact).collect(),
        };
        hold_bedded(collider, Some(&mut manifold), || true);
        manifold.points.iter().map(|p| (p.depth, p.gap)).collect()
    }

    #[test]
    fn what_is_let_go_in_the_ground_is_held_where_it_stands() {
        let mut collider = let_go();
        assert_eq!(
            found(&mut collider, &[0.5, 0.25]),
            [(0.0, 0.0), (0.0, 0.25)]
        );
        assert_eq!(collider.bedding(), 0.5);
        // Pressed further in, it is pushed back by that much and no more.
        assert_eq!(
            found(&mut collider, &[0.75, 0.5]),
            [(0.25, 0.0), (0.0, 0.0)]
        );
        assert_eq!(collider.bedding(), 0.5);
    }

    #[test]
    fn bedding_lost_by_rising_does_not_come_back() {
        let mut collider = let_go();
        found(&mut collider, &[0.5]);
        assert_eq!(found(&mut collider, &[0.25]), [(0.0, 0.0)]);
        assert_eq!(found(&mut collider, &[0.5]), [(0.25, 0.0)]);
    }

    #[test]
    fn what_has_been_clear_of_the_ground_is_bedded_no_more() {
        let mut collider = let_go();
        found(&mut collider, &[0.5]);
        hold_bedded(&mut collider, None, || false);
        assert_eq!(
            found(&mut collider, &[0.5, -0.01]),
            [(0.5, 0.0), (0.0, 0.0)]
        );
    }

    /// No surface passes through what is wholly under the ground, so it has no
    /// contacts there; they are found once a corner of it comes out.
    #[test]
    fn what_is_wholly_under_the_ground_stays_bedded() {
        let mut collider = let_go();
        hold_bedded(&mut collider, None, || true);
        assert_eq!(found(&mut collider, &[1.25]), [(0.0, 0.0)]);
        hold_bedded(&mut collider, None, || true);
        assert_eq!(found(&mut collider, &[1.25]), [(0.0, 0.0)]);
    }
}
