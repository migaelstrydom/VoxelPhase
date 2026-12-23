//! Who touches whom, remembered while bodies sleep.
//!
//! A sleeping body generates no contacts, but it does not move either: what
//! it touched when it fell asleep it still touches, until one of the two
//! wakes, is removed or changes shape. The links of a pair with an awake body
//! are replaced each frame by what the narrowphase finds; those of two
//! sleepers stay as they are.

use generational_arena::Arena;
use nalgebra::Vector3;
use rustc_hash::{FxHashMap, FxHashSet};
use smallvec::SmallVec;

use crate::physics::body::RigidBody;
use crate::physics::handle::RigidBodyHandle;
use crate::physics::pipeline::pair::PairManifold;

/// How much of a contact's normal is upright, from which the lower body holds
/// the upper one up: under it the face is steeper than 70°.
const HOLDS_UP: f32 = 0.35;

/// One body as another that touches it sees it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Link {
    /// The body touched.
    pub to: RigidBodyHandle,
    /// Whether it holds the other up.
    pub holds: bool,
}

/// What one body touches.
#[derive(Debug, Default, Clone)]
struct Touching {
    /// The bodies that can move.
    bodies: SmallVec<[Link; 6]>,
    /// Whether it touches static geometry or a static body.
    ground: bool,
}

/// The contacts between the bodies of a world that can move, sleepers' too.
#[derive(Debug, Default)]
pub struct ContactLinks {
    /// Every body whose contacts have been generated since it was made.
    touching: FxHashMap<RigidBodyHandle, Touching>,
}

impl ContactLinks {
    /// Whether what `body` touches is known. It is not for a body that has
    /// slept since it was made.
    pub fn is_known(&self, body: RigidBodyHandle) -> bool {
        self.touching.contains_key(&body)
    }

    /// The bodies `body` touches that can move.
    pub fn of(&self, body: RigidBodyHandle) -> &[Link] {
        self.touching.get(&body).map_or(&[], |t| &t.bodies)
    }

    /// Whether `body` touches something that cannot move.
    pub fn is_on_ground(&self, body: RigidBodyHandle) -> bool {
        self.touching.get(&body).is_some_and(|t| t.ground)
    }

    /// Replaces everything `starters` touched by `manifolds`, all the contacts
    /// a narrowphase pass started by them found. Returns the bodies that have
    /// lost one of `starters` from under them.
    pub fn refresh(
        &mut self,
        starters: &[RigidBodyHandle],
        manifolds: &[PairManifold],
        bodies: &Arena<RigidBody>,
        up: Vector3<f32>,
    ) -> Vec<RigidBodyHandle> {
        let mut held: Vec<(RigidBodyHandle, RigidBodyHandle)> = Vec::new();
        for &starter in starters {
            let was = self.touching.insert(starter, Touching::default());
            for link in was.into_iter().flat_map(|t| t.bodies) {
                let Some(other) = self.touching.get_mut(&link.to) else {
                    continue;
                };
                if other.bodies.iter().any(|l| l.to == starter && l.holds) {
                    held.push((link.to, starter));
                }
                other.bodies.retain(|l| l.to != starter);
            }
        }
        for manifold in manifolds {
            self.add(manifold, bodies, up);
        }
        held.retain(|(body, by)| !self.of(*body).iter().any(|link| link.to == *by));
        held.into_iter().map(|(body, _)| body).collect()
    }

    fn add(&mut self, manifold: &PairManifold, bodies: &Arena<RigidBody>, up: Vector3<f32>) {
        let Some(contact) = manifold.manifold.points.first() else {
            return;
        };
        let moves = |body: &RigidBodyHandle| bodies.get(body.0).is_some_and(|b| !b.is_static());
        let a = manifold.header.body_a.filter(moves);
        let b = Some(manifold.header.body_b).filter(moves);
        let (Some(a), Some(b)) = (a, b) else {
            if let Some(body) = a.or(b) {
                self.touching.entry(body).or_default().ground = true;
            }
            return;
        };
        // The normal points from a to b.
        let rise = contact.raw_normal.dot(&up);
        self.link(a, b, rise < -HOLDS_UP);
        self.link(b, a, rise > HOLDS_UP);
    }

    fn link(&mut self, from: RigidBodyHandle, to: RigidBodyHandle, holds: bool) {
        // A sleeper never woken has more contacts than this one.
        let Some(touching) = self.touching.get_mut(&from) else {
            return;
        };
        match touching.bodies.iter_mut().find(|link| link.to == to) {
            // Two bodies of several colliders may meet in several places.
            Some(link) => link.holds |= holds,
            None => touching.bodies.push(Link { to, holds }),
        }
    }

    /// Forgets `body`, and returns the bodies that touched it.
    pub fn forget(&mut self, body: RigidBodyHandle) -> Vec<RigidBodyHandle> {
        let Some(was) = self.touching.remove(&body) else {
            return Vec::new();
        };
        let beside: Vec<_> = was.bodies.iter().map(|link| link.to).collect();
        for other in &beside {
            if let Some(other) = self.touching.get_mut(other) {
                other.bodies.retain(|link| link.to != body);
            }
        }
        beside
    }

    /// Every body joined to one of `from` through bodies touching.
    pub fn piles_of(
        &self,
        from: impl Iterator<Item = RigidBodyHandle>,
    ) -> Vec<Vec<RigidBodyHandle>> {
        let mut seen = FxHashSet::default();
        let mut piles = Vec::new();
        for start in from {
            if !seen.insert(start) {
                continue;
            }
            let mut pile = vec![start];
            let mut next = 0;
            while next < pile.len() {
                for link in self.of(pile[next]) {
                    if seen.insert(link.to) {
                        pile.push(link.to);
                    }
                }
                next += 1;
            }
            piles.push(pile);
        }
        piles
    }
}

/// Contacts made by hand.
#[cfg(test)]
pub(super) mod testing {
    use nalgebra::Point3;

    use crate::collision::contact::{ContactManifold, ContactPoint, FeatureId};
    use crate::physics::body::RigidBodyDesc;
    use crate::physics::collider::HARD_GIVE;
    use crate::physics::pipeline::pair::PairHeader;

    use super::*;

    /// A world of `count` dynamic bodies.
    pub fn bodies(count: usize) -> (Arena<RigidBody>, Vec<RigidBodyHandle>) {
        let mut bodies = Arena::new();
        let handles = (0..count)
            .map(|_| RigidBodyHandle(bodies.insert(RigidBody::new(RigidBodyDesc::dynamic()))))
            .collect();
        (bodies, handles)
    }

    /// `body` standing on static geometry.
    pub fn on_ground(body: RigidBodyHandle) -> PairManifold {
        manifold(None, body, Vector3::y())
    }

    /// `a` and `b` touching, along `normal` from the first to the second.
    pub fn touching(a: RigidBodyHandle, b: RigidBodyHandle, normal: Vector3<f32>) -> PairManifold {
        manifold(Some(a), b, normal)
    }

    fn manifold(
        a: Option<RigidBodyHandle>,
        b: RigidBodyHandle,
        normal: Vector3<f32>,
    ) -> PairManifold {
        let feature = FeatureId::from_face_pair(0, 0);
        PairManifold {
            header: PairHeader {
                body_a: a,
                body_b: b,
                collider_a: None,
                collider_b: None,
                restitution: 0.0,
                friction: 0.5,
                give: HARD_GIVE,
            },
            manifold: ContactManifold::single(ContactPoint::new(
                Point3::origin(),
                normal,
                0.0,
                feature,
            )),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::testing::{bodies, on_ground, touching};
    use super::*;

    /// Two sleepers stay linked while a pass started by others goes by.
    #[test]
    fn sleepers_links_outlive_the_passes_they_take_no_part_in() {
        let (world, b) = bodies(3);
        let mut links = ContactLinks::default();
        let stack = [on_ground(b[0]), touching(b[0], b[1], Vector3::y())];
        links.refresh(&b, &stack, &world, Vector3::y());
        links.refresh(&b[2..], &[], &world, Vector3::y());

        let under = Link {
            to: b[0],
            holds: true,
        };
        assert_eq!(links.of(b[1]), &[under]);
        assert!(links.is_on_ground(b[0]));
    }

    /// A body whose support has gone from under it is named; one whose
    /// neighbour has gone from beside it is not.
    #[test]
    fn losing_a_support_is_noticed() {
        let (world, b) = bodies(3);
        let mut links = ContactLinks::default();
        let was = [
            touching(b[0], b[1], Vector3::y()),
            touching(b[0], b[2], Vector3::x()),
        ];
        links.refresh(&b, &was, &world, Vector3::y());

        assert_eq!(links.refresh(&b[..1], &was, &world, Vector3::y()), &[]);
        assert_eq!(links.refresh(&b[..1], &[], &world, Vector3::y()), &[b[1]]);
        assert!(links.of(b[2]).is_empty());
    }

    #[test]
    fn forgetting_a_body_names_what_touched_it() {
        let (world, b) = bodies(2);
        let mut links = ContactLinks::default();
        links.refresh(
            &b,
            &[touching(b[0], b[1], Vector3::y())],
            &world,
            Vector3::y(),
        );

        assert_eq!(links.forget(b[0]), &[b[1]]);
        assert!(!links.is_known(b[0]) && links.of(b[1]).is_empty());
    }
}
