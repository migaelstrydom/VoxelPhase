//! Pushing touching bodies out of each other, by moving them.
//!
//! ```text
//!   SolverManifold ──prepare (once a substep)──▶ ContactCorrection
//!                                                      │ × iterations
//!                          CorrectedTransforms ◀──push─┘
//! ```
//!
//! What does not change while bodies are corrected (masses, how deep a
//! contact was when it was generated) is looked up once; an iteration reads
//! and writes nothing but the corrected transforms.

use generational_arena::{Arena, Index};
use nalgebra::{Matrix3, Point3, Vector3};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::physics::body::RigidBody;
use crate::physics::math::integrate_orientation;
use crate::physics::pipeline::pair::{PairHeader, SolverContact, SolverManifold};

use super::body_pair::is_kinematic_static;
use super::corrected_transforms::CorrectedTransforms;
use super::position_correction::PositionCorrectionConfig;

/// One side of a contact, as its correction needs it.
#[derive(Debug, Clone, Copy)]
struct Side {
    /// Its place among the corrected transforms.
    slot: usize,
    /// Where the body was when the contact was generated.
    base_position: Point3<f32>,
    inv_mass: f32,
}

/// How a contact turns its bodies, when correcting it does.
#[derive(Debug, Clone, Copy)]
struct Turning {
    lever_a: Vector3<f32>,
    lever_b: Vector3<f32>,
    inv_inertia_a: Matrix3<f32>,
    inv_inertia_b: Matrix3<f32>,
}

/// One contact to correct.
#[derive(Debug, Clone)]
struct ContactCorrection {
    /// `None` for static geometry.
    a: Option<Side>,
    b: Side,
    normal: Vector3<f32>,
    /// How deep the contact was when it was generated. A speculative contact's
    /// gap is room still to close before any penetration begins.
    depth: f32,
    /// How far a unit correction moves the bodies apart along the normal.
    inv_mass: f32,
    /// The correction so far, over every iteration.
    accumulated: f32,
    /// Boxed because hardly any contact has one.
    turning: Option<Box<Turning>>,
}

/// How far a contact is corrected in one iteration.
#[derive(Debug, Clone, Copy)]
struct Reach {
    /// Share of what is left to correct.
    factor: f32,
    slop: f32,
    /// The most a shallow contact is corrected by.
    shallow: f32,
    /// The most a contact at `deep_threshold` or beyond is corrected by.
    deep: f32,
    deep_threshold: f32,
}

impl Reach {
    /// The correction for a contact `separation` deeper than the slop.
    fn correction(&self, separation: f32) -> f32 {
        let correction = separation * self.factor;
        if self.shallow <= 0.0 {
            return correction;
        }
        let cap = if self.deep_threshold > self.slop && separation > self.slop {
            let t = ((separation - self.slop) / (self.deep_threshold - self.slop)).min(1.0);
            self.shallow + t * (self.deep - self.shallow)
        } else {
            self.shallow
        };
        correction.min(cap)
    }
}

/// Every contact of a substep, ready to correct.
#[derive(Debug)]
pub(crate) struct ContactCorrections {
    contacts: Vec<ContactCorrection>,
    reach: Reach,
}

impl ContactCorrections {
    /// Prepare the contacts, gathering their bodies into `transforms`, which
    /// has none yet.
    ///
    /// Contacts of `hinged` bodies turn them: they are pinned at one point, so
    /// moving them alone cannot resolve a penetration. Turning every body that
    /// touches something would be unstable for stacks, as it fights friction.
    pub fn prepare(
        bodies: &Arena<RigidBody>,
        manifolds: &[SolverManifold],
        generation_positions: &FxHashMap<Index, Point3<f32>>,
        hinged: &FxHashSet<Index>,
        config: &PositionCorrectionConfig,
        dt: f32,
        transforms: &mut CorrectedTransforms,
    ) -> Self {
        let mut contacts = Vec::with_capacity(manifolds.iter().map(|m| m.contacts.len()).sum());
        // By slot: where each body was when the contacts were generated.
        let mut base_positions: Vec<Point3<f32>> = Vec::new();
        for SolverManifold {
            header,
            contacts: touching,
        } in manifolds
        {
            let mut side = |index: Index| {
                let body = bodies.get(index)?;
                let slot = transforms.gather(index, body);
                if slot == base_positions.len() {
                    let base = generation_positions.get(&index).copied();
                    base_positions.push(base.unwrap_or_else(|| body.position()));
                }
                Some(Side {
                    slot,
                    base_position: base_positions[slot],
                    inv_mass: if index == header.body_b.0 && is_kinematic_static(body, header) {
                        1.0
                    } else {
                        body.inv_mass()
                    },
                })
            };
            let a = header.body_a.map(|handle| side(handle.0));
            let (Some(b), false) = (side(header.body_b.0), matches!(a, Some(None))) else {
                continue;
            };
            let a = a.flatten();
            let turns = hinged.contains(&header.body_b.0)
                || header.body_a.is_some_and(|a| hinged.contains(&a.0));
            contacts.extend(touching.iter().filter_map(|contact| {
                let turning = turns.then(|| Turning::of(bodies, header, contact, a.as_ref(), &b));
                ContactCorrection::new(a, b, contact, turning)
            }));
        }
        Self {
            contacts,
            reach: Reach {
                factor: config.correction_factor,
                slop: config.slop,
                shallow: config.max_correction_speed * dt,
                deep: config.deep_correction_speed * dt,
                deep_threshold: config.deep_threshold,
            },
        }
    }

    /// Correct each contact once, in order.
    pub fn iterate(&mut self, transforms: &mut CorrectedTransforms) {
        for contact in &mut self.contacts {
            contact.correct(&self.reach, transforms);
        }
    }
}

impl Turning {
    fn of(
        bodies: &Arena<RigidBody>,
        header: &PairHeader,
        contact: &SolverContact,
        a: Option<&Side>,
        b: &Side,
    ) -> Self {
        let inv_inertia = |index: Index| {
            let body = bodies.get(index);
            body.map_or_else(Matrix3::zeros, RigidBody::world_inv_inertia)
        };
        let lever = |side: &Side| contact.point - side.base_position;
        Self {
            lever_a: a.map_or_else(Vector3::zeros, lever),
            lever_b: lever(b),
            inv_inertia_a: header
                .body_a
                .map_or_else(Matrix3::zeros, |handle| inv_inertia(handle.0)),
            inv_inertia_b: inv_inertia(header.body_b.0),
        }
    }

    /// What turning adds to how far a unit correction along `normal` moves the
    /// bodies apart.
    fn inv_mass_along(&self, normal: &Vector3<f32>) -> f32 {
        let of = |lever: &Vector3<f32>, inv_inertia: &Matrix3<f32>| {
            (inv_inertia * lever.cross(normal)).cross(lever)
        };
        let both = of(&self.lever_a, &self.inv_inertia_a) + of(&self.lever_b, &self.inv_inertia_b);
        both.dot(normal)
    }
}

impl ContactCorrection {
    /// `None` when nothing can move the bodies apart.
    fn new(
        a: Option<Side>,
        b: Side,
        contact: &SolverContact,
        turning: Option<Turning>,
    ) -> Option<Self> {
        let linear = a.map_or(0.0, |a| a.inv_mass) + b.inv_mass;
        let inv_mass = match &turning {
            Some(turning) => linear + turning.inv_mass_along(&contact.normal),
            None => linear,
        };
        (inv_mass > 0.0).then(|| Self {
            a,
            b,
            normal: contact.normal,
            depth: contact.depth - contact.gap,
            inv_mass,
            accumulated: 0.0,
            turning: turning.map(Box::new),
        })
    }

    fn correct(&mut self, reach: &Reach, transforms: &mut CorrectedTransforms) {
        let moved = |side: &Side| transforms.at(side.slot).position - side.base_position;
        let apart = moved(&self.b) - self.a.as_ref().map_or_else(Vector3::zeros, moved);
        let separation = self.depth - apart.dot(&self.normal) - reach.slop;
        if separation <= 0.0 {
            return;
        }

        let before = self.accumulated;
        self.accumulated = (before + reach.correction(separation) / self.inv_mass).max(0.0);
        let applied = self.accumulated - before;
        if applied.abs() <= 1e-10 {
            return;
        }

        let push = self.normal * applied;
        if let Some(a) = self.a.filter(|a| a.inv_mass > 0.0) {
            let transform = transforms.at_mut(a.slot);
            transform.position -= push * a.inv_mass;
            if let Some(turning) = &self.turning {
                let angle = turning.inv_inertia_a * turning.lever_a.cross(&-push);
                transform.rotation = integrate_orientation(transform.rotation, angle, 1.0);
            }
        }
        if self.b.inv_mass > 0.0 {
            let transform = transforms.at_mut(self.b.slot);
            transform.position += push * self.b.inv_mass;
            if let Some(turning) = &self.turning {
                let angle = turning.inv_inertia_b * turning.lever_b.cross(&push);
                transform.rotation = integrate_orientation(transform.rotation, angle, 1.0);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::contact::FeatureId;
    use crate::physics::body::RigidBodyDesc;
    use crate::physics::collider::HARD_GIVE;
    use crate::physics::drive::plan::TractionRow;
    use crate::physics::handle::RigidBodyHandle;

    const START: [Point3<f32>; 2] = [Point3::new(0.0, 0.0, 0.0), Point3::new(0.0, 1.0, 0.0)];
    const DT: f32 = 1.0 / 240.0;

    /// Two bodies of 1 kg and 3 kg, the upper one `depth` into the other,
    /// touching half a metre off their centres.
    fn overlapping(depth: f32) -> (Arena<RigidBody>, SolverManifold) {
        let mut bodies = Arena::new();
        let mut body = |mass: f32, y: f32| {
            let desc = RigidBodyDesc::dynamic().position(Point3::new(0.0, y, 0.0));
            let mut body = RigidBody::new(desc);
            body.set_mass_properties(mass, Matrix3::identity() * mass);
            RigidBodyHandle(bodies.insert(body))
        };
        let (a, b) = (body(1.0, 0.0), body(3.0, 1.0));
        let header = PairHeader {
            body_a: Some(a),
            body_b: b,
            collider_a: None,
            collider_b: None,
            restitution: 0.0,
            friction: 0.5,
            give: HARD_GIVE,
        };
        let contact = SolverContact {
            point: Point3::new(0.5, 0.5, 0.0),
            normal: Vector3::y(),
            depth,
            raw_normal: Vector3::y(),
            raw_depth: depth,
            gap: 0.0,
            closing_allowance: 0.0,
            approach_speed: 0.0,
            feature_id: FeatureId(0),
            warm_normal_impulse: 0.0,
            warm_friction_impulse_ws: Vector3::zeros(),
            accumulated_normal_impulse: 0.0,
            accumulated_friction_impulse_ws: Vector3::zeros(),
            accumulated_torsional_impulse: 0.0,
            tangential_scale: 1.0,
            traction: TractionRow::default(),
        };
        let contacts = smallvec::smallvec![contact];
        (bodies, SolverManifold { header, contacts })
    }

    /// The bodies' transforms after correcting the contact once.
    fn corrected(depth: f32, hinge: bool) -> [(Point3<f32>, f32); 2] {
        let (mut bodies, manifold) = overlapping(depth);
        let (a, b) = (manifold.header.body_a.unwrap().0, manifold.header.body_b.0);
        let hinged = hinge.then_some(b).into_iter().collect();
        let mut transforms = CorrectedTransforms::default();
        ContactCorrections::prepare(
            &bodies,
            &[manifold],
            &FxHashMap::default(),
            &hinged,
            &PositionCorrectionConfig::default(),
            DT,
            &mut transforms,
        )
        .iterate(&mut transforms);
        transforms.write_back(&mut bodies);
        [a, b].map(|index| (bodies[index].position(), bodies[index].rotation().angle()))
    }

    /// They move apart, the lighter one further, and neither turns: turning
    /// what merely touches something fights friction in a stack.
    #[test]
    fn overlapping_bodies_move_apart_by_their_masses_without_turning() {
        let [(a, turn_a), (b, turn_b)] = corrected(0.02, false);
        let (down, up) = (START[0].y - a.y, b.y - START[1].y);
        assert!(up > 1e-5 && (down - 3.0 * up).abs() < 1e-6, "{down} {up}");
        assert_eq!((turn_a, turn_b), (0.0, 0.0));
    }

    /// A body pinned at a hinge can only get clear by turning.
    #[test]
    fn a_hinged_bodys_contact_turns_it() {
        let [(_, turn_a), (_, turn_b)] = corrected(0.02, true);
        assert!(turn_a > 1e-5 && turn_b > 1e-5, "{turn_a} {turn_b}");
    }

    #[test]
    fn an_overlap_within_the_slop_is_left_alone() {
        let slop = PositionCorrectionConfig::default().slop;
        assert_eq!(corrected(slop * 0.9, false).map(|(at, _)| at), START);
    }
}
