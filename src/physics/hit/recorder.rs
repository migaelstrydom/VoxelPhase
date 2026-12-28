use generational_arena::Arena;
use nalgebra::{Point3, Vector3};
use rustc_hash::{FxHashMap, FxHashSet};
use smallvec::SmallVec;

use super::event::Hit;
use super::patch::Patch;
use super::side::Side;
use super::stop::{effective_mass, overall_approach, Meeting, Mover};
use crate::physics::body::RigidBody;
use crate::physics::collider::Collider;
use crate::physics::constraint::types::Constraint;
use crate::physics::handle::{ColliderHandle, RigidBodyHandle};
use crate::physics::pipeline::pair::{PairHeader, SolverContact, SolverManifold};

/// Default [`HitConfig::speed`], m/s.
pub const HIT_SPEED: f32 = 0.5;

/// When a contact is a hit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HitConfig {
    /// Closing speed, m/s, past which a contact that takes impulse is a hit.
    /// A resting contact closes at one substep of gravity (about 0.04 m/s),
    /// a waking body at about the same, a joint pushing a body into a
    /// contact at none.
    pub speed: f32,
}

impl Default for HitConfig {
    fn default() -> Self {
        Self { speed: HIT_SPEED }
    }
}

/// The bodies and colliders either side of a pair, as its header names them.
type PairKey = (
    Option<RigidBodyHandle>,
    Option<ColliderHandle>,
    RigidBodyHandle,
    Option<ColliderHandle>,
);

fn key_of(header: &PairHeader) -> PairKey {
    (
        header.body_a,
        header.collider_a,
        header.body_b,
        header.collider_b,
    )
}

/// The frame's hits, gathered from every solve: the main substeps' and CCD's.
#[derive(Debug, Default)]
pub(crate) struct HitRecorder {
    /// One per pair, the fastest of the frame's substeps.
    hits: Vec<Hit>,
    /// Where each pair's hit is in `hits`.
    index: FxHashMap<PairKey, usize>,
    /// The pairs hit the frame before.
    previous: FxHashSet<PairKey>,
    /// This solve's fast pairs, kept for their capacity.
    pending: Vec<Pending>,
    /// Where each pending pair is in `pending`.
    pending_index: FxHashMap<PairKey, usize>,
    /// The bodies held against the world this frame, which back every blow.
    held: FxHashSet<RigidBodyHandle>,
    /// This solve's pending sides by body: each pending pair's slot and
    /// side, kept for its capacity.
    sides_of: FxHashMap<RigidBodyHandle, SmallVec<[(usize, Side); 2]>>,
}

/// A pair one solve found closing fast, while its patch is gathered.
#[derive(Debug)]
struct Pending {
    key: PairKey,
    approach: f32,
    normal: Vector3<f32>,
    restitution: f32,
    give: f32,
    /// Its contacts within its give of touching.
    meetings: Vec<Meeting>,
    /// The normal impulse the solve passed between the pair, N·s, summed
    /// over its contacts.
    carried: f32,
    /// Whether each side, `[a, b]`, is held against the world or pressed
    /// against the blow by another of its contacts in this solve.
    backed: [bool; 2],
    /// The pair was hit the frame before too.
    continues: bool,
}

/// How squarely another contact must press a side against a blow to back
/// it: the cosine between the two pushes on it, opposed.
const BACKING: f32 = 0.5;

impl HitRecorder {
    /// Start a frame: drop the last frame's hits, remembering which pairs
    /// they were, and take the bodies `held` against the world this frame.
    /// Called once per frame, before any solve.
    pub(crate) fn begin_frame(&mut self, held: impl IntoIterator<Item = RigidBodyHandle>) {
        self.held.clear();
        self.held.extend(held);
        self.previous.clear();
        self.previous.extend(self.index.keys().copied());
        self.hits.clear();
        self.index.clear();
    }

    /// The frame's hits so far.
    pub(crate) fn hits(&self) -> &[Hit] {
        &self.hits
    }

    /// Fold one solve of `manifolds` into the frame's hits. Must run after
    /// the solver has written each contact's `approach_speed` and impulse;
    /// `substep_dt` is the solve's step, which turns a contact's closing
    /// allowance back into the gap it has left.
    pub(crate) fn record_solved(
        &mut self,
        config: &HitConfig,
        manifolds: &[SolverManifold],
        bodies: &Arena<RigidBody>,
        colliders: &Arena<Collider>,
        constraints: &Arena<Constraint>,
        substep_dt: f32,
    ) {
        self.pending.clear();
        self.pending_index.clear();
        for manifold in manifolds {
            self.note_if_fast(config, manifold);
        }
        if self.pending.is_empty() {
            return;
        }
        // A pair's contacts can come in more than one manifold (a body over
        // several of the ground's triangles): its patch is all of them.
        for manifold in manifolds {
            let key = key_of(&manifold.header);
            let Some(&slot) = self.pending_index.get(&key) else {
                continue;
            };
            let pending = &mut self.pending[slot];
            let give = pending.give;
            pending.carried += manifold
                .contacts
                .iter()
                .map(|c| c.accumulated_normal_impulse)
                .sum::<f32>();
            pending.meetings.extend(
                manifold
                    .contacts
                    .iter()
                    .filter(|c| within_give(c, give, substep_dt))
                    .map(|c| Meeting {
                        point: c.point,
                        normal: c.normal,
                        approach: c.approach_speed,
                    }),
            );
        }
        self.note_backing(manifolds);
        let pending = std::mem::take(&mut self.pending);
        for pair in &pending {
            self.keep_fastest(pair.key, hit_of(pair, bodies, colliders, constraints));
        }
        self.pending = pending;
    }

    /// Start gathering `manifold`'s pair if one of its contacts took impulse
    /// closing faster than `config.speed`.
    fn note_if_fast(&mut self, config: &HitConfig, manifold: &SolverManifold) {
        let Some(fastest) = manifold
            .contacts
            .iter()
            .filter(|c| c.accumulated_normal_impulse > 0.0)
            .max_by(|a, b| a.approach_speed.total_cmp(&b.approach_speed))
        else {
            return;
        };
        if fastest.approach_speed < config.speed {
            return;
        }
        let header = &manifold.header;
        let key = key_of(header);
        match self.pending_index.get(&key) {
            Some(&slot) => {
                let pending = &mut self.pending[slot];
                if fastest.approach_speed > pending.approach {
                    pending.approach = fastest.approach_speed;
                    pending.normal = fastest.normal;
                    pending.restitution = header.restitution;
                    pending.give = header.give;
                }
            }
            None => {
                self.pending_index.insert(key, self.pending.len());
                self.pending.push(Pending {
                    key,
                    approach: fastest.approach_speed,
                    normal: fastest.normal,
                    restitution: header.restitution,
                    give: header.give,
                    meetings: Vec::new(),
                    carried: 0.0,
                    backed: [
                        header.body_a.is_some_and(|a| self.held.contains(&a)),
                        self.held.contains(&header.body_b),
                    ],
                    continues: self.previous.contains(&key),
                });
            }
        }
    }

    /// Mark each pending side that another of its contacts in `manifolds`
    /// pressed against the blow: one that took impulse, pushing it the way
    /// opposite the blow's push.
    fn note_backing(&mut self, manifolds: &[SolverManifold]) {
        self.sides_of.clear();
        for (slot, pending) in self.pending.iter().enumerate() {
            for (side, body) in [(Side::A, pending.key.0), (Side::B, Some(pending.key.2))] {
                if let Some(body) = body {
                    self.sides_of.entry(body).or_default().push((slot, side));
                }
            }
        }
        for manifold in manifolds {
            let header = &manifold.header;
            let touched = [header.body_a, Some(header.body_b)]
                .into_iter()
                .flatten()
                .any(|body| self.sides_of.contains_key(&body));
            if !touched {
                continue;
            }
            let Some(normal) = manifold
                .contacts
                .iter()
                .find(|c| c.accumulated_normal_impulse > 0.0)
                .map(|c| c.normal)
            else {
                continue;
            };
            let key = key_of(header);
            let pushes = [
                (header.body_a, Side::A.push(&normal)),
                (Some(header.body_b), Side::B.push(&normal)),
            ];
            for (body, push) in pushes {
                let Some(sides) = body.and_then(|body| self.sides_of.get(&body)) else {
                    continue;
                };
                for &(slot, side) in sides {
                    let pending = &mut self.pending[slot];
                    let blow = side.push(&pending.normal);
                    if pending.key != key && push.dot(&blow) < -BACKING {
                        pending.backed[side.index()] = true;
                    }
                }
            }
        }
    }

    /// Keep `hit` as its pair's, unless the pair already closed faster in an
    /// earlier solve this frame.
    fn keep_fastest(&mut self, key: PairKey, hit: Hit) {
        match self.index.get(&key) {
            Some(&slot) => {
                if hit.approach > self.hits[slot].approach {
                    self.hits[slot] = hit;
                }
            }
            None => {
                self.index.insert(key, self.hits.len());
                self.hits.push(hit);
            }
        }
    }
}

/// Whether `contact` is part of the patch: it took impulse, or the gap it has
/// left is within the pair's give.
fn within_give(contact: &SolverContact, give: f32, substep_dt: f32) -> bool {
    contact.accumulated_normal_impulse > 0.0 || contact.closing_allowance * substep_dt <= give
}

fn hit_of(
    pair: &Pending,
    bodies: &Arena<RigidBody>,
    colliders: &Arena<Collider>,
    constraints: &Arena<Constraint>,
) -> Hit {
    let (body_a, collider_a, body_b, collider_b) = pair.key;
    let points: Vec<Point3<f32>> = pair.meetings.iter().map(|m| m.point).collect();
    let count = points.len().max(1) as f32;
    let point = Point3::from(
        points
            .iter()
            .fold(Vector3::zeros(), |sum, p| sum + p.coords)
            / count,
    );
    let [a, b] = [body_a, Some(body_b)].map(|body| Mover::of(body, bodies, constraints));
    let mass_of = |sides| effective_mass(sides, &point, &pair.normal);
    let mass = mass_of([a, b]);
    Hit {
        body_a,
        collider_a,
        body_b,
        collider_b,
        point,
        normal: pair.normal,
        approach: pair.approach,
        overall_approach: overall_approach(
            [a, b],
            &pair.meetings,
            &pair.normal,
            pair.approach,
            mass,
        ),
        restitution: pair.restitution,
        give: pair.give,
        bluntness: side_bluntness(body_a, collider_a, bodies, colliders).min(side_bluntness(
            Some(body_b),
            collider_b,
            bodies,
            colliders,
        )),
        effective_mass: mass,
        side_masses: [mass_of([a, None]), mass_of([None, b])],
        carried: pair.carried,
        backed: pair.backed,
        patch: Patch::spanned(&points, &pair.normal),
        continues: pair.continues,
    }
}

/// Bluntness of one side: its collider's, or where the contact kept no
/// collider, the sharpest of its body's. Static geometry has none.
fn side_bluntness(
    body: Option<RigidBodyHandle>,
    collider: Option<ColliderHandle>,
    bodies: &Arena<RigidBody>,
    colliders: &Arena<Collider>,
) -> f32 {
    if let Some(collider) = collider.and_then(|c| colliders.get(c.0)) {
        return collider.bluntness();
    }
    body.and_then(|b| bodies.get(b.0))
        .map_or(f32::INFINITY, |body| {
            body.colliders()
                .iter()
                .filter_map(|c| colliders.get(c.0))
                .map(Collider::bluntness)
                .fold(f32::INFINITY, f32::min)
        })
}
