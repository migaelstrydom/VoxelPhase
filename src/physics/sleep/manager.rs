use rustc_hash::FxHashSet;

use generational_arena::Arena;
use nalgebra::Vector3;

use crate::physics::body::RigidBody;
use crate::physics::constraint::types::Constraint;
use crate::physics::handle::RigidBodyHandle;
use crate::physics::pipeline::pair::{PairManifold, SolverManifold};
use crate::physics::sleep::energy::SleepTracker;
use crate::physics::sleep::links::ContactLinks;
use crate::physics::sleep::push::overcome;
use crate::physics::sleep::reach::Reach;
use crate::physics::sleep::wake::WakeEvents;

/// Configuration for the sleep system.
#[derive(Debug, Clone, Copy)]
pub struct SleepManagerConfig {
    /// Enable sleeping for dynamic bodies.
    pub enabled: bool,
    /// Linear velocity threshold (m/s) below which a body is a sleep candidate.
    pub linear_threshold: f32,
    /// Angular velocity threshold (rad/s) below which a body is a sleep candidate.
    pub angular_threshold: f32,
    /// Physics substeps (1/240 s) a body must remain below both thresholds
    /// before sleeping.
    pub delay_substeps: u32,
    /// The same for a body that touches others that can move. A blasted pile
    /// settles in fits: it stands still for a good part of a second, then a
    /// clump lets go. Asleep in the pause, its stones prop up what should have
    /// slid; at an eighth of a second big piles slumped a quarter less than
    /// they do with sleep off, at one second a tenth less.
    pub pile_delay_substeps: u32,
    /// How far a moving body keeps the pile it is in awake.
    pub reach: Reach,
}

impl Default for SleepManagerConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            linear_threshold: 0.1,
            angular_threshold: 0.15,
            delay_substeps: 30,
            pile_delay_substeps: 240,
            reach: Reach::default(),
        }
    }
}

pub struct SleepManager {
    /// Master toggle for sleeping behavior.
    enabled: bool,
    /// Tracks per-body velocity and sleep candidacy.
    sleep_tracker: SleepTracker,
    /// Substeps a body on its own is still for before it sleeps.
    delay_substeps: u32,
    /// Substeps a body touching others that can move is.
    pile_delay_substeps: u32,
    /// How far a moving body keeps the pile it is in awake.
    reach: Reach,
    /// Who touches whom, sleepers included.
    links: ContactLinks,
    /// The awake bodies that something other than contacts moves this frame.
    driven: Vec<RigidBodyHandle>,
    /// Bodies a driven one pushed, last frame, harder than they hold.
    pushed: FxHashSet<RigidBodyHandle>,
    /// Awake bodies found still for long enough to sleep, this frame.
    ready: FxHashSet<RigidBodyHandle>,
    /// The bodies moving as this frame opened, which its wakes spread from.
    moving: Vec<RigidBodyHandle>,
    /// Pending wake events to apply this frame.
    wake_events: WakeEvents,
    /// Set of bodies currently sleeping.
    sleeping: FxHashSet<RigidBodyHandle>,
}

impl SleepManager {
    pub fn new(config: SleepManagerConfig) -> Self {
        Self {
            enabled: config.enabled,
            sleep_tracker: SleepTracker::new(config.linear_threshold, config.angular_threshold),
            delay_substeps: config.delay_substeps,
            pile_delay_substeps: config.pile_delay_substeps,
            reach: config.reach,
            links: ContactLinks::default(),
            driven: Vec::new(),
            pushed: FxHashSet::default(),
            ready: FxHashSet::default(),
            moving: Vec::new(),
            wake_events: WakeEvents::new(),
            sleeping: FxHashSet::default(),
        }
    }

    pub fn sync_bodies(&mut self, bodies: &Arena<RigidBody>) {
        self.sleeping.retain(|handle| bodies.contains(handle.0));
        self.sleep_tracker.retain_live(bodies);
    }

    pub fn is_sleeping(&self, handle: RigidBodyHandle) -> bool {
        self.sleeping.contains(&handle)
    }

    pub fn sleeping_snapshot(&self) -> FxHashSet<RigidBodyHandle> {
        self.sleeping.clone()
    }

    /// The sleeping bodies, borrowed: for a pass that only reads them.
    pub fn sleeping(&self) -> &FxHashSet<RigidBodyHandle> {
        &self.sleeping
    }

    /// Immediately put a body to sleep.
    pub fn sleep_body(&mut self, handle: RigidBodyHandle) {
        self.sleeping.insert(handle);
        self.sleep_tracker.clear_body(handle);
    }

    pub fn wake_body(&mut self, handle: RigidBodyHandle) {
        self.sleeping.remove(&handle);
        self.sleep_tracker.clear_body(handle);
    }

    pub fn note_kinematic_move(&mut self, handle: RigidBodyHandle) {
        self.wake_events.push(handle);
    }

    /// Forgets what `body` touched, as it is removed or changes shape, and
    /// wakes whatever that was.
    pub fn wake_beside(&mut self, body: RigidBodyHandle) {
        for beside in self.links.forget(body) {
            self.wake_body(beside);
        }
    }

    /// Finds what this frame's wakes will spread from. Call it once whatever
    /// disturbs bodies from outside has woken them.
    pub fn open_frame(&mut self, bodies: &Arena<RigidBody>, constraints: &Arena<Constraint>) {
        if !self.enabled {
            return;
        }
        for handle in std::mem::take(&mut self.pushed) {
            if self.is_sleeping(handle) {
                self.wake_body(handle);
            }
        }
        self.driven = self
            .awake(bodies)
            .filter(|(handle, body)| {
                body.is_kinematic()
                    || body.support_drive().is_some()
                    || self.sleep_tracker.is_disturbed(*handle)
            })
            .map(|(handle, _)| handle)
            .collect();
        self.moving = self.moving(bodies, &kept_awake(constraints));
    }

    /// The bodies awake that can move.
    fn awake<'a>(
        &'a self,
        bodies: &'a Arena<RigidBody>,
    ) -> impl Iterator<Item = (RigidBodyHandle, &'a RigidBody)> {
        bodies
            .iter()
            .filter(|(_, body)| !body.is_static())
            .map(|(index, body)| (RigidBodyHandle(index), body))
            .filter(|(handle, _)| !self.is_sleeping(*handle))
    }

    /// The bodies awake that are moving, or that `kept_awake` holds up from
    /// sleeping.
    fn moving(
        &self,
        bodies: &Arena<RigidBody>,
        kept_awake: &FxHashSet<RigidBodyHandle>,
    ) -> Vec<RigidBodyHandle> {
        self.awake(bodies)
            .filter(|(handle, body)| {
                body.is_kinematic()
                    || kept_awake.contains(handle)
                    || self.sleep_tracker.is_moving(*handle)
            })
            .map(|(handle, _)| handle)
            .collect()
    }

    /// Wakes the sleepers that `manifolds`, all the contacts a narrowphase
    /// pass found, put within reach of a moving body, and returns them.
    /// `starters` are the bodies that pass was started by; none for a frame's
    /// first, which every awake body starts.
    ///
    /// A body woken here had no contacts generated while it slept, so the
    /// caller generates them before solving; they may wake more.
    pub fn wake_near(
        &mut self,
        starters: Option<&FxHashSet<RigidBodyHandle>>,
        manifolds: &[PairManifold],
        bodies: &Arena<RigidBody>,
        up: Vector3<f32>,
    ) -> FxHashSet<RigidBodyHandle> {
        if !self.enabled {
            return FxHashSet::default();
        }
        let awake: Vec<_> = self.awake(bodies).map(|(handle, _)| handle).collect();
        let starters: Vec<_> = match starters {
            Some(woken) => woken.iter().copied().collect(),
            None => awake.clone(),
        };
        let unheld = self.links.refresh(&starters, manifolds, bodies, up);

        let near = self.reach.kept_awake(&self.moving, &awake, &self.links);
        // A sleeper whose contacts have never been seen stands on nobody
        // knows what: it wakes when touched, and is known from then on.
        let unknown = manifolds.iter().flat_map(|manifold| {
            let (a, b) = (manifold.header.body_a, manifold.header.body_b);
            [a, a.map(|_| b)].into_iter().flatten()
        });
        let woken: FxHashSet<_> = unknown
            .filter(|handle| !self.links.is_known(*handle))
            .chain(near)
            .chain(unheld)
            .filter(|handle| self.is_sleeping(*handle))
            .collect();
        for handle in &woken {
            self.sleeping.remove(handle);
            if let Some(body) = bodies.get(handle.0) {
                self.sleep_tracker.watch(*handle, body);
            }
        }
        woken
    }

    /// The bodies that this frame's driven ones pushed, over a substep `dt`
    /// long, harder than they hold.
    pub fn overcome(
        &self,
        bodies: &Arena<RigidBody>,
        solved: &[SolverManifold],
        gravity: Vector3<f32>,
        dt: f32,
    ) -> FxHashSet<RigidBodyHandle> {
        overcome(&self.driven, bodies, solved, gravity, dt)
    }

    /// Wakes `pushed` as the next frame opens.
    pub fn wake_next_frame(&mut self, pushed: FxHashSet<RigidBodyHandle>) {
        self.pushed.extend(pushed);
    }

    /// Wake the bodies queued by kinematic moves since the last call.
    pub fn apply_wake_events(&mut self) {
        let queued: Vec<RigidBodyHandle> =
            self.wake_events.drain().map(|event| event.body).collect();
        if !self.enabled {
            return;
        }
        for handle in queued {
            self.wake_body(handle);
        }
    }

    pub fn filter_active_manifolds(&self, manifolds: &[SolverManifold]) -> Vec<SolverManifold> {
        if !self.enabled {
            return manifolds.to_vec();
        }

        manifolds
            .iter()
            .filter(|manifold| {
                let body_b_awake = !self.is_sleeping(manifold.header.body_b);
                let body_a_awake = manifold
                    .header
                    .body_a
                    .map(|h| !self.is_sleeping(h))
                    .unwrap_or(false);
                body_a_awake || body_b_awake
            })
            .cloned()
            .collect()
    }

    /// Watches every awake body after a substep `dt` long, and notes those
    /// long enough still to sleep.
    pub fn watch(&mut self, bodies: &Arena<RigidBody>, constraints: &Arena<Constraint>, dt: f32) {
        if !self.enabled {
            return;
        }
        let kept_awake = kept_awake(constraints);
        for (idx, body) in bodies.iter().filter(|(_, body)| body.is_dynamic()) {
            let handle = RigidBodyHandle(idx);
            if self.is_sleeping(handle) || kept_awake.contains(&handle) {
                continue;
            }
            let delay = if self.links.of(handle).is_empty() {
                self.delay_substeps
            } else {
                self.pile_delay_substeps
            };
            if self.sleep_tracker.update_body(handle, body, dt) >= delay {
                self.ready.insert(handle);
            }
        }
    }

    /// Puts to sleep, as a frame closes, the bodies long still that nothing
    /// moving is near. Not before: a body asleep for part of a frame would be
    /// solved without its weight for the rest.
    pub fn fall_asleep(&mut self, bodies: &mut Arena<RigidBody>, constraints: &Arena<Constraint>) {
        let ready = std::mem::take(&mut self.ready);
        if !self.enabled || ready.is_empty() {
            return;
        }
        let mut moving = self.moving(bodies, &kept_awake(constraints));
        moving.retain(|handle| !ready.contains(handle));
        let restless: Vec<_> = self
            .awake(bodies)
            .map(|(handle, _)| handle)
            .filter(|handle| !ready.contains(handle))
            .collect();
        let near = self.reach.kept_awake(&moving, &restless, &self.links);
        for handle in ready {
            if near.contains(&handle) || self.is_sleeping(handle) {
                continue;
            }
            let Some(body) = bodies.get_mut(handle.0) else {
                continue;
            };
            body.set_linear_velocity(Vector3::zeros());
            body.set_angular_velocity(Vector3::zeros());
            self.sleeping.insert(handle);
        }
    }
}

/// The bodies an active constraint forbids to sleep; each kind says for
/// itself, through [`ConstraintKind::permits_sleep`]. One pass over the
/// constraints, rather than one per awake body.
///
/// Conservative for two-body constraints where both bodies are at rest (e.g.
/// a "glue" constraint), which keep both awake. The proper fix is
/// constraint-aware island building — constraints become edges in the contact
/// graph, and entire islands sleep/wake as a unit. See
/// `CONSTRAINT_SYSTEM_PLAN.md` ("Constraint islands for sleeping").
///
/// [`ConstraintKind::permits_sleep`]: crate::physics::constraint::ConstraintKind::permits_sleep
fn kept_awake(constraints: &Arena<Constraint>) -> FxHashSet<RigidBodyHandle> {
    constraints
        .iter()
        .filter(|(_, c)| c.active && !c.kind.permits_sleep())
        .flat_map(|(_, c)| c.kind.referenced_bodies())
        .collect()
}
