//! Wave-body coupling: injects wave disturbances from rigid body interactions.
//!
//! Three coupling mechanisms:
//! 1. **Impact**: when a body enters the water, inject negative wave velocity
//!    proportional to downward speed, creating a splash depression.
//! 2. **Bobbing**: floating bodies continuously perturb the surface at their
//!    footprint, creating standing wave patterns.
//! 3. **Wake**: velocity-driven bodies (player) moving horizontally through
//!    water inject displacement proportional to speed, creating a wake.
//!
//! No ECS or physics engine dependency — the caller provides body snapshots,
//! the water to test them against, and the ripple field to disturb.

use std::collections::HashMap;

use nalgebra::{Point3, Vector3};

use crate::water::buoyancy::WaterSurface;

/// How a disturbance moves the surface.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Disturbance {
    /// Kicks the surface's vertical velocity: a splash that then spreads.
    Velocity(f32),
    /// Moves the surface directly: tracks a body's motion however damped.
    Displacement(f32),
}

/// Whatever carries surface ripples: the thing the coupler disturbs.
pub trait RippleField {
    /// Disturb the surface over a disc of `radius` about `at`, full at the
    /// centre and fading to nothing at the rim. A zero radius disturbs the
    /// single point. `at` is on the surface, so its height picks the water
    /// where one column holds two.
    fn disturb(&mut self, at: Point3<f32>, radius: f32, disturbance: Disturbance);
}

/// A field with no ripples: disturbances go nowhere. Splash and wake events
/// are still emitted.
#[derive(Debug, Default, Clone, Copy)]
pub struct StillSurface;

impl RippleField for StillSurface {
    fn disturb(&mut self, _at: Point3<f32>, _radius: f32, _disturbance: Disturbance) {}
}

/// Disturbances collected to apply later, when whatever the coupler read the
/// water through no longer holds it.
#[derive(Debug, Default, Clone)]
pub struct Disturbances {
    pub pending: Vec<(Point3<f32>, f32, Disturbance)>,
}

impl RippleField for Disturbances {
    fn disturb(&mut self, at: Point3<f32>, radius: f32, disturbance: Disturbance) {
        self.pending.push((at, radius, disturbance));
    }
}

/// Emitted when a body impacts the water surface.
///
/// Consumed by the ECS layer to spawn splash particle effects.
#[derive(Debug, Clone)]
pub struct SplashEvent {
    /// World-space position on the water surface where the impact occurred.
    pub position: Point3<f32>,
    /// Downward speed of the body at impact (always positive).
    pub speed: f32,
    /// XZ footprint radius of the impacting body.
    pub radius: f32,
}

/// Emitted each frame for a body moving through water with a wake.
///
/// Consumed by the ECS layer to spawn continuous wake spray particles.
#[derive(Debug, Clone)]
pub struct WakeEvent {
    /// World-space position behind the body where spray originates.
    pub position: Point3<f32>,
    /// Horizontal speed of the body (always positive).
    pub speed: f32,
    /// Normalized horizontal movement direction (XZ plane).
    pub direction: nalgebra::Vector3<f32>,
    /// XZ footprint radius of the body.
    pub radius: f32,
}

/// Snapshot of a rigid body's state relevant to wave coupling.
#[derive(Clone)]
pub struct BodySnapshot {
    /// Unique identifier for tracking per-body state across frames.
    pub id: u64,
    /// World-space center of the collider.
    pub position: nalgebra::Point3<f32>,
    /// Linear velocity.
    pub velocity: nalgebra::Vector3<f32>,
    /// Radius of the body's XZ footprint on the water surface.
    pub footprint_radius: f32,
    /// World height of the body's lowest point.
    pub underside: f32,
    /// World height of its highest point.
    pub top: f32,
    /// Mass of the body (kg). Used to scale wave injection — light objects
    /// create smaller disturbances, preventing feedback-driven bouncing.
    pub mass: f32,
    /// Whether this body moves under its own power — a character, a lift —
    /// rather than being carried by the physics it is in.
    ///
    /// Gates the wake in [`WaveBodyCoupler::update`]: a self-propelled
    /// thing pushes water behind it, and a drifting log does not. That is a
    /// gameplay and VFX categorisation, not a physics special case, so its
    /// source is the entity carrying an `Actuator` — see
    /// `docs/TRACTION_DRIVE_DESIGN.md` §7.
    pub is_self_propelled: bool,
}

impl BodySnapshot {
    /// Height below which water reaches enough of the body for it to stir
    /// it: its underside, but no farther below its middle than it is wide,
    /// so that a wader makes no splash until in to the waist.
    fn stirring_from(&self) -> f32 {
        self.underside.max(self.position.y - self.footprint_radius)
    }

    /// Height above which water is over too much of the body for it to
    /// break the surface: its top, but no farther above its middle than it
    /// is wide.
    fn stirring_to(&self) -> f32 {
        self.top.min(self.position.y + self.footprint_radius)
    }
}

/// Per-body persistent state for tracking submersion transitions.
#[derive(Clone, Copy)]
struct BodyWaterState {
    /// Whether the body was submerged (any part below surface) last frame.
    was_submerged: bool,
    /// Frames since last seen (for cleanup).
    age: u32,
}

/// Configuration for wave-body coupling strengths.
///
/// Bobbing and wake use displacement injection (directly moves the surface)
/// which is robust against high wave damping: a rate, so that both are the
/// same at any frame rate. Impact uses velocity injection for a natural
/// splash animation.
pub struct WaveCouplingConfig {
    /// Multiplier for impact wave velocity injection.
    /// Scaled by body downward speed. Higher values create deeper splash
    /// depressions. Must overcome wave damping to produce visible splashes.
    pub impact_strength: f32,
    /// How fast a bobbing body moves the surface under it the other way,
    /// m/s per m/s. The surface it moves carries it in turn, so this damps
    /// its bobbing too: at ten times as much a float hangs where it is let
    /// go and sinks to its line without a bob.
    pub bobbing_strength: f32,
    /// How fast a body moving along the surface draws it down behind itself,
    /// m/s per m/s.
    pub wake_strength: f32,
    /// Minimum downward speed (m/s) to trigger an impact splash.
    pub impact_speed_threshold: f32,
    /// Minimum horizontal speed (m/s) to generate a wake.
    pub wake_speed_threshold: f32,
    /// Reference mass (kg) for wave injection scaling. Bodies at or above this
    /// mass inject at full strength; lighter bodies inject proportionally less.
    /// Prevents light objects (beach balls, etc.) from creating oversized waves
    /// that feed back into buoyancy and cause perpetual bouncing.
    pub reference_mass: f32,
}

impl Default for WaveCouplingConfig {
    fn default() -> Self {
        Self {
            impact_strength: 8.0,
            bobbing_strength: 0.6,
            wake_strength: 2.4,
            impact_speed_threshold: 0.5,
            wake_speed_threshold: 0.3,
            reference_mass: 100.0,
        }
    }
}

/// Tracks per-body water state and injects wave disturbances.
pub struct WaveBodyCoupler {
    config: WaveCouplingConfig,
    body_states: HashMap<u64, BodyWaterState>,
    /// Splash events emitted this frame. Drained by the ECS layer.
    splash_events: Vec<SplashEvent>,
    /// Wake events emitted this frame. Drained by the ECS layer.
    wake_events: Vec<WakeEvent>,
}

impl WaveBodyCoupler {
    pub fn new(config: WaveCouplingConfig) -> Self {
        Self {
            config,
            body_states: HashMap::new(),
            splash_events: Vec::new(),
            wake_events: Vec::new(),
        }
    }

    /// Drain accumulated splash events from the last `update()` call.
    pub fn drain_splash_events(&mut self) -> Vec<SplashEvent> {
        std::mem::take(&mut self.splash_events)
    }

    /// Drain accumulated wake events from the last `update()` call.
    pub fn drain_wake_events(&mut self) -> Vec<WakeEvent> {
        std::mem::take(&mut self.wake_events)
    }

    /// Process all bodies and inject the wave disturbances of `dt` seconds.
    ///
    /// Call this each frame before stepping the wave grid.
    pub fn update(
        &mut self,
        bodies: &[BodySnapshot],
        ripples: &mut dyn RippleField,
        water: &dyn WaterSurface,
        dt: f32,
    ) {
        self.splash_events.clear();
        self.wake_events.clear();

        // Mark all existing entries as aged; we'll reset age for bodies we see.
        for state in self.body_states.values_mut() {
            state.age += 1;
        }

        for body in bodies {
            let sample = water.sample(body.position);

            let is_submerged = sample
                .as_ref()
                .is_some_and(|s| body.stirring_from() < s.surface_level);

            // A body first seen in the water did not fall into it: a boulder
            // cut loose from a lake's bed makes no splash at its surface.
            let was_submerged =
                (self.body_states.get(&body.id)).map_or(is_submerged, |s| s.was_submerged);

            // Update tracking state.
            self.body_states.insert(
                body.id,
                BodyWaterState {
                    was_submerged: is_submerged,
                    age: 0,
                },
            );

            if !is_submerged {
                continue;
            }
            // Bobbing and wakes stir the surface only while the body breaks
            // it; one moving deep under water leaves the surface alone.
            let breaks_surface = sample
                .as_ref()
                .is_some_and(|s| body.stirring_to() >= s.surface_level);

            // Wave injection scales with mass: light objects create smaller
            // disturbances, breaking the feedback loop where self-generated
            // waves inflate buoyancy and cause perpetual bouncing.
            let mass_factor = (body.mass / self.config.reference_mass).min(1.0).max(0.0);

            // 1. Impact: body just entered water with downward velocity.
            if !was_submerged {
                let down_speed = -body.velocity.y;
                if down_speed > self.config.impact_speed_threshold {
                    let strength = -down_speed * self.config.impact_strength * mass_factor;
                    let surface = sample.as_ref().map_or(body.position.y, |s| s.surface_level);
                    ripples.disturb(
                        Point3::new(body.position.x, surface, body.position.z),
                        body.footprint_radius,
                        Disturbance::Velocity(strength),
                    );

                    let surface_y = sample.as_ref().map_or(body.position.y, |s| s.surface_level);
                    self.splash_events.push(SplashEvent {
                        position: Point3::new(body.position.x, surface_y, body.position.z),
                        speed: down_speed,
                        radius: body.footprint_radius,
                    });
                }
            }

            // 2. Bobbing: floating body's vertical motion perturbs surface.
            //    Uses displacement injection so the surface visibly tracks the
            //    body's oscillation regardless of wave damping. Measured
            //    against the surface: a float riding the swell stirs nothing.
            if was_submerged && breaks_surface {
                let vy = body.velocity.y - sample.as_ref().map_or(0.0, |s| s.surface_rise);
                if vy.abs() > 0.01 {
                    let strength = -vy * self.config.bobbing_strength * mass_factor * dt;
                    let surface = sample.as_ref().map_or(body.position.y, |s| s.surface_level);
                    ripples.disturb(
                        Point3::new(body.position.x, surface, body.position.z),
                        body.footprint_radius,
                        Disturbance::Displacement(strength),
                    );
                }
            }

            // 3. Wake: a body moving through the surface, against the
            //    current: a swimmer across a pond, or a crate a river runs
            //    past while something holds it. One drifting with the river
            //    stirs nothing. Displacement is injected behind the body, as
            //    the water passes it.
            if breaks_surface {
                let current = sample.as_ref().map_or(Vector3::zeros(), |s| s.velocity);
                let relative = body.velocity - current;
                let horizontal_vel = Vector3::new(relative.x, 0.0, relative.z);
                let h_speed = horizontal_vel.magnitude();
                if h_speed > self.config.wake_speed_threshold {
                    let move_dir = horizontal_vel / h_speed;

                    // Inject behind the body (opposite movement direction).
                    let wake_offset = -move_dir * body.footprint_radius * 0.8;
                    let wake_pos = body.position + wake_offset;
                    // A swimmer pushes the water at full strength; a body
                    // only carried or held by as much as its mass.
                    let push = if body.is_self_propelled {
                        1.0
                    } else {
                        mass_factor
                    };
                    let strength = -h_speed * self.config.wake_strength * push * dt;
                    let surface_y = sample.as_ref().map_or(body.position.y, |s| s.surface_level);
                    ripples.disturb(
                        Point3::new(wake_pos.x, surface_y, wake_pos.z),
                        0.0,
                        Disturbance::Displacement(strength),
                    );

                    self.wake_events.push(WakeEvent {
                        position: Point3::new(wake_pos.x, surface_y, wake_pos.z),
                        speed: h_speed,
                        direction: move_dir,
                        radius: body.footprint_radius,
                    });
                }
            }
        }

        // Prune bodies not seen for several frames.
        self.body_states.retain(|_, state| state.age < 60);
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Point3, Vector3};

    use super::*;
    use crate::water::buoyancy::WaterSample;

    const DT: f32 = 1.0 / 60.0;

    /// Water standing at 5 m over a flat floor, everywhere.
    struct Flat;

    impl WaterSurface for Flat {
        fn sample(&self, _point: Point3<f32>) -> Option<WaterSample> {
            Some(WaterSample {
                surface_level: 5.0,
                floor_level: 0.0,
                velocity: nalgebra::Vector3::zeros(),
                surface_rise: 0.0,
            })
        }
    }

    /// A ripple field that remembers every disturbance.
    #[derive(Default)]
    struct Recorder {
        disturbances: Vec<Disturbance>,
    }

    impl RippleField for Recorder {
        fn disturb(&mut self, _at: Point3<f32>, _radius: f32, disturbance: Disturbance) {
            self.disturbances.push(disturbance);
        }
    }

    fn body(y: f32, velocity: Vector3<f32>, self_propelled: bool) -> BodySnapshot {
        BodySnapshot {
            id: 1,
            position: Point3::new(5.0, y, 5.0),
            velocity,
            footprint_radius: 0.5,
            underside: y - 0.5,
            top: y + 0.5,
            mass: 20.0,
            is_self_propelled: self_propelled,
        }
    }

    #[test]
    fn impact_splashes_and_disturbs() {
        let mut ripples = Recorder::default();
        let mut coupler = WaveBodyCoupler::new(WaveCouplingConfig::default());
        coupler.update(
            &[body(8.0, Vector3::new(0.0, -5.0, 0.0), false)],
            &mut ripples,
            &Flat,
            DT,
        );
        assert!(
            ripples.disturbances.is_empty(),
            "no disturbance above water"
        );

        coupler.update(
            &[body(4.8, Vector3::new(0.0, -5.0, 0.0), false)],
            &mut ripples,
            &Flat,
            DT,
        );
        assert!(matches!(ripples.disturbances[..], [Disturbance::Velocity(v)] if v < 0.0));
        assert_eq!(coupler.drain_splash_events().len(), 1);
    }

    #[test]
    fn a_body_cut_loose_under_water_makes_no_splash() {
        let mut ripples = Recorder::default();
        let mut coupler = WaveBodyCoupler::new(WaveCouplingConfig::default());
        for y in [1.0, 0.9] {
            let sinking = body(y, Vector3::new(0.0, -2.0, 0.0), false);
            coupler.update(&[sinking], &mut ripples, &Flat, DT);
        }
        assert!(ripples.disturbances.is_empty());
        assert!(coupler.drain_splash_events().is_empty());
    }

    #[test]
    fn bobbing_and_wakes_move_the_surface_as_far_at_any_frame_rate() {
        let moved = |fps: usize| -> f32 {
            let mut ripples = Recorder::default();
            let mut coupler = WaveBodyCoupler::new(WaveCouplingConfig::default());
            let bobbing = body(4.8, Vector3::new(1.0, 0.5, 0.0), false);
            for _ in 0..=fps {
                let seen = std::slice::from_ref(&bobbing);
                coupler.update(seen, &mut ripples, &Flat, 1.0 / fps as f32);
            }
            (ripples.disturbances.iter())
                .map(|d| match d {
                    Disturbance::Displacement(m) => *m,
                    Disturbance::Velocity(_) => panic!("no impact"),
                })
                .sum()
        };
        let (slow, fast) = (moved(30), moved(120));
        assert!(
            (slow - fast).abs() < 0.05 * slow.abs(),
            "{slow} against {fast} m"
        );
    }

    #[test]
    fn bobbing_disturbs_every_frame() {
        let mut ripples = Recorder::default();
        let mut coupler = WaveBodyCoupler::new(WaveCouplingConfig::default());
        coupler.update(
            &[body(4.5, Vector3::new(0.0, 0.5, 0.0), false)],
            &mut ripples,
            &Flat,
            DT,
        );
        coupler.update(
            &[body(4.7, Vector3::new(0.0, -0.3, 0.0), false)],
            &mut ripples,
            &Flat,
            DT,
        );
        assert!(ripples
            .disturbances
            .iter()
            .any(|d| matches!(d, Disturbance::Displacement(_))));
    }

    /// Water at 5 m whose surface is rising at 0.4 m/s: the swell's heave.
    struct Heaving;

    impl WaterSurface for Heaving {
        fn sample(&self, _point: Point3<f32>) -> Option<WaterSample> {
            Some(WaterSample {
                surface_rise: 0.4,
                ..Flat
                    .sample(Point3::origin())
                    .expect("flat water everywhere")
            })
        }
    }

    #[test]
    fn a_float_riding_the_swell_stirs_nothing() {
        let mut ripples = Recorder::default();
        let mut coupler = WaveBodyCoupler::new(WaveCouplingConfig::default());
        for _ in 0..2 {
            coupler.update(
                &[body(4.7, Vector3::new(0.0, 0.4, 0.0), false)],
                &mut ripples,
                &Heaving,
                DT,
            );
        }
        assert!(
            ripples.disturbances.is_empty(),
            "{:?}",
            ripples.disturbances
        );
    }

    /// Water at 5 m running at 1.5 m/s along x: a river.
    struct River;

    impl WaterSurface for River {
        fn sample(&self, _point: Point3<f32>) -> Option<WaterSample> {
            Some(WaterSample {
                velocity: Vector3::new(1.5, 0.0, 0.0),
                ..Flat
                    .sample(Point3::origin())
                    .expect("flat water everywhere")
            })
        }
    }

    #[test]
    fn a_river_wakes_a_body_held_in_it_but_not_one_it_carries() {
        let wakes = |velocity: Vector3<f32>| {
            let mut ripples = Recorder::default();
            let mut coupler = WaveBodyCoupler::new(WaveCouplingConfig::default());
            for _ in 0..2 {
                coupler.update(&[body(4.8, velocity, false)], &mut ripples, &River, DT);
            }
            coupler.wake_events.len()
        };
        assert_eq!(wakes(Vector3::zeros()), 1, "held against the current");
        assert_eq!(wakes(Vector3::new(1.5, 0.0, 0.0)), 0, "carried by it");
    }

    #[test]
    fn player_wake_from_horizontal_movement() {
        let mut ripples = Recorder::default();
        let mut coupler = WaveBodyCoupler::new(WaveCouplingConfig::default());
        coupler.update(
            &[body(4.5, Vector3::zeros(), true)],
            &mut ripples,
            &Flat,
            DT,
        );
        coupler.update(
            &[body(4.5, Vector3::new(3.0, 0.0, 0.0), true)],
            &mut ripples,
            &Flat,
            DT,
        );
        assert_eq!(coupler.drain_wake_events().len(), 1);
        assert!(!ripples.disturbances.is_empty());
    }

    #[test]
    fn stale_bodies_cleaned_up() {
        let mut ripples = Recorder::default();
        let mut coupler = WaveBodyCoupler::new(WaveCouplingConfig::default());
        coupler.update(
            &[body(4.5, Vector3::zeros(), false)],
            &mut ripples,
            &Flat,
            DT,
        );
        assert!(coupler.body_states.contains_key(&1));
        for _ in 0..60 {
            coupler.update(&[], &mut ripples, &Flat, DT);
        }
        assert!(!coupler.body_states.contains_key(&1));
    }

    #[test]
    fn a_broad_flat_body_stirs_only_water_it_reaches() {
        // Water at 5 m; a deck 0.2 m thick, wider than it is high above it.
        let deck = |y: f32| BodySnapshot {
            footprint_radius: 3.0,
            underside: y - 0.1,
            top: y + 0.1,
            ..body(y, Vector3::new(5.0, -1.0, 0.0), true)
        };
        let stirred = |y: f32| {
            let mut ripples = Recorder::default();
            let mut coupler = WaveBodyCoupler::new(WaveCouplingConfig::default());
            for _ in 0..2 {
                coupler.update(&[deck(y)], &mut ripples, &Flat, DT);
            }
            (
                ripples.disturbances.len(),
                coupler.drain_wake_events().len(),
            )
        };
        assert_eq!(stirred(6.0), (0, 0), "flying over it");
        assert_eq!(stirred(4.0), (0, 0), "gliding under it");
        let (disturbances, wakes) = stirred(5.0);
        assert!(disturbances > 1 && wakes == 1, "ploughing through it");
    }

    #[test]
    fn a_wader_splashes_only_once_in_to_the_waist() {
        // Water at 5 m; a figure 1.8 m tall, walking down into it.
        let wader = |y: f32| BodySnapshot {
            footprint_radius: 0.2,
            underside: y - 0.9,
            top: y + 0.9,
            ..body(y, Vector3::new(1.5, -0.6, 0.0), true)
        };
        let mut ripples = Recorder::default();
        let mut coupler = WaveBodyCoupler::new(WaveCouplingConfig::default());
        coupler.update(&[wader(5.6)], &mut ripples, &Flat, DT);
        assert!(ripples.disturbances.is_empty(), "to the shins");
        coupler.update(&[wader(5.1)], &mut ripples, &Flat, DT);
        assert_eq!(coupler.drain_splash_events().len(), 1, "to the waist");
    }

    #[test]
    fn a_body_deep_under_water_leaves_the_surface_alone() {
        let mut ripples = Recorder::default();
        let mut coupler = WaveBodyCoupler::new(WaveCouplingConfig::default());
        let gliding = Vector3::new(3.0, 0.0, 0.0);
        let sinking = Vector3::new(3.0, -1.0, 0.0);
        coupler.update(&[body(2.0, gliding, true)], &mut ripples, &Flat, DT);
        coupler.update(&[body(1.9, sinking, true)], &mut ripples, &Flat, DT);
        assert!(ripples.disturbances.is_empty());
        assert!(coupler.wake_events.is_empty());
    }
}

/// Floats in the game's own water, stepped in its order.
#[cfg(all(test, feature = "water_scenarios"))]
mod floats_in_a_lake {
    use super::*;
    use crate::debug::DebugLines;
    use crate::physics::{
        ColliderDesc, PhysicsConfig, PhysicsWorld, RigidBodyDesc, SequentialStepper, Stepper,
    };
    use crate::water::buoyancy::BuoyancyForceProvider;
    use crate::water::WaterWorld;
    use crate::water_viewer::find;

    /// Where a 1 m pine cube goes over `seconds` in the middle of a still
    /// lake, let go `above` the line it floats at with a `push`: its place
    /// from there after each frame.
    fn float(fps: f32, above: f32, push: Vector3<f32>, seconds: f32) -> Vec<Vector3<f32>> {
        let (level, terrain) = find("lake_seiche").unwrap().terrain().unwrap();
        let mut water = WaterWorld::from_config(level.water.as_ref().unwrap(), &terrain);
        let line = Point3::new(0.0, water.query().level_at(Point3::origin()).unwrap(), 0.0);
        let mut config = PhysicsConfig::default();
        config.sleep.enabled = false;
        let mut world = PhysicsWorld::new(config);
        let body = world.create_body(
            RigidBodyDesc::dynamic()
                .position(line + Vector3::y() * above)
                .linear_velocity(push),
        );
        let half = Vector3::repeat(0.5);
        world.attach_collider(body, ColliderDesc::box_shape(half).density(500.0));
        world.wake_body(body);
        let mut coupler = WaveBodyCoupler::new(WaveCouplingConfig::default());
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let mut lines = DebugLines::default();
        let dt = 1.0 / fps;
        (0..(seconds * fps) as usize)
            .map(|_| {
                let query = water.query();
                let buoyancy = BuoyancyForceProvider::new(&query, vec![body]);
                stepper.step(&mut world, dt, &terrain, &[], &[&buoyancy], &mut lines);
                water.step(dt);
                let state = world.body(body).unwrap();
                let position = state.position();
                let snapshot = BodySnapshot {
                    id: 1,
                    position,
                    velocity: state.linear_velocity(),
                    footprint_radius: 0.7,
                    underside: position.y - 0.5,
                    top: position.y + 0.5,
                    mass: state.mass(),
                    is_self_propelled: false,
                };
                let mut stirred = Disturbances::default();
                coupler.update(&[snapshot], &mut stirred, &water.query(), dt);
                water.apply(&stirred);
                position - line
            })
            .collect()
    }

    #[test]
    fn a_float_let_go_over_its_line_bobs_past_it_and_settles_at_any_frame_rate() {
        for fps in [30.0, 60.0, 120.0] {
            let path = float(fps, 0.05, Vector3::zeros(), 4.0);
            let lowest = path.iter().map(|p| p.y).fold(0.0, f32::min);
            assert!((-0.02..-0.007).contains(&lowest), "{lowest} m at {fps} fps");
            let settled = &path[(2.0 * fps) as usize..];
            let off = settled.iter().map(|p| p.y.abs()).fold(0.0, f32::max);
            assert!(off < 0.005, "{off} m off its line at {fps} fps");
        }
    }

    #[test]
    fn a_float_pushed_along_glides() {
        let path = float(60.0, 0.0, Vector3::x(), 2.0);
        let gone = path.last().unwrap().x;
        assert!((1.0..1.8).contains(&gone), "{gone} m in 2 s");
    }
}
