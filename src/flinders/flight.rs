//! A flinder's flight: gravity, the air's drag, spin, and a ray along each
//! frame's motion, until it strikes something or its time runs out.

use nalgebra::{Point3, UnitQuaternion, Vector3};

use crate::sensing::{ProbeHit, ProbeTarget};

/// How flinders fly.
#[derive(Debug, Clone, Copy)]
pub struct FlightRules {
    /// Downward acceleration, m/s².
    pub gravity: f32,
    /// Seconds a piece may fly before it is removed, ended or not.
    pub lifetime: f32,
    /// How far below the terrain's lowest point a piece is given up on, m.
    pub floor_margin: f32,
    /// The least upward share of the ground's normal for the piece to end
    /// on it. Steeper ground is a wall or a ceiling, which the piece glances
    /// off and goes on falling.
    pub ground_normal_y: f32,
    /// Frames running a piece may glance off walls before it ends where it
    /// is: wedged in a notch, it would otherwise hang there until its time
    /// ran out.
    pub max_glances: u32,
    /// The share of its speed into the ground a bouncing piece leaves it
    /// with, and the share of its speed along it that it keeps.
    pub bounce: f32,
    pub bounce_slide: f32,
}

impl Default for FlightRules {
    fn default() -> Self {
        Self {
            gravity: 9.81,
            lifetime: 4.0,
            floor_margin: 4.0,
            ground_normal_y: 0.4,
            max_glances: 6,
            bounce: 0.45,
            bounce_slide: 0.7,
        }
    }
}

/// A tumbling fragment's drag coefficient over its mean silhouette: an
/// irregular chip or shard turning over as it flies.
const TUMBLING_DRAG: f32 = 1.0;

/// What a flight flies through and can strike.
pub struct Surroundings<'a> {
    /// The ground: terrain, which a piece glances off where it is steep and
    /// ends on where it faces up.
    pub ground: &'a dyn ProbeTarget,
    /// Bodies, still or moving: any a piece meets ends its flight.
    pub bodies: &'a dyn ProbeTarget,
    /// The air's density, kg/m³.
    pub air_density: f32,
    /// The height below which nothing is left to strike. `None` for no
    /// floor: the piece flies until its time is out.
    pub floor_y: Option<f32>,
}

/// Where a piece is and how it moves.
#[derive(Debug, Clone)]
pub struct Flight {
    /// Its centroid, in the world.
    pub position: Point3<f32>,
    pub orientation: UnitQuaternion<f32>,
    /// m/s.
    pub velocity: Vector3<f32>,
    /// Angular velocity in world axes, rad/s.
    pub spin: Vector3<f32>,
    /// Seconds since it broke off.
    pub age: f32,
    /// Half its drag area over its mass, `½·Cd·A/m`, m²/kg: times the air's
    /// density and its speed squared, its deceleration. Zero flies as in a
    /// vacuum.
    drag: f32,
    /// Frames running it has glanced off a wall or a ceiling.
    glances: u32,
    /// How many more times it bounces off ground it could end on.
    bounces: u32,
    /// Its mesh's extreme points in its own frame, one per direction of a
    /// 26-direction hull: enough to tell how far it reaches along any
    /// direction without walking every vertex.
    support: Vec<Vector3<f32>>,
}

/// Where a piece struck, and what.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Landing {
    pub point: Point3<f32>,
    /// The outward normal of what it struck.
    pub normal: Vector3<f32>,
    /// Whether it struck the ground rather than a body.
    pub ground: bool,
}

impl Landing {
    fn on(hit: &ProbeHit, ground: bool) -> Self {
        Self {
            point: hit.point,
            normal: hit.normal,
            ground,
        }
    }
}

/// What a step of flight came to.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Outcome {
    Flying,
    /// It struck ground or a body: where, and the face it met there.
    Struck(Landing),
    /// Out of time, or fallen past the floor.
    Expired,
}

impl Flight {
    /// A piece whose mesh, around its centroid at `position`, has `vertices`,
    /// flying as in a vacuum until given a drag ([`Self::with_drag`]).
    pub fn new(
        position: Point3<f32>,
        velocity: Vector3<f32>,
        spin: Vector3<f32>,
        vertices: impl IntoIterator<Item = Vector3<f32>>,
    ) -> Self {
        Self {
            position,
            orientation: UnitQuaternion::identity(),
            velocity,
            spin,
            age: 0.0,
            drag: 0.0,
            glances: 0,
            bounces: 0,
            support: support_points(vertices),
        }
    }

    /// This flight for a piece of `mass` kg whose surface is `surface` m²:
    /// tumbling, it shows the air a quarter of its surface on average
    /// (Cauchy's formula for a convex body).
    pub fn with_drag(mut self, surface: f32, mass: f32) -> Self {
        self.drag = if mass > 0.0 {
            0.5 * TUMBLING_DRAG * 0.25 * surface / mass
        } else {
            0.0
        };
        self
    }

    /// This flight, bouncing `times` off the ground before it ends on it.
    pub fn bouncing(mut self, times: u32) -> Self {
        self.bounces = times;
        self
    }

    /// How far the piece reaches from its centroid along unit `direction`.
    fn reach(&self, direction: Vector3<f32>) -> f32 {
        self.support
            .iter()
            .map(|p| (self.orientation * p).dot(&direction))
            .fold(0.0, f32::max)
    }

    /// Move `dt` seconds on. It ends where the point of it leading along the
    /// frame's motion would meet a body, or ground facing up. A wall or a
    /// ceiling of the ground takes the part of its velocity going into it,
    /// and it falls on.
    pub fn step(&mut self, dt: f32, rules: &FlightRules, around: &Surroundings) -> Outcome {
        self.velocity.y -= rules.gravity * dt;
        // Quadratic drag along the velocity, solved exactly over the step:
        // stable however fast the piece flies.
        let slowing = around.air_density * self.drag * self.velocity.norm() * dt;
        self.velocity /= 1.0 + slowing;
        let delta = self.velocity * dt;
        let distance = delta.norm();
        if distance > f32::EPSILON {
            let direction = delta / distance;
            let length = distance + self.reach(direction);
            let ground = around.ground.raycast(self.position, direction, length);
            let body = around.bodies.raycast(self.position, direction, length);
            if let Some(body) = body.filter(|b| ground.as_ref().is_none_or(|g| b.t <= g.t)) {
                return Outcome::Struck(Landing::on(&body, false));
            }
            if let Some(hit) = ground {
                if self.bounces > 0 && hit.normal.y >= rules.ground_normal_y {
                    self.bounces -= 1;
                    let into = hit.normal * self.velocity.dot(&hit.normal).min(0.0);
                    let along = self.velocity - into;
                    self.velocity = along * rules.bounce_slide - into * rules.bounce;
                    return self.age_by(dt, rules, around.floor_y);
                }
                self.glances += 1;
                if hit.normal.y >= rules.ground_normal_y || self.glances > rules.max_glances {
                    return Outcome::Struck(Landing::on(&hit, true));
                }
                self.velocity -= hit.normal * self.velocity.dot(&hit.normal).min(0.0);
                return self.age_by(dt, rules, around.floor_y);
            }
        }
        self.glances = 0;
        self.position += delta;
        self.orientation = UnitQuaternion::from_scaled_axis(self.spin * dt) * self.orientation;
        self.age_by(dt, rules, around.floor_y)
    }

    fn age_by(&mut self, dt: f32, rules: &FlightRules, floor_y: Option<f32>) -> Outcome {
        self.age += dt;
        let fallen = floor_y.is_some_and(|floor| self.position.y < floor);
        if self.age > rules.lifetime || fallen {
            Outcome::Expired
        } else {
            Outcome::Flying
        }
    }
}

/// The area of a mesh's surface, m²: `vertices` indexed in triangles by
/// `indices`.
pub fn surface_area(vertices: &[Vector3<f32>], indices: &[u32]) -> f32 {
    indices
        .chunks_exact(3)
        .map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| vertices[i as usize]);
            0.5 * (b - a).cross(&(c - a)).norm()
        })
        .sum()
}

/// The extreme vertex along each of 26 directions: the faces, edges and
/// corners of a cube.
fn support_points(vertices: impl IntoIterator<Item = Vector3<f32>>) -> Vec<Vector3<f32>> {
    let directions: Vec<Vector3<f32>> = (0..27)
        .filter(|&k| k != 13)
        .map(|k| {
            Vector3::new(
                (k / 9) as f32 - 1.0,
                ((k / 3) % 3) as f32 - 1.0,
                (k % 3) as f32 - 1.0,
            )
        })
        .collect();
    let mut best: Vec<Option<(f32, Vector3<f32>)>> = vec![None; directions.len()];
    for v in vertices {
        for (slot, d) in best.iter_mut().zip(&directions) {
            let along = v.dot(d);
            if slot.is_none_or(|(b, _)| along > b) {
                *slot = Some((along, v));
            }
        }
    }
    let mut points: Vec<Vector3<f32>> = best.into_iter().flatten().map(|(_, v)| v).collect();
    points.sort_by(|a, b| a.as_slice().partial_cmp(b.as_slice()).unwrap());
    points.dedup();
    points
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sensing::ProbeHit;

    /// Flat ground at a height, infinite.
    struct Floor(f32);

    impl ProbeTarget for Floor {
        fn raycast(
            &self,
            origin: Point3<f32>,
            direction: Vector3<f32>,
            length: f32,
        ) -> Option<ProbeHit> {
            if direction.y >= 0.0 || origin.y < self.0 {
                return None;
            }
            let t = (origin.y - self.0) / -direction.y;
            (t <= length).then(|| ProbeHit {
                t: t / length,
                point: origin + direction * t,
                normal: Vector3::y(),
            })
        }
    }

    /// A cube of half-side `h`, as the corners of a mesh.
    fn cube(h: f32) -> Vec<Vector3<f32>> {
        (0..8)
            .map(|k| {
                Vector3::new(
                    if k & 1 == 0 { -h } else { h },
                    if k & 2 == 0 { -h } else { h },
                    if k & 4 == 0 { -h } else { h },
                )
            })
            .collect()
    }

    /// Nothing at all: no body is struck.
    struct Nothing;

    impl ProbeTarget for Nothing {
        fn raycast(&self, _: Point3<f32>, _: Vector3<f32>, _: f32) -> Option<ProbeHit> {
            None
        }
    }

    /// `ground` with no bodies and no air, and a floor far below.
    fn around(ground: &dyn ProbeTarget) -> Surroundings<'_> {
        Surroundings {
            ground,
            bodies: &Nothing,
            air_density: 0.0,
            floor_y: Some(-100.0),
        }
    }

    fn fly(flight: &mut Flight, ground: &Floor) -> (Outcome, usize) {
        let rules = FlightRules::default();
        for frame in 1..1000 {
            let outcome = flight.step(1.0 / 60.0, &rules, &around(ground));
            if outcome != Outcome::Flying {
                return (outcome, frame);
            }
        }
        panic!("still flying after 1000 frames");
    }

    /// Dropped from 4.5 m with its underside half a metre below its centre,
    /// it lands when the underside meets the floor: after falling 4 m, about
    /// 0.9 s.
    #[test]
    fn a_piece_lands_when_its_underside_reaches_the_ground() {
        let mut flight = Flight::new(
            Point3::new(0.0, 4.5, 0.0),
            Vector3::zeros(),
            Vector3::zeros(),
            cube(0.5),
        );
        let (outcome, frame) = fly(&mut flight, &Floor(0.0));
        assert!(
            matches!(outcome, Outcome::Struck(l) if l.point.y == 0.0),
            "{outcome:?}"
        );
        let seconds = frame as f32 / 60.0;
        assert!(
            (seconds - (2.0 * 4.0 / 9.81f32).sqrt()).abs() < 0.05,
            "{seconds} s"
        );
    }

    /// Thrown down fast enough to cross the floor between two frames, it
    /// still lands on it.
    #[test]
    fn a_fast_piece_does_not_pass_through_the_ground() {
        let mut flight = Flight::new(
            Point3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, -300.0, 0.0),
            Vector3::zeros(),
            cube(0.1),
        );
        let (outcome, frame) = fly(&mut flight, &Floor(0.0));
        assert!(matches!(outcome, Outcome::Struck(_)));
        assert_eq!(frame, 1);
    }

    /// A bouncing piece comes up off the ground as often as it was given, a
    /// little lower each time, and then lands.
    #[test]
    fn a_bouncing_piece_lands_after_its_bounces() {
        let mut flight = Flight::new(
            Point3::new(0.0, 2.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::zeros(),
            cube(0.05),
        )
        .bouncing(2);
        let (rules, floor) = (FlightRules::default(), Floor(0.0));
        let (mut rises, mut falling) = (Vec::new(), true);
        loop {
            let outcome = flight.step(1.0 / 60.0, &rules, &around(&floor));
            if falling && flight.velocity.y > 0.0 {
                rises.push(flight.velocity.y);
            }
            falling = flight.velocity.y <= 0.0;
            match outcome {
                Outcome::Flying => {}
                Outcome::Struck(landing) => break assert!(landing.ground),
                Outcome::Expired => panic!("it never landed"),
            }
        }
        assert_eq!(rises.len(), 2, "it rose at {rises:?}");
        assert!(rises[1] < rises[0]);
    }

    /// With nothing below it, it is given up on once its time is out.
    #[test]
    fn a_piece_with_nothing_below_expires() {
        let mut flight = Flight::new(
            Point3::new(0.0, 1.0, 0.0),
            Vector3::zeros(),
            Vector3::zeros(),
            cube(0.1),
        );
        let (outcome, frame) = fly(&mut flight, &Floor(-1.0e6));
        assert_eq!(outcome, Outcome::Expired);
        let seconds = frame as f32 / 60.0;
        assert!(
            (seconds - FlightRules::default().lifetime).abs() < 0.05,
            "{seconds} s"
        );
    }

    /// Flat ground at a height, and a ceiling over all of it at another.
    struct Ceiling {
        floor: f32,
        ceiling: f32,
    }

    impl ProbeTarget for Ceiling {
        fn raycast(
            &self,
            origin: Point3<f32>,
            direction: Vector3<f32>,
            length: f32,
        ) -> Option<ProbeHit> {
            if direction.y > 0.0 {
                let t = (self.ceiling - origin.y) / direction.y;
                return (t <= length).then(|| ProbeHit {
                    t: t / length,
                    point: origin + direction * t,
                    normal: -Vector3::y(),
                });
            }
            Floor(self.floor).raycast(origin, direction, length)
        }
    }

    /// Thrown up against a ceiling just over it, it glances off and lands on
    /// the floor below rather than crumbling against the ceiling.
    #[test]
    fn a_piece_thrown_into_a_ceiling_falls_to_the_floor() {
        let mut flight = Flight::new(
            Point3::new(0.0, 2.0, 0.0),
            Vector3::new(1.0, 3.0, 0.0),
            Vector3::zeros(),
            cube(0.25),
        );
        let ground = Ceiling {
            floor: 0.0,
            ceiling: 2.3,
        };
        let rules = FlightRules::default();
        let mut outcome = Outcome::Flying;
        for _ in 0..1000 {
            outcome = flight.step(1.0 / 60.0, &rules, &around(&ground));
            if outcome != Outcome::Flying {
                break;
            }
        }
        assert!(
            matches!(outcome, Outcome::Struck(l) if l.point.y == 0.0),
            "{outcome:?}"
        );
        assert!(flight.position.x > 0.0, "it kept its sideways motion");
    }

    /// A plane of bodies standing at `x`, facing back along -x.
    struct Wall(f32);

    impl ProbeTarget for Wall {
        fn raycast(
            &self,
            origin: Point3<f32>,
            direction: Vector3<f32>,
            length: f32,
        ) -> Option<ProbeHit> {
            if direction.x <= 0.0 || origin.x > self.0 {
                return None;
            }
            let t = (self.0 - origin.x) / direction.x;
            (t <= length).then(|| ProbeHit {
                t: t / length,
                point: origin + direction * t,
                normal: -Vector3::x(),
            })
        }
    }

    /// A body ends a flight wherever it is met, upright as a wall or not: it
    /// is not glanced off as steep ground is.
    #[test]
    fn a_piece_ends_on_the_body_it_meets() {
        let mut flight = Flight::new(
            Point3::new(0.0, 2.0, 0.0),
            Vector3::new(6.0, 0.0, 0.0),
            Vector3::zeros(),
            cube(0.05),
        );
        let surroundings = Surroundings {
            bodies: &Wall(1.0),
            ..around(&Floor(0.0))
        };
        let rules = FlightRules::default();
        let mut outcome = Outcome::Flying;
        for _ in 0..1000 {
            outcome = flight.step(1.0 / 60.0, &rules, &surroundings);
            if outcome != Outcome::Flying {
                break;
            }
        }
        assert!(
            matches!(outcome, Outcome::Struck(l) if (l.point.x - 1.0).abs() < 1e-4 && l.point.y > 1.5),
            "{outcome:?}"
        );
    }

    /// In air, a chip falls no faster than where its drag balances its
    /// weight, `√(g / (ρ·½·Cd·A/m))`; in a vacuum it keeps gaining.
    #[test]
    fn the_air_holds_a_falling_chip_to_its_terminal_speed() {
        let (surface, mass) = (6.0 * 0.02 * 0.02, 0.02);
        let rules = FlightRules {
            lifetime: 100.0,
            ..FlightRules::default()
        };
        let speed_after = |air_density: f32| {
            let mut flight = Flight::new(
                Point3::origin(),
                Vector3::zeros(),
                Vector3::zeros(),
                cube(0.01),
            )
            .with_drag(surface, mass);
            let surroundings = Surroundings {
                air_density,
                floor_y: None,
                ..around(&Nothing)
            };
            for _ in 0..600 {
                assert_eq!(
                    flight.step(1.0 / 60.0, &rules, &surroundings),
                    Outcome::Flying
                );
            }
            flight.velocity.norm()
        };
        let terminal = (9.81 / (1.2 * 0.5 * TUMBLING_DRAG * 0.25 * surface / mass)).sqrt();
        let in_air = speed_after(1.2);
        assert!(
            (in_air - terminal).abs() < 0.01 * terminal,
            "{in_air} m/s against {terminal}"
        );
        assert!(speed_after(0.0) > 90.0, "a vacuum slowed it");
    }

    /// A slab turned on edge reaches further down than one lying flat, so it
    /// lands sooner.
    #[test]
    fn how_far_a_piece_reaches_turns_with_it() {
        let slab: Vec<Vector3<f32>> = cube(1.0)
            .into_iter()
            .map(|v| Vector3::new(v.x * 2.0, v.y * 0.25, v.z))
            .collect();
        let mut flight = Flight::new(Point3::origin(), Vector3::zeros(), Vector3::zeros(), slab);
        let down = -Vector3::y();
        assert!((flight.reach(down) - 0.25).abs() < 1e-5);
        flight.orientation =
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f32::consts::FRAC_PI_2);
        assert!((flight.reach(down) - 2.0).abs() < 1e-5);
    }
}
