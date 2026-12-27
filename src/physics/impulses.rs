use nalgebra::{Point3, Vector3};

// === One-shot impulses (explosions, jump pads, etc.) ===

/// A one-shot impulse event applied to nearby bodies and then discarded.
#[derive(Debug, Clone, Copy)]
pub enum PhysicsImpulse {
    /// A blast wave expanding outward from a point with linear falloff. It
    /// pushes a body by the area the body shows it: a leaf and a boulder of
    /// one size are struck alike, and the leaf flies further for being
    /// lighter, though never faster than the blast's gas
    /// ([`PhysicsImpulse::borne_by`]).
    Radial {
        /// Center of the impulse in world space.
        center: Point3<f32>,
        /// Radius of effect in meters.
        radius: f32,
        /// Impulse per area struck (N·s/m², Pa·s) at the center, falling off
        /// linearly to zero at the radius.
        strength: f32,
        /// How fast the blast's gas moves at the center, m/s, falling off as
        /// the strength does: no body is blown faster. Unbounded unless set.
        gas_speed: f32,
    },
}

impl PhysicsImpulse {
    /// Create a radial impulse (e.g. explosion), its gas unbounded.
    pub fn radial(center: Point3<f32>, radius: f32, strength: f32) -> Self {
        Self::Radial {
            center,
            radius,
            strength,
            gas_speed: f32::INFINITY,
        }
    }

    /// This blast with its gas moving at `speed` at its centre, m/s.
    pub fn with_gas_speed(self, speed: f32) -> Self {
        match self {
            Self::Radial {
                center,
                radius,
                strength,
                ..
            } => Self::Radial {
                center,
                radius,
                strength,
                gas_speed: speed,
            },
        }
    }

    /// What a body of `mass` kg at `at` keeps of `struck`, the impulse the
    /// blast would give it if it stayed still.
    ///
    /// Over the blast's positive phase its wind drags the body
    /// quadratically towards the gas's speed `u`, so the body ends with
    /// `Δv = (J/m) / (1 + J/(m·u))`: a heavy body keeps nearly all of `J`,
    /// and a light one leaves at `u` at most. The impulse is scaled as a
    /// whole, so where it is applied keeps its line of action.
    pub fn borne_by(&self, struck: Vector3<f32>, mass: f32, at: Point3<f32>) -> Vector3<f32> {
        let Some(loading) = self.loading_at(at) else {
            return struck;
        };
        let speed = struck.magnitude() / mass;
        if !speed.is_finite() || loading.gas_speed <= 0.0 {
            return struck;
        }
        struck / (1.0 + speed / loading.gas_speed)
    }

    /// The impulse on a body at `body_pos` whose silhouette seen along a
    /// direction is `exposed(direction)`, m². `None` outside the area of
    /// effect.
    pub fn impulse_on(
        &self,
        body_pos: Point3<f32>,
        exposed: impl FnOnce(Vector3<f32>) -> f32,
    ) -> Option<Vector3<f32>> {
        let loading = self.loading_at(body_pos)?;
        Some(loading.per_area * exposed(loading.travel))
    }

    /// Where it goes off.
    pub fn centre(&self) -> Point3<f32> {
        match *self {
            Self::Radial { center, .. } => center,
        }
    }

    /// What it gives each square metre facing it `distance` m from its
    /// centre, N·s/m². Zero out of its reach.
    pub fn pressure_at(&self, distance: f32) -> f32 {
        match *self {
            Self::Radial {
                radius, strength, ..
            } => strength * (1.0 - distance / radius).max(0.0),
        }
    }

    /// How hard the blast strikes at `point`: what each square metre facing
    /// it is given. `None` outside the area of effect.
    pub fn loading_at(&self, point: Point3<f32>) -> Option<Loading> {
        match *self {
            Self::Radial {
                center,
                radius,
                strength,
                gas_speed,
            } => {
                if radius <= 0.0 || strength.abs() < 1e-6 {
                    return None;
                }
                let delta = point - center;
                let distance = delta.magnitude();
                if distance >= radius {
                    return None;
                }
                let (direction, falloff) = if distance < 1e-4 {
                    (Vector3::y(), 1.0)
                } else {
                    (delta / distance, 1.0 - (distance / radius))
                };
                Some(Loading {
                    travel: direction,
                    per_area: direction * strength * falloff,
                    gas_speed: gas_speed * falloff,
                })
            }
        }
    }
}

/// A blast's loading at a point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Loading {
    /// The way the wave travels there, unit length.
    pub travel: Vector3<f32>,
    /// The impulse it gives each square metre facing it, N·s/m².
    pub per_area: Vector3<f32>,
    /// How fast its gas moves there, m/s.
    pub gas_speed: f32,
}

/// Queue of one-shot impulse events consumed each physics step.
///
/// After draining, a snapshot of the drained impulses is kept in
/// `last_impulses` so that downstream systems (e.g. fracture) can
/// query what was applied this frame.
#[derive(Default)]
pub struct PhysicsImpulseQueue {
    events: Vec<PhysicsImpulse>,
    last_impulses: Vec<PhysicsImpulse>,
}

impl PhysicsImpulseQueue {
    pub fn push(&mut self, event: PhysicsImpulse) {
        self.events.push(event);
    }

    pub fn drain(&mut self) -> impl Iterator<Item = PhysicsImpulse> + '_ {
        self.last_impulses.clear();
        self.last_impulses.extend(self.events.iter().copied());
        self.events.drain(..)
    }

    /// Impulses that were applied during the most recent physics step.
    pub fn last_impulses(&self) -> &[PhysicsImpulse] {
        &self.last_impulses
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Point3, Vector3};

    use super::*;
    use crate::collision::ConvexShape;
    use crate::physics::{
        BulkShape, ColliderDesc, PhysicsWorld, RigidBodyDesc, RigidBodyHandle, Volume,
    };

    /// A blast 3 m along -x from the origin, reaching 6 m.
    fn blast() -> PhysicsImpulse {
        PhysicsImpulse::radial(Point3::new(-3.0, 0.0, 0.0), 6.0, 100.0)
    }

    fn body_of(world: &mut PhysicsWorld, colliders: Vec<ColliderDesc>) -> RigidBodyHandle {
        let body = world.create_body(RigidBodyDesc::dynamic());
        for collider in colliders {
            world.attach_collider(body, collider);
        }
        body
    }

    fn struck(colliders: Vec<ColliderDesc>) -> f32 {
        let mut world = PhysicsWorld::default();
        let body = body_of(&mut world, colliders);
        world.impulse_on(body, &blast()).unwrap().x
    }

    /// Two balls of a size are struck alike, whatever they weigh: the
    /// light one flies the faster.
    #[test]
    fn a_blast_strikes_by_size_not_weight() {
        let light = struck(vec![ColliderDesc::sphere(0.5).density(50.0)]);
        let heavy = struck(vec![ColliderDesc::sphere(0.5).density(2500.0)]);
        assert_eq!(light, heavy);
        let half_strength = 100.0 * 0.5;
        let exact = half_strength * std::f32::consts::PI * 0.25;
        assert!(
            (light - exact).abs() < 1e-3 * exact,
            "{light} against {exact}"
        );
    }

    /// A blast whose gas moves at 20 m/s at its centre.
    fn bounded_blast() -> PhysicsImpulse {
        PhysicsImpulse::radial(Point3::new(-3.0, 0.0, 0.0), 6.0, 2000.0).with_gas_speed(20.0)
    }

    /// The speed `collider`, as a body at `at`, leaves `blast` at.
    fn thrown(collider: ColliderDesc, at: Point3<f32>, blast: &PhysicsImpulse) -> f32 {
        let mut world = PhysicsWorld::default();
        let body = world.create_body(RigidBodyDesc::dynamic().position(at));
        world.attach_collider(body, collider);
        let mass = world.body(body).unwrap().mass();
        world.impulse_on(body, blast).unwrap().norm() / mass
    }

    /// A 50 g shard beside the charge, which the blast's impulse alone would
    /// throw at three times the gas's speed, leaves no faster than the gas.
    #[test]
    fn a_shard_is_not_thrown_faster_than_the_gas() {
        let at = Point3::new(-2.7, 0.0, 0.0);
        let shard = || ColliderDesc::box_shape(Vector3::new(0.002, 0.02, 0.02)).density(7812.5);
        let gas = 20.0 * (1.0 - 0.3 / 6.0);
        let unbounded = thrown(shard(), at, &bounded_blast().with_gas_speed(f32::INFINITY));
        assert!(
            unbounded > 3.0 * gas,
            "{unbounded} m/s: the bound is not tested"
        );
        let speed = thrown(shard(), at, &bounded_blast());
        assert!(speed <= gas, "{speed} m/s against the gas's {gas}");
    }

    /// A block the blast throws at a hundredth of the gas's speed takes
    /// what the blast gives it, `J/m`, within 1%.
    #[test]
    fn a_heavy_block_keeps_its_whole_impulse() {
        let at = Point3::new(0.0, 0.0, 0.0);
        let block = || ColliderDesc::box_shape(Vector3::repeat(0.5)).density(20_000.0);
        let unbounded = thrown(block(), at, &bounded_blast().with_gas_speed(f32::INFINITY));
        assert!(unbounded < 0.01 * 10.0, "{unbounded} m/s: not heavy enough");
        let speed = thrown(block(), at, &bounded_blast());
        assert!(
            (speed - unbounded).abs() < 0.01 * unbounded,
            "{speed} m/s against J/m {unbounded}"
        );
    }

    /// A plate facing the blast is struck by its face, and edge-on by its
    /// edge.
    #[test]
    fn a_plate_is_struck_by_the_side_it_shows() {
        let face_on = struck(vec![ColliderDesc::box_shape(Vector3::new(0.025, 0.5, 0.5))]);
        let edge_on = struck(vec![ColliderDesc::box_shape(Vector3::new(0.5, 0.5, 0.025))]);
        assert!(
            (face_on - 20.0 * edge_on).abs() < 1e-3 * face_on,
            "face on {face_on}, edge on {edge_on}"
        );
    }

    /// Two blocks side by side across the blast are struck twice as hard as
    /// one; one behind the other, the front one shields the back.
    #[test]
    fn a_body_in_parts_is_struck_by_its_silhouette() {
        let block = |x: f32, z: f32| {
            ColliderDesc::box_shape(Vector3::repeat(0.25))
                .offset_translation(Vector3::new(x, 0.0, z))
        };
        let one = struck(vec![block(0.0, 0.0)]);
        let abreast = struck(vec![block(0.0, -0.25), block(0.0, 0.25)]);
        let in_line = struck(vec![block(-0.25, 0.0), block(0.25, 0.0)]);
        assert!(
            (abreast - 2.0 * one).abs() < 1e-3 * one,
            "abreast {abreast}, one {one}"
        );
        assert!(
            (in_line - one).abs() < 1e-3 * one,
            "in line {in_line}, one {one}"
        );
    }

    /// A porous body catches its declared share of the blast on its
    /// silhouette; a solid one of the same shape catches all of it.
    #[test]
    fn a_porous_body_catches_its_share_of_a_blast() {
        let solid = struck(vec![ColliderDesc::sphere(0.5)]);
        let mut world = PhysicsWorld::default();
        let bush = world.create_body(RigidBodyDesc::dynamic());
        world.attach_collider(
            bush,
            ColliderDesc::sphere(0.3).bulk(
                BulkShape::displacing(vec![Volume::centred(ConvexShape::Sphere { radius: 0.5 })])
                    .porous(0.3),
            ),
        );
        let porous = world.impulse_on(bush, &blast()).unwrap().x;
        assert!(
            (porous - 0.3 * solid).abs() < 1e-3 * solid,
            "porous {porous}, solid {solid}"
        );
    }
}
