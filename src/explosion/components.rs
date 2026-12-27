//! Explosion-related ECS components.

use nalgebra::Point3;
use specs::{Component, VecStorage};

use crate::physics::PhysicsImpulse;
use crate::terrain::BlastConfig;

/// How far a grenade's blast reaches, m, and the impulse it gives each square
/// metre facing it at its centre, N·s/m².
const GRENADE_REACH: f32 = 5.0;
const GRENADE_FORCE: f32 = 2250.0;

/// What a grenade's blast gives each square metre facing it `distance` m
/// from where it goes off, N·s/m²: how hard something struck that near is.
pub fn grenade_pressure(distance: f32) -> f32 {
    PhysicsImpulse::radial(Point3::origin(), GRENADE_REACH, GRENADE_FORCE).pressure_at(distance)
}

/// How fast a grenade's gas moves at its centre, m/s.
const GRENADE_GAS_SPEED: f32 = 100.0;

/// Component representing an explosion event.
///
/// When an explosion is created (e.g., from a grenade detonation),
/// the ExplosionSystem processes it to:
/// 1. Carve a crater in the terrain
/// 2. Apply knockback force to nearby entities
/// 3. Spawn particle effects
#[derive(Component, Debug)]
#[storage(VecStorage)]
pub struct Explosion {
    /// Center point of the explosion in world space.
    pub center: Point3<f32>,
    /// How this charge converts into removed terrain. The crater's size is not
    /// fixed here — it falls out of what the charge can afford to cut through,
    /// so the same grenade scoops sand and dents granite.
    pub blast: BlastConfig,
    /// Radius for knockback effect (can be larger than crater).
    pub blast_radius: f32,
    /// Knockback: the impulse each square metre a body shows the blast is
    /// given at its centre, N·s/m².
    pub force: f32,
    /// How fast the blast's gas moves at its centre, m/s, falling off as the
    /// knockback does: nothing light is thrown faster.
    pub gas_speed: f32,
    /// Whether this explosion has been processed.
    pub processed: bool,
}

impl Explosion {
    /// Create a new explosion at the given position with default parameters.
    pub fn new(center: Point3<f32>) -> Self {
        Self {
            center,
            blast: BlastConfig::default(),
            blast_radius: GRENADE_REACH,
            force: GRENADE_FORCE,
            gas_speed: GRENADE_GAS_SPEED,
            processed: false,
        }
    }

    /// The shove this explosion gives rigid bodies: outward from the centre
    /// with linear falloff to the knockback radius.
    pub fn physics_impulse(&self) -> PhysicsImpulse {
        PhysicsImpulse::radial(self.center, self.blast_radius, self.force)
            .with_gas_speed(self.gas_speed)
    }
}
