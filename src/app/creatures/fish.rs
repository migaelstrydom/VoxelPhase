//! Fish — a small reef fish that darts away from the player.
//!
//! A swimmer ([`Swimmer`]) with a skittish brain: it noses about the water
//! until something comes close, then bolts. It cannot be hurt and is not a
//! threat; it is there to make the water look lived in. Its colours are a
//! reef's, drawn from its position, so a shoal authored in one spot is not a
//! row of copies.

use std::f32::consts::PI;
use std::sync::{Arc, OnceLock};

use nalgebra::Vector3;
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::in_water::spawn_point_in_water;
use crate::app::spawnables::shared::textures::seed_from_ground;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::character::CharacterIntent;
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::creature::{Brain, Perception, Swimmer};
use crate::model::Model;
use crate::physics::{ColliderDesc, ConstraintKind, RigidBodyDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::{Material, MaterialId, SurfaceFinish};
use crate::sculpture::{Part, Sculpted, Sculpture, Slot};
use crate::shape::{Ellipsoid, Ovoid};
use crate::systems::PhysicsResource;

/// As dense as the water, so it neither sinks nor floats: buoyancy holds it
/// where it swims and its fins only have to move it.
const DENSITY: f32 = 1000.0;

/// Radius of the sphere it collides as, m: its body's depth, not its length,
/// so it can slip close past a rock.
const COLLIDER_RADIUS: f32 = 0.1;

/// Its one slot: every part in the one glossy material, each in its own
/// colour.
const SCALES: Slot = Slot(0);

/// A reef's colours: one fish's body, bands and fins.
struct Livery {
    /// What its look is catalogued as.
    name: &'static str,
    /// The body.
    body: Colour,
    /// The two bands across the body.
    band: Colour,
    /// The fins and the tail.
    fin: Colour,
}

/// The reef's liveries, one picked by each fish's position.
const LIVERIES: [Livery; 3] = [
    // Clownfish: orange, white bands, black-edged fins.
    Livery {
        name: "fish_clownfish",
        body: Colour::new(1.0, 0.42, 0.05, 1.0),
        band: Colour::new(0.97, 0.97, 0.95, 1.0),
        fin: Colour::new(0.95, 0.35, 0.04, 1.0),
    },
    // Yellow tang: yellow all over, a pale band.
    Livery {
        name: "fish_yellow_tang",
        body: Colour::new(1.0, 0.86, 0.08, 1.0),
        band: Colour::new(1.0, 0.95, 0.6, 1.0),
        fin: Colour::new(1.0, 0.78, 0.05, 1.0),
    },
    // Blue tang: royal blue, a yellow tail.
    Livery {
        name: "fish_blue_tang",
        body: Colour::new(0.08, 0.3, 0.95, 1.0),
        band: Colour::new(0.05, 0.08, 0.25, 1.0),
        fin: Colour::new(1.0, 0.82, 0.1, 1.0),
    },
];

/// Each livery's look, by its index in [`LIVERIES`], sculpted the first
/// time a fish wearing it is spawned.
static LOOKS: [OnceLock<Sculpted>; LIVERIES.len()] = [const { OnceLock::new() }; LIVERIES.len()];

/// A fish in `livery`, in its body's frame (+Z forward, +Y up, the
/// collider's centre at the origin): a deep, narrow body with two bands a
/// hair proud of it so they read as markings, a tail, a dorsal fin, two
/// pectoral fins, and white eyes with black pupils.
fn sculpture(livery: &Livery) -> Sculpture {
    let white = Colour::new(0.95, 0.95, 0.95, 1.0);
    let black = Colour::new(0.02, 0.02, 0.03, 1.0);
    let (body, band, fin) = (livery.body, livery.band, livery.fin);
    let parts = [
        (Ellipsoid::new((0.07, 0.11, 0.19), (0.0, 0.0, 0.0)), body),
        (
            Ellipsoid::new((0.073, 0.114, 0.035), (0.0, 0.0, 0.08)),
            band,
        ),
        (Ellipsoid::new((0.064, 0.1, 0.03), (0.0, 0.0, -0.07)), band),
        (Ellipsoid::new((0.012, 0.1, 0.07), (0.0, 0.0, -0.24)), fin),
        (Ellipsoid::new((0.01, 0.06, 0.09), (0.0, 0.1, -0.03)), fin),
        (
            Ellipsoid::new((0.05, 0.012, 0.04), (0.06, -0.04, 0.03))
                .yawed(-0.6)
                .rolled(-0.5),
            fin,
        ),
        (
            Ellipsoid::new((0.05, 0.012, 0.04), (-0.06, -0.04, 0.03))
                .yawed(0.6)
                .rolled(0.5),
            fin,
        ),
        (
            Ellipsoid::new((0.024, 0.024, 0.024), (0.05, 0.03, 0.12)),
            white,
        ),
        (
            Ellipsoid::new((0.024, 0.024, 0.024), (-0.05, 0.03, 0.12)),
            white,
        ),
        (
            Ellipsoid::new((0.013, 0.013, 0.013), (0.069, 0.032, 0.128)),
            black,
        ),
        (
            Ellipsoid::new((0.013, 0.013, 0.013), (-0.069, 0.032, 0.128)),
            black,
        ),
    ];
    let part = parts
        .into_iter()
        .fold(Part::new(), |part, (shape, colour)| {
            part.shape(Ovoid::new(shape, colour), SCALES)
        });
    Sculpture::new().part(part)
}

/// A fish. Position is `(x, z)`; it starts in the water over that point.
#[derive(Deserialize)]
pub struct FishDef {
    pub pos: (f32, f32),
    /// How close the player may come before it bolts, m.
    #[serde(default = "FishDef::default_flee_range")]
    pub flee_range: f32,
}

impl FishDef {
    pub fn default_flee_range() -> f32 {
        4.0
    }

    fn mass() -> f32 {
        (4.0 / 3.0) * PI * COLLIDER_RADIUS.powi(3) * DENSITY
    }

    /// Which of [`LIVERIES`] it wears.
    fn livery(&self) -> usize {
        seed_from_ground(self.pos, 7) as usize % LIVERIES.len()
    }

    /// Its look, every level, drawn in `material`.
    fn model(&self, material: MaterialId) -> Model {
        self.sculpted().model(&[material], Vector3::zeros())
    }

    /// Its livery sculpted, once a run.
    fn sculpted(&self) -> &'static Sculpted {
        let livery = self.livery();
        LOOKS[livery].get_or_init(|| sculpture(&LIVERIES[livery]).sculpt())
    }
}

impl Spawnable for FishDef {
    fn material_count(&self) -> usize {
        1
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        // Wet and glossy: a fish's scales are the shiniest thing in the water.
        let glossy = Material::coloured(Colour::WHITE).with_finish(SurfaceFinish::POLISHED);
        Ok(vec![ctx.materials.register(glossy)])
    }

    fn sculpt_looks(&self) {
        self.sculpted();
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let swimmer = Swimmer {
            mass: Self::mass(),
            yaw_inertia: 0.4 * Self::mass() * COLLIDER_RADIUS * COLLIDER_RADIUS,
            sprint_speed: 3.0,
            cruise_speed: 0.9,
            accel_time: 0.25,
            depth_share: 0.25,
            clearance: 0.2,
            beat_rate: 4.0,
            beat_swing: 0.25,
            beat_phase: self.pos.0 * 3.1 + self.pos.1 * 1.7,
        };
        let Some(start) =
            spawn_point_in_water(world, self.pos, swimmer.depth_share, swimmer.clearance)
        else {
            return Vec::new();
        };
        let model = Arc::new(self.model(materials[0]));

        let body_handle = {
            let mut physics = world.write_resource::<PhysicsResource>();
            let handle = physics
                .world
                .create_body(RigidBodyDesc::dynamic().position(start));
            physics.world.attach_collider(
                handle,
                ColliderDesc::sphere(COLLIDER_RADIUS)
                    .density(DENSITY)
                    .friction(0.3),
            );
            // Level in the water; its fins turn it about the vertical only.
            physics
                .world
                .create_constraint(ConstraintKind::KeepAttitude {
                    body: handle,
                    pitch: 0.0,
                    compliance: 0.0,
                    max_impulse: f32::INFINITY,
                });
            handle
        };

        vec![world
            .create_entity()
            .with(Position(start.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation::default())
            .with(RigidBodyComponent(body_handle))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .with(CharacterIntent::default())
            .with(Perception::ground_creature(10.0))
            .with(Brain::skittish(self.flee_range))
            .with(swimmer)
            .build()]
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`). One a livery.
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    LIVERIES
        .iter()
        .map(|livery| (livery.name, sculpture(livery)))
        .collect()
}
