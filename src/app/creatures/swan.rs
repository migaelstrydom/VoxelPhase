//! Swan — a pearl-white swan that glides on the open water, trailing
//! ribbons.
//!
//! A swimmer ([`Swimmer`]) like the fish and the turtle, the slowest and
//! calmest of them: it rides on the surface, its body half out of the
//! water, and only drifts away when someone wades right up to it. It
//! cannot be hurt and is no threat. `visual_bench swan` shows it.
//!
//! ```text
//!   body     a boat of white plumage, its tail swept up to a point
//!   neck     an S, a thin gilt collar at its foot
//!   head     a vermilion bill with a black knob at its root, dark eyes
//!   wings    raised in an arch over its back, the feathers' tips scalloped
//!            along their edge, as the plates of the unicorn's mane are
//!   ribbons  six streamers of lapis from the tip of its tail, arcing down
//!            to lie trailing on the water behind it
//! ```
//!
//! In about six thousand triangles: twice a fish's, as it is bigger, rides
//! in full view on the surface, and there are fewer of it.

use std::f32::consts::PI;
use std::sync::Arc;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::anatomy::add_bead_eye;
use super::in_water::spawn_point_in_water;
use super::look::Likeness;
use super::palette::{self, Paint, BESTIARY};
use super::sculpted::Exhibit;
use crate::animation::swim::{Stroke, SwimRig, Wave};
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::character::CharacterIntent;
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::creature::{Brain, Perception, Swimmer};
use crate::model::Transform;
use crate::physics::{ColliderDesc, ConstraintKind, RigidBodyDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::sculpture::{Mottle, Part, Sculpture, Slot};
use crate::shape::{Ellipsoid, Fin, FinPaint, FinRay, Ovoid, Scaled, Sweep, Warp};
use crate::systems::PhysicsResource;
use crate::utils::noise::scatter;

/// As dense as the water: buoyancy carries it and its feet only move it.
const DENSITY: f32 = 1000.0;

/// Radius of the sphere it collides as, m: the part of its body under the
/// water.
const COLLIDER_RADIUS: f32 = 0.22;

/// How high over its middle the water's surface lies as it swims, m: the
/// swimmer keeps its middle this far under, its collider a little deeper
/// than awash, and its body two fifths under the water.
const WATERLINE: f32 = 0.26;

/// Its slots, and the bestiary paint each is drawn in.
const PLUMAGE: Slot = Slot(0);
const BILL: Slot = Slot(1);
const EYE: Slot = Slot(2);
const RIBBON: Slot = Slot(3);
const GILT: Slot = Slot(4);
const PAINTS: [Paint; 5] = [
    Paint::Feather,
    Paint::Horn,
    Paint::Wet,
    Paint::Horn,
    Paint::Bronze,
];

/// Its look, sculpted once a run.
static LOOK: Likeness = Likeness::new(sculpture, &PAINTS);

/// Sides round its body and its neck.
const BODY_SIDES: u32 = 22;
const NECK_SIDES: u32 = 16;

/// White plumage, faintly warm (linear).
const WHITE: (f32, f32, f32) = (0.9, 0.87, 0.8);

/// The plumage's soft unevenness.
const PLUMAGE_MOTTLE: Mottle = Mottle {
    frequency: 9.0,
    value: 0.07,
    warmth: 0.05,
    seed: 81,
};

/// The ribbons' unevenness: a dyed silk's.
const RIBBON_MOTTLE: Mottle = Mottle {
    frequency: 6.0,
    value: 0.15,
    warmth: 0.08,
    seed: 82,
};

/// A point as three numbers.
fn v(x: f32, y: f32, z: f32) -> Vector3<f32> {
    Vector3::new(x, y, z)
}

/// A colour as three numbers (linear).
fn colour(c: (f32, f32, f32)) -> Colour {
    Colour::new(c.0, c.1, c.2, 1.0)
}

/// Its body: a round section swept from breast to tail and pressed flatter
/// than round, its breast full and its tail swept up to a point.
fn body() -> Scaled<Sweep> {
    let path = [
        (0.33, 0.29, 0.0002),
        (0.31, 0.29, 0.07),
        (0.24, 0.28, 0.15),
        (0.12, 0.27, 0.19),
        (-0.04, 0.28, 0.19),
        (-0.2, 0.31, 0.15),
        (-0.32, 0.37, 0.07),
        (-0.39, 0.42, 0.0002),
    ]
    .iter()
    .map(|&(z, y, r)| (v(0.0, y, z), r))
    .collect();
    let sweep = Sweep::through(path)
        .sides(BODY_SIDES)
        .rings(4)
        .colour(colour(WHITE));
    Scaled::new(sweep, v(0.0, 0.28, 0.0), v(1.0, 0.72, 1.0))
}

/// Its neck: an S rising from its breast, thinning to its head.
fn neck() -> Sweep {
    Sweep::through(vec![
        (v(0.0, 0.31, 0.19), 0.055),
        (v(0.0, 0.43, 0.26), 0.045),
        (v(0.0, 0.58, 0.27), 0.036),
        (v(0.0, 0.72, 0.22), 0.031),
        (v(0.0, 0.83, 0.21), 0.03),
        (v(0.0, 0.88, 0.245), 0.03),
    ])
    .sides(NECK_SIDES)
    .rings(5)
    .colour(colour(WHITE))
}

/// The gilt collar at the foot of its neck.
fn collar() -> Sweep {
    let (centre, radius) = (v(0.0, 0.41, 0.248), 0.05);
    let ring = (0..12)
        .map(|step| {
            let round = step as f32 / 12.0 * 2.0 * PI;
            // Square to the neck there, which leans forward.
            let tilt = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 0.5);
            let at = tilt * v(round.cos() * radius, 0.0, round.sin() * radius);
            (centre + at, 0.0055)
        })
        .collect();
    Sweep::closed(ring)
        .sides(6)
        .rings(2)
        .colour(Colour::new(1.0, 0.66, 0.22, 1.0))
}

/// The rays of the wing on `side` (+1 its right): feathers from the
/// shoulder, arched up over the back and swept to the tail.
fn wing_rays(side: f32) -> Vec<FinRay> {
    (0..14)
        .map(|ray| {
            let a = ray as f32 / 13.0;
            let root = v(side * 0.11, 0.35, 0.13 - 0.24 * a);
            let tip = v(
                side * (0.15 - 0.05 * a),
                0.56 + 0.04 * a - 0.16 * a * a,
                -0.02 - 0.38 * a,
            );
            FinRay::new(root, tip).bowed(v(side * 0.075, 0.06, 0.0))
        })
        .collect()
}

/// The wing on `side`: a thick web of plumage, its edge scalloped feather
/// by feather.
fn wing(side: f32) -> Fin {
    let paint = FinPaint {
        ray: (0.86, 0.82, 0.74),
        web: (0.9, 0.87, 0.8),
        edge: (0.96, 0.94, 0.9),
    };
    let seed = if side > 0.0 { 83 } else { 84 };
    Fin::on(wing_rays(side), paint, seed)
        .thick(0.01, 0.006)
        .edged(0.16, 0.02)
        .bellied(side * 0.03)
        .divided(2, 8)
}

/// One ribbon, `index` of six across the tail: two rays a ribbon's width
/// apart, from the tail's tip arcing down to lie on the water behind.
fn ribbon(index: usize) -> Fin {
    let key = index as u32;
    let across = (index as f32 + 0.3 * scatter(key, 86)) / 5.0 * 2.0 - 1.0;
    let root = v(0.012 * across, 0.4, -0.36);
    let reach = 0.56 + 0.12 * scatter(key, 87);
    let tip = v(0.3 * across, WATERLINE + 0.008, -0.36 - reach);
    let width = v(0.024, 0.0, 0.0);
    let bow = v(0.07 * across + 0.04 * scatter(key, 88), 0.09, 0.0);
    let rays = vec![
        FinRay::new(root - width * 0.6, tip - width).bowed(bow),
        FinRay::new(root + width * 0.6, tip + width).bowed(bow),
    ];
    let paint = FinPaint {
        ray: (0.05, 0.11, 0.42),
        web: (0.06, 0.13, 0.48),
        edge: (0.14, 0.26, 0.62),
    };
    Fin::on(rays, paint, 85 + index as u32)
        .thick(0.0012, 0.001)
        .edged(0.0, 0.0)
        .divided(1, 16)
}

/// Its head, bill and eyes, added to `part`.
fn head(part: Part) -> Part {
    let head = Ovoid::new(
        Ellipsoid::new((0.034, 0.038, 0.062), (0.0, 0.884, 0.255)).pitched(0.25),
        colour(WHITE),
    )
    .segments(20);
    let bill = Ovoid::new(
        Ellipsoid::new((0.02, 0.016, 0.052), (0.0, 0.864, 0.318)).pitched(0.45),
        Colour::new(0.78, 0.2, 0.06, 1.0),
    )
    .segments(14)
    .warped(Warp::Taper {
        along: v(0.0, -0.42, 0.9).normalize(),
        tip: 0.35,
    });
    let knob = Ovoid::new(
        Ellipsoid::new((0.012, 0.014, 0.017), (0.0, 0.884, 0.303)),
        Colour::new(0.02, 0.02, 0.025, 1.0),
    )
    .segments(10);
    let part = part
        .shape(head, PLUMAGE)
        .shape(bill, BILL)
        .shape(knob, BILL);
    [1.0_f32, -1.0].into_iter().fold(part, |part, side| {
        let at = Isometry3::from_parts(
            Translation3::new(side * 0.029, 0.893, 0.268),
            UnitQuaternion::face_towards(&v(side, 0.1, 0.35).normalize(), &Vector3::y()),
        );
        add_bead_eye(part, 0.0075, (0.12, 0.06, 0.03), at, EYE)
    })
}

/// The swan, in its body's frame: +Z forward, +Y up, the collider's centre
/// at the origin, the water's surface at [`WATERLINE`].
fn sculpture() -> Sculpture {
    let mut part = head(
        Part::new()
            .shape(body(), PLUMAGE)
            .shape(neck(), PLUMAGE)
            .shape(collar(), GILT),
    )
    .shape(wing(1.0), PLUMAGE)
    .shape(wing(-1.0), PLUMAGE);
    for index in 0..6 {
        part = part.shape(ribbon(index), RIBBON);
    }
    let part = part
        .tint(PLUMAGE, PLUMAGE_MOTTLE)
        .tint(RIBBON, RIBBON_MOTTLE);
    Sculpture::new().part(part)
}

/// Its stroke: nothing of it moves but its ribbons, a slow wave running
/// down them as its feet paddle under the water.
fn stroke() -> Stroke {
    Stroke {
        waves: vec![Wave {
            start: -0.37,
            ramp: 0.45,
            wavelength: 0.55,
            sway: (0.04, 0.09),
        }],
        flap: None,
    }
}

/// A swan. Position is `(x, z)`; it starts on the water over that point.
#[derive(Deserialize)]
pub struct SwanDef {
    pub pos: (f32, f32),
    /// How close the player may come before it drifts away, m.
    #[serde(default = "SwanDef::default_flee_range")]
    pub flee_range: f32,
}

impl SwanDef {
    /// How high over its origin the water's surface lies as it swims, m.
    pub const WATERLINE: f32 = WATERLINE;

    pub fn default_flee_range() -> f32 {
        2.5
    }

    fn mass() -> f32 {
        (4.0 / 3.0) * PI * COLLIDER_RADIUS.powi(3) * DENSITY
    }

    /// Its rig, its look at its finest in the level's bestiary materials.
    fn rig(bestiary: &[MaterialId]) -> SwimRig {
        SwimRig::new(LOOK.model(bestiary), Arc::new(stroke()))
    }

    /// Its rig in the palette's own slots: for tools that draw its stroke.
    pub fn swim_rig() -> SwimRig {
        let palette: Vec<MaterialId> = Paint::ALL.iter().map(|paint| paint.id()).collect();
        Self::rig(&palette)
    }

    /// It set out for a tool to draw, its origin [`WATERLINE`] under the
    /// water's surface.
    pub fn exhibits() -> Vec<Exhibit> {
        vec![Exhibit {
            name: "gliding",
            model: LOOK.exhibited(),
            poses: vec![Transform::default()],
            shaped: Vec::new(),
            lift: 0.0,
            reach: 1.3,
        }]
    }
}

impl Spawnable for SwanDef {
    fn material_count(&self) -> usize {
        Paint::ALL.len()
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(ctx.palette(BESTIARY, palette::materials))
    }

    fn sculpt_looks(&self) {
        LOOK.sculpted();
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let swimmer = Swimmer {
            mass: Self::mass(),
            yaw_inertia: 0.4 * Self::mass() * COLLIDER_RADIUS * COLLIDER_RADIUS,
            sprint_speed: 1.1,
            cruise_speed: 0.35,
            accel_time: 1.5,
            depth_share: 0.0,
            clearance: WATERLINE,
            beat_rate: 0.8,
            beat_swing: 0.04,
            beat_phase: self.pos.0 * 1.3 + self.pos.1 * 0.7,
        };
        let Some(start) =
            spawn_point_in_water(world, self.pos, swimmer.depth_share, swimmer.clearance)
        else {
            return Vec::new();
        };
        let rig = Self::rig(materials);

        let body_handle = {
            let mut physics = world.write_resource::<PhysicsResource>();
            let handle = physics
                .world
                .create_body(RigidBodyDesc::dynamic().position(start));
            physics.world.attach_collider(
                handle,
                ColliderDesc::sphere(COLLIDER_RADIUS)
                    .density(DENSITY)
                    .friction(0.5),
            );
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
            .with(ModelInstance::new(rig.model().clone()))
            .with(rig)
            .with(Renderable)
            .with(CharacterIntent::default())
            .with(Perception::ground_creature(8.0))
            .with(Brain::skittish(self.flee_range))
            .with(swimmer)
            .build()]
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![("swan", sculpture())]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Most triangles it may have at its finest: decorative, but bigger and fewer than a fish.
    const MOST_TRIANGLES: usize = 6500;

    #[test]
    fn it_is_whole_and_cheap_and_its_ribbons_lie_on_the_water() {
        let sculpted = sculpture().sculpt();
        let triangles: usize = sculpted
            .meshes_at(0)
            .map(|(_, _, mesh)| mesh.indices.len() / 3)
            .sum();
        assert!(triangles > 1000, "it is next to nothing");
        assert!(triangles <= MOST_TRIANGLES, "it is {triangles} triangles");
        let mut lowest_ribbon = f32::MAX;
        for (_, slot, mesh) in sculpted.meshes_at(0) {
            for vertex in &mesh.vertices {
                assert!(
                    vertex.pos.norm() < 1.3,
                    "{slot:?} reaches {} m",
                    vertex.pos.norm()
                );
                if slot == RIBBON {
                    lowest_ribbon = lowest_ribbon.min(vertex.pos.y);
                }
            }
        }
        assert!(
            (lowest_ribbon - WATERLINE).abs() < 0.015,
            "its ribbons end {lowest_ribbon} m up, the water is at {WATERLINE} m"
        );
    }
}
