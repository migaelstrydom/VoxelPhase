//! Shieldback — a low pearl shield that glides over the floor of the
//! shallows, cobalt streamers fanned out behind it.
//!
//! A swimmer ([`Swimmer`]) like the fish and the turtle, but one
//! that keeps to the bottom (`depth_share` 1): seen through clear water,
//! it drifts over the sand and slips away from whoever wades close. It
//! cannot be hurt and is no threat. `visual_bench shieldback` shows it.
//!
//! ```text
//!   shield     clay: a broad horseshoe of a shell, low, its front a
//!              crescent, its back notched between two swept-back horns;
//!              a keel down its middle, growth rings round its crown,
//!              warm pearl studded in even rows of lapis
//!   spines     a fringe of long lapis spines along its front edge
//!   eyes       two small dark eyes on its front rim
//!   streamers  two cobalt streamers from each horn, fanned out sideways
//!              and back, low over the floor: each a chain that trails
//!              behind it as it swims and turns, a ripple running down
//!              it (`animation::swim`)
//! ```
//!
//! Seen from above, as it mostly is, its outline is what says what it
//! is: a horseshoe with horns, never a round dome trailing strands.

use std::f32::consts::PI;
use std::sync::Arc;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::anatomy::add_bead_eye;
use super::in_water::spawn_point_in_water;
use super::look::{Likeness, Painted};
use super::palette::{self, Paint, BESTIARY};
use super::sculpted::Exhibit;
use crate::animation::swim::{Stroke, SwimRig, TrailLine};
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
use crate::sculpture::{Mottle, Part, Sculpture, Slot, Spot, Tint};
use crate::shape::{Clay, Ellipsoid, Fin, FinPaint, FinRay, Lump, Ovoid, Relief, Sweep};
use crate::systems::PhysicsResource;
use crate::terrain::GroundSpot;

/// As dense as the water: its fins hold it at the bottom, not its weight.
const DENSITY: f32 = 1000.0;

/// How many times larger it is drawn than it is sculpted. Every length
/// below is as sculpted, but for those of its body (its collider, how high
/// it glides), which are as it is in the world.
const SIZE: f32 = 2.0;

/// Radius of the sphere it collides as, m: its shield's middle.
const COLLIDER_RADIUS: f32 = 0.08 * SIZE;

/// How far over the floor its middle glides, m: its collider and a little
/// more, so the shield's rim skims a hand's breadth over the sand.
const CLEARANCE: f32 = 0.1 * SIZE;

/// Fastest it turns, rad/s: a broad shield comes about slowly, and sweeps
/// round in an arc as it does.
const TURN_RATE: f32 = 0.45;

/// Seconds it holds a heading as it wanders, and the most it turns then,
/// radians: it drifts on a long while and bends its way only a little.
const WANDER_INTERVAL: f32 = 8.0;
const WANDER_TURN: f32 = 0.6;

/// The height of the shield's underside under its middle, m.
const UNDERSIDE: f32 = -0.05;

/// Its slots, and the bestiary paint each is drawn in: its studs share
/// its spines' horn.
const SHIELD: Slot = Slot(0);
const SPINE: Slot = Slot(1);
const EYE: Slot = Slot(2);
const STREAMER: Slot = Slot(3);
const PAINTS: [Paint; 4] = [Paint::Shell, Paint::Horn, Paint::Wet, Paint::Horn];

/// Segments round a stud: it is a centimetre and a half across.
const STUD_SEGMENTS: u32 = 5;

/// Its streamers, and the links each trails as.
const STREAMERS: usize = 4;
const STREAMER_LINKS: usize = 12;

/// Its look, sculpted once a run.
static LOOK: Likeness = Likeness::new(sculpture, &PAINTS);

/// Side of the grid its shield is skinned from, m.
const SHIELD_GRAIN: f32 = 0.018;

/// Warm pearl, the shell's ground (linear): the turtle's family.
const PEARL: (f32, f32, f32) = (0.86, 0.81, 0.72);

/// How far back its horns reach, m along it.
const BACK_EDGE: f32 = -0.25;

/// Where each horn's tip lies on its right side (the left mirrors it).
const HORN_TIP: (f32, f32, f32) = (0.25, UNDERSIDE + 0.008, BACK_EDGE);

/// Lapis, its studs and its spines (linear).
const LAPIS: (f32, f32, f32) = (0.05, 0.08, 0.24);

/// From one stud to the next across its shield, m.
const STUD_PITCH: f32 = 0.06;

/// The shell's unevenness.
const SHIELD_MOTTLE: Mottle = Mottle {
    frequency: 7.0,
    value: 0.08,
    warmth: 0.04,
    seed: 101,
};

/// The streamers' unevenness: a dyed silk's.
const STREAMER_MOTTLE: Mottle = Mottle {
    frequency: 6.0,
    value: 0.12,
    warmth: 0.05,
    seed: 102,
};

/// A point as three numbers.
fn v(x: f32, y: f32, z: f32) -> Vector3<f32> {
    Vector3::new(x, y, z)
}

/// Its shield in clay: a broad horseshoe, wider than it is long, its
/// front a crescent, its back cut in by a notch between two horns swept
/// back at its corners; a keel down its middle; cut flat beneath, ringed
/// round its crown.
fn shield() -> Clay {
    let horn = |side: f32| {
        Lump::limb(
            (side * 0.11, UNDERSIDE, 0.0),
            (side * HORN_TIP.0, UNDERSIDE, HORN_TIP.2),
            (0.095, 0.022),
        )
    };
    Clay::new(0.04)
        .add(
            Lump::mass((0.27, 0.07, 0.19), (0.0, UNDERSIDE, 0.04)),
            PEARL,
        )
        .add(horn(1.0), PEARL)
        .add(horn(-1.0), PEARL)
        .add(
            Lump::limb((0.0, -0.004, 0.17), (0.0, -0.02, -0.12), (0.014, 0.008)),
            PEARL,
        )
        .cut(Lump::mass((0.09, 0.2, 0.1), (0.0, UNDERSIDE, -0.23)), 0.02)
        .cut(
            Lump::half_space(v(0.0, UNDERSIDE + 0.004, 0.0), Vector3::y()),
            0.01,
        )
        .relief(Relief::Rings {
            about: v(0.0, 0.03, 0.06),
            spacing: 0.028,
            depth: 0.0025,
            seed: 103,
        })
        .grain(SHIELD_GRAIN)
}

/// How high `shield`'s top is over `(x, z)`, if it is over it at all.
fn shield_top(shield: &Clay, x: f32, z: f32) -> Option<f32> {
    let (mut low, mut high) = (UNDERSIDE + 0.006, 0.08);
    if shield.distance(v(x, low, z)) > 0.0 {
        return None;
    }
    for _ in 0..20 {
        let middle = 0.5 * (low + high);
        if shield.distance(v(x, middle, z)) > 0.0 {
            high = middle;
        } else {
            low = middle;
        }
    }
    Some(low)
}

/// Lapis studs over its shield in an even grid, sunk by half, kept off
/// its rim and its keel: the reference's studded shell, in rows.
fn studs(shield: &Clay) -> Vec<Ovoid> {
    let lapis = Colour::new(LAPIS.0, LAPIS.1, LAPIS.2, 1.0);
    let mut studs = Vec::new();
    for row in -5..=4 {
        let z = row as f32 * STUD_PITCH + 0.01;
        let offset = if row % 2 == 0 { 0.0 } else { 0.5 };
        for column in -6..=6 {
            let x = (column as f32 + offset) * STUD_PITCH;
            if x.abs() < 0.03 {
                continue;
            }
            let Some(top) = shield_top(shield, x, z) else {
                continue;
            };
            if top < UNDERSIDE + 0.03 {
                continue;
            }
            studs.push(
                Ovoid::new(Ellipsoid::ball(0.008, v(x, top, z)), lapis).segments(STUD_SEGMENTS),
            );
        }
    }
    studs
}

/// The fringe of spines along its front edge: dark cones splayed out
/// from the brow and a little down, longest at the front.
fn spines() -> Vec<Sweep> {
    let dark = Colour::new(LAPIS.0, LAPIS.1, LAPIS.2, 1.0);
    (0..13)
        .map(|spine| {
            let a = (spine as f32 / 12.0 - 0.5) * 2.4;
            let out = v(a.sin(), 0.0, a.cos());
            let root = v(0.0, UNDERSIDE + 0.012, 0.04) + v(0.255 * a.sin(), 0.0, 0.18 * a.cos());
            let long = 0.1 - 0.035 * (a / 1.2).abs();
            let tip = root + (out + v(0.0, -0.1, 0.0)) * long;
            Sweep::through(vec![(root - out * 0.015, 0.009), (tip, 0.0001)])
                .sides(6)
                .rings(2)
                .colour(dark)
        })
        .collect()
}

/// Where streamer `index` of four runs, two from each horn's tip: its
/// root, its tip, how far its middle is bowed off straight, and which way
/// across it is (level, square to it).
fn streamer_course(index: usize) -> (Vector3<f32>, Vector3<f32>, Vector3<f32>, Vector3<f32>) {
    let side = if index < 2 { 1.0 } else { -1.0 };
    let outer = (index % 2) as f32;
    let root = v(
        side * (HORN_TIP.0 - 0.02),
        HORN_TIP.1 + 0.006,
        HORN_TIP.2 + 0.02,
    );
    let angle = 0.35 + 0.4 * outer;
    let long = 0.7 - 0.12 * outer;
    let tip = root + v(side * angle.sin(), 0.0, -angle.cos()) * long;
    let tip = v(tip.x, UNDERSIDE + 0.008, tip.z);
    let across = v(angle.cos(), 0.0, side * angle.sin());
    let bow = v(-side * 0.04, -0.004, -0.04);
    (root, tip, bow, across)
}

/// One streamer, `index` of four: two rays close at the root, spreading
/// to a ribbon's width, meeting at a point, fanned out sideways and back,
/// trailing low over the floor.
fn streamer(index: usize) -> Fin {
    let (root, tip, bow, across) = streamer_course(index);
    let width = across * 0.012;
    let rays = vec![
        FinRay::new(root - width, tip).bowed(bow - width * 0.7),
        FinRay::new(root + width, tip).bowed(bow + width * 0.7),
    ];
    let paint = FinPaint {
        ray: (0.05, 0.12, 0.55),
        web: (0.07, 0.17, 0.62),
        edge: (0.42, 0.6, 0.9),
    };
    Fin::on(rays, paint, 104 + index as u32)
        .thick(0.0015, 0.001)
        .edged(0.0, 0.0)
        .divided(1, 22)
}

/// The line down the middle of streamer `index`, root first: what its
/// ribbon trails along as it swims.
fn streamer_line(index: usize) -> TrailLine {
    let (root, tip, bow, _) = streamer_course(index);
    TrailLine::through(
        (0..=STREAMER_LINKS)
            .map(|link| {
                let t = link as f32 / STREAMER_LINKS as f32;
                root + (tip - root) * t + bow * (4.0 * t * (1.0 - t))
            })
            .collect(),
    )
}

/// Its rim, a shade warmer and darker than its crown, as a shell's edge
/// is.
fn rim() -> impl Tint {
    Painted(|spot: &Spot, paint: Vector3<f32>| {
        let edge = (1.0 - (spot.pos.y - UNDERSIDE) / 0.03)
            .clamp(0.0, 1.0)
            .powi(2);
        paint.component_mul(&v(1.0, 1.0, 1.0).lerp(&v(0.86, 0.74, 0.62), edge))
    })
}

/// The shieldback, in its body's frame: +Z forward, +Y up, the collider's
/// centre at the origin; sculpted at a [`SIZE`]th of the size it is drawn.
fn sculpture() -> Sculpture {
    let shield = shield();
    let mut part = Part::new().transform(Transform {
        scale: Vector3::repeat(SIZE),
        ..Transform::default()
    });
    for stud in studs(&shield) {
        part = part.shape(stud, SPINE);
    }
    part = part.shape(shield, SHIELD);
    for spine in spines() {
        part = part.shape(spine, SPINE);
    }
    for index in 0..STREAMERS {
        part = part.shape(streamer(index), STREAMER);
    }
    let part = [1.0_f32, -1.0].into_iter().fold(part, |part, side| {
        let at = Isometry3::from_parts(
            Translation3::new(side * 0.075, UNDERSIDE + 0.03, 0.19),
            UnitQuaternion::face_towards(&v(side * 0.45, 0.35, 0.8).normalize(), &Vector3::y()),
        );
        add_bead_eye(part, 0.009, (0.05, 0.06, 0.1), at, EYE)
    });
    let part = part
        .tint(SHIELD, SHIELD_MOTTLE)
        .tint(SHIELD, rim())
        .tint(STREAMER, STREAMER_MOTTLE);
    Sculpture::new().part(part)
}

/// Its stroke: none. The shield glides still; its streamers trail.
fn stroke() -> Stroke {
    Stroke {
        waves: Vec::new(),
        flap: None,
    }
}

/// A shieldback.
#[derive(Deserialize)]
pub struct ShieldbackDef {
    /// The bed it starts on, under water.
    pub pos: GroundSpot,
    /// How close the player may come before it slips away, m.
    #[serde(default = "ShieldbackDef::default_flee_range")]
    pub flee_range: f32,
}

impl ShieldbackDef {
    pub fn default_flee_range() -> f32 {
        2.0
    }

    fn mass() -> f32 {
        (4.0 / 3.0) * PI * COLLIDER_RADIUS.powi(3) * DENSITY
    }

    /// Its rig, its look at its finest in the level's bestiary materials.
    fn rig(bestiary: &[MaterialId]) -> SwimRig {
        SwimRig::new(LOOK.model(bestiary), Arc::new(stroke()))
            .trailing((0..STREAMERS).map(streamer_line).collect())
    }

    /// Its rig in the palette's own slots: for tools that draw its stroke.
    pub fn swim_rig() -> SwimRig {
        let palette: Vec<MaterialId> = Paint::ALL.iter().map(|paint| paint.id()).collect();
        Self::rig(&palette)
    }

    /// It set out for a tool to draw, resting on the ground.
    pub fn exhibits() -> Vec<Exhibit> {
        vec![Exhibit {
            name: "gliding",
            model: LOOK.exhibited(),
            poses: vec![Transform::default()],
            shaped: Vec::new(),
            lift: -UNDERSIDE * SIZE,
            reach: 1.2 * SIZE,
        }]
    }
}

impl Spawnable for ShieldbackDef {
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
            sprint_speed: 0.9,
            cruise_speed: 0.25,
            accel_time: 1.2,
            depth_share: 1.0,
            clearance: CLEARANCE,
            beat_rate: 0.7,
            beat_swing: 0.03,
            beat_phase: self.pos.x * 0.9 + self.pos.z * 1.7,
            turn_rate: TURN_RATE,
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
                    righting_rate: f32::INFINITY,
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
            .with(Brain {
                wander_interval: WANDER_INTERVAL,
                wander_turn: WANDER_TURN,
                ..Brain::skittish(self.flee_range)
            })
            .with(swimmer)
            .build()]
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    vec![("shieldback", sculpture())]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Most triangles it may have at its finest: decorative, and kept to
    /// the shallows, but seen close through clear water.
    const MOST_TRIANGLES: usize = 6500;

    #[test]
    fn it_is_whole_and_cheap_and_glides_clear_of_the_floor() {
        let sculpted = sculpture().sculpt();
        let triangles: usize = sculpted
            .meshes_at(0)
            .map(|(_, _, mesh)| mesh.indices.len() / 3)
            .sum();
        assert!(triangles > 1000, "it is next to nothing");
        assert!(triangles <= MOST_TRIANGLES, "it is {triangles} triangles");
        let lowest = sculpted
            .meshes_at(0)
            .flat_map(|(_, _, mesh)| mesh.vertices.iter().map(|vertex| vertex.pos.y))
            .fold(f32::MAX, f32::min);
        assert!(
            lowest * SIZE > -CLEARANCE,
            "it reaches {lowest} m down, the floor is {CLEARANCE} m under it"
        );
    }
}
