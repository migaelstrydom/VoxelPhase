//! Swan — a pearl-white swan that glides on the open water.
//!
//! A swimmer ([`Swimmer`]) like the fish and the turtle, the slowest and
//! calmest of them: it rides on the surface, its body half out of the
//! water, and only drifts away when someone wades right up to it. It
//! cannot be hurt and is no threat. `visual_bench swan` shows it.
//!
//! ```text
//!   body      clay: a full breast, the stern raised to an upswept tail,
//!             tucked in at the waterline; faint warm freckles on its back
//!   neck      an S, thick at its foot and slender under the head; a gilt
//!             collar there, a band of lapis studs below it
//!   head      long, running into a vermilion-rose bill with a black nail
//!             and a black mask from bill to eye; dark eyes
//!   wings     arched over its back, each a row of long round-tipped
//!             feathers under a row of short ones
//!   pennants  two slender lapis streamers from its tail, tipped in gilt,
//!             lying on the water behind it
//! ```
//!
//! In about thirteen thousand triangles: more than four fish, as it is
//! bigger, rides in full view on the surface, and there are fewer of it;
//! past the swim rig's reach it is drawn at its coarser levels.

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
use crate::sculpture::{Mottle, Part, Sculpture, Slot, Spot, Spots, Tint};
use crate::shape::{Clay, Ellipsoid, Fin, FinPaint, FinRay, Lump, Ovoid, Sweep, Warp};
use crate::systems::PhysicsResource;

/// As dense as the water: buoyancy carries it and its feet only move it.
const DENSITY: f32 = 1000.0;

/// Radius of the sphere it collides as, m: the part of its body under the
/// water.
const COLLIDER_RADIUS: f32 = 0.22;

/// How high over its middle the water's surface lies as it swims, m: the
/// swimmer keeps its middle this far under, its collider a little deeper
/// than awash, and its body two fifths under the water.
const WATERLINE: f32 = 0.26;

/// Its slots, and the bestiary paint each is drawn in. Studs are horn
/// painted lapis: a metal stud shows only what it reflects.
const PLUMAGE: Slot = Slot(0);
const BILL: Slot = Slot(1);
const EYE: Slot = Slot(2);
const PENNANT: Slot = Slot(3);
const GILT: Slot = Slot(4);
const STUD: Slot = Slot(5);
const PAINTS: [Paint; 6] = [
    Paint::Feather,
    Paint::Horn,
    Paint::Wet,
    Paint::Horn,
    Paint::Bronze,
    Paint::Horn,
];

/// Its look, sculpted once a run.
static LOOK: Likeness = Likeness::new(sculpture, &PAINTS);

/// Side of the grid its body is skinned from, m.
const BODY_GRAIN: f32 = 0.017;

/// Sides round its neck, and rings between the points of its path.
const NECK_SIDES: u32 = 18;
const NECK_RINGS: u32 = 5;

/// White plumage, faintly warm (linear).
const WHITE: (f32, f32, f32) = (0.9, 0.87, 0.8);

/// The plumage's soft unevenness.
const PLUMAGE_MOTTLE: Mottle = Mottle {
    frequency: 9.0,
    value: 0.07,
    warmth: 0.05,
    seed: 81,
};

/// The pennants' unevenness: a dyed silk's.
const PENNANT_MOTTLE: Mottle = Mottle {
    frequency: 6.0,
    value: 0.12,
    warmth: 0.06,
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

/// Its body in clay: a long mass, a full breast, the back rising to the
/// stern and swept up to the tail's point, cut flat well under the water.
fn body() -> Clay {
    Clay::new(0.12)
        .add(Lump::mass((0.18, 0.12, 0.32), (0.0, 0.26, 0.0)), WHITE)
        .add(Lump::mass((0.14, 0.13, 0.13), (0.0, 0.29, 0.19)), WHITE)
        .add(Lump::mass((0.15, 0.1, 0.18), (0.0, 0.32, -0.12)), WHITE)
        .add(
            Lump::limb((0.0, 0.32, -0.2), (0.0, 0.43, -0.41), (0.1, 0.012)),
            WHITE,
        )
        .cut(Lump::half_space(v(0.0, 0.12, 0.0), Vector3::y()), 0.03)
        .grain(BODY_GRAIN)
}

/// Its neck: an S rising from its breast, forward, back, then forward to
/// its head, thick at its foot and slender under the head.
fn neck() -> Sweep {
    Sweep::through(vec![
        (v(0.0, 0.3, 0.2), 0.062),
        (v(0.0, 0.42, 0.275), 0.05),
        (v(0.0, 0.55, 0.29), 0.042),
        (v(0.0, 0.67, 0.25), 0.036),
        (v(0.0, 0.77, 0.205), 0.033),
        (v(0.0, 0.855, 0.215), 0.032),
        (v(0.0, 0.89, 0.25), 0.031),
    ])
    .sides(NECK_SIDES)
    .rings(NECK_RINGS)
    .colour(colour(WHITE))
}

/// Where its collar sits and how far round the neck it reaches.
const COLLAR_CENTRE: (f32, f32, f32) = (0.0, 0.43, 0.276);
const COLLAR_RADIUS: f32 = 0.052;

/// A ring of `count` points `radius` round the neck where the collar sits,
/// `drop` m down it, square to the neck there, which leans forward.
fn round_neck(count: usize, radius: f32, drop: f32) -> Vec<Vector3<f32>> {
    let tilt = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 0.45);
    let centre = v(COLLAR_CENTRE.0, COLLAR_CENTRE.1, COLLAR_CENTRE.2) - tilt * v(0.0, drop, 0.0);
    (0..count)
        .map(|step| {
            let round = step as f32 / count as f32 * 2.0 * PI;
            centre + tilt * v(round.cos() * radius, 0.0, round.sin() * radius)
        })
        .collect()
}

/// The gilt collar at the foot of its neck.
fn collar() -> Sweep {
    let ring = round_neck(14, COLLAR_RADIUS, 0.0)
        .into_iter()
        .map(|at| (at, 0.0095))
        .collect();
    Sweep::closed(ring)
        .sides(8)
        .rings(2)
        .colour(Colour::new(1.0, 0.66, 0.22, 1.0))
}

/// The band of lapis studs just under the collar.
fn studs() -> Vec<Ovoid> {
    let lapis = Colour::new(0.07, 0.11, 0.36, 1.0);
    round_neck(12, COLLAR_RADIUS - 0.004, 0.024)
        .into_iter()
        .map(|at| Ovoid::new(Ellipsoid::ball(0.0075, at), lapis).segments(8))
        .collect()
}

/// One row of feathers of the wing on `side` (+1 its right): rays from
/// the shoulder, arched up over the back and swept to the tail. `row` 0
/// is the long flight feathers, 1 the short coverts laid over and inside
/// them.
fn feather_rays(side: f32, row: usize) -> Vec<FinRay> {
    let reach = [1.0, 0.62][row];
    let inset = 0.012 * row as f32;
    (0..7)
        .map(|ray| {
            let a = ray as f32 / 6.0;
            let root = v(
                side * (0.11 - inset),
                0.35 + 0.01 * row as f32,
                0.13 - 0.24 * a,
            );
            let tip = v(
                side * (0.15 - 0.05 * a),
                0.5 + 0.06 * a - 0.14 * a * a,
                -0.02 - 0.38 * a,
            );
            let tip = root + (tip - root) * reach;
            FinRay::new(root, tip).bowed(v(side * (0.075 + 0.01 * row as f32), 0.06 * reach, 0.0))
        })
        .collect()
}

/// A row of feathers: a thick web, its edge swelling round between rays
/// and notched at each, one round lobe a feather, paling to the edge.
fn feathers(side: f32, row: usize) -> Fin {
    let paint = FinPaint {
        ray: (0.87, 0.84, 0.77),
        web: (0.9, 0.87, 0.8),
        edge: (0.96, 0.94, 0.9),
    };
    let seed = 83 + 2 * row as u32 + if side > 0.0 { 0 } else { 1 };
    Fin::on(feather_rays(side, row), paint, seed)
        .thick(0.003, 0.005)
        .edged(-0.08, 0.0)
        .bellied(side * 0.03)
        .divided(6, 4)
}

/// One pennant, `index` 0 or 1: two rays close at the tail, spreading a
/// little and meeting again at a point, lying on the water behind.
fn pennant(index: usize) -> Fin {
    let side = if index == 0 { 1.0 } else { -1.0 };
    let root = v(side * 0.01, 0.4, -0.38);
    let tip = v(side * 0.07, WATERLINE + 0.006, -0.8);
    let width = v(0.012, 0.0, 0.0);
    let bow = v(side * 0.04, 0.02, 0.0);
    let rays = vec![
        FinRay::new(root - width, tip).bowed(bow - width * 0.6),
        FinRay::new(root + width, tip).bowed(bow + width * 0.6),
    ];
    let paint = FinPaint {
        ray: (0.13, 0.2, 0.48),
        web: (0.16, 0.24, 0.52),
        edge: (0.95, 0.66, 0.24),
    };
    Fin::on(rays, paint, 89 + index as u32)
        .thick(0.0012, 0.001)
        .edged(0.0, 0.0)
        .divided(1, 20)
}

/// Faint warm freckles over its back, none low on its flanks.
fn freckles() -> impl Tint {
    let spots = Spots {
        frequency: 30.0,
        presence: 0.3,
        radius: (0.15, 0.32),
        tint: Vector3::new(0.86, 0.74, 0.62),
        salt: 91,
    };
    Painted(move |spot: &Spot, paint: Vector3<f32>| {
        let shown = ((spot.pos.y - 0.34) / 0.04).clamp(0.0, 1.0) * spot.normal.y.max(0.0);
        let cover = spots.cover(spot.pos) * shown;
        paint.component_mul(&v(1.0, 1.0, 1.0).lerp(&spots.tint, cover))
    })
}

/// The black mask from the root of its bill back to each eye.
fn mask() -> impl Tint {
    Painted(|spot: &Spot, paint: Vector3<f32>| {
        // A wedge along the face's side, from the bill's root to the eye,
        // narrowing as it goes back.
        let back = ((0.315 - spot.pos.z) / 0.05).clamp(0.0, 1.0);
        let half_height = 0.0075 - 0.0045 * back;
        let off = (spot.pos.y - (0.888 + 0.004 * back)).abs();
        let in_wedge = spot.pos.z > 0.272 && spot.pos.z < 0.32 && off < half_height;
        let side_on = spot.normal.x.abs() > 0.25 || spot.pos.z > 0.3;
        if in_wedge && side_on {
            v(0.02, 0.02, 0.025)
        } else {
            paint
        }
    })
}

/// The bill's black nail at its tip and black root.
fn nail() -> impl Tint {
    Painted(|spot: &Spot, paint: Vector3<f32>| {
        if spot.pos.z > 0.352 || spot.pos.z < 0.293 {
            v(0.025, 0.02, 0.02)
        } else {
            paint
        }
    })
}

/// Its head, bill and eyes, added to `part`.
fn head(part: Part) -> Part {
    let head = Ovoid::new(
        Ellipsoid::new((0.032, 0.036, 0.068), (0.0, 0.888, 0.262)).pitched(0.22),
        colour(WHITE),
    )
    .segments(26);
    let bill = Ovoid::new(
        Ellipsoid::new((0.019, 0.015, 0.05), (0.0, 0.872, 0.322)).pitched(0.4),
        Colour::new(0.78, 0.3, 0.22, 1.0),
    )
    .segments(18)
    .warped(Warp::Taper {
        along: v(0.0, -0.39, 0.92).normalize(),
        tip: 0.4,
    });
    let part = part.shape(head, PLUMAGE).shape(bill, BILL);
    [1.0_f32, -1.0].into_iter().fold(part, |part, side| {
        let at = Isometry3::from_parts(
            Translation3::new(side * 0.027, 0.896, 0.27),
            UnitQuaternion::face_towards(&v(side, 0.1, 0.35).normalize(), &Vector3::y()),
        );
        add_bead_eye(part, 0.0072, (0.12, 0.06, 0.03), at, EYE)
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
    );
    for stud in studs() {
        part = part.shape(stud, STUD);
    }
    for side in [1.0_f32, -1.0] {
        for row in 0..2 {
            part = part.shape(feathers(side, row), PLUMAGE);
        }
    }
    for index in 0..2 {
        part = part.shape(pennant(index), PENNANT);
    }
    let part = part
        .tint(PLUMAGE, PLUMAGE_MOTTLE)
        .tint(PLUMAGE, freckles())
        .tint(PLUMAGE, mask())
        .tint(BILL, nail())
        .tint(PENNANT, PENNANT_MOTTLE);
    Sculpture::new().part(part)
}

/// Its stroke: nothing of it moves but its pennants, a slow wave running
/// down them as its feet paddle under the water.
fn stroke() -> Stroke {
    Stroke {
        waves: vec![Wave {
            start: -0.39,
            ramp: 0.4,
            wavelength: 0.8,
            sway: (0.015, 0.035),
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

    /// Most triangles it may have at its finest: decorative, but bigger and
    /// fewer than a fish.
    const MOST_TRIANGLES: usize = 15000;

    #[test]
    fn it_is_whole_and_cheap_and_its_pennants_lie_on_the_water() {
        let sculpted = sculpture().sculpt();
        let triangles: usize = sculpted
            .meshes_at(0)
            .map(|(_, _, mesh)| mesh.indices.len() / 3)
            .sum();
        assert!(triangles > 1000, "it is next to nothing");
        assert!(triangles <= MOST_TRIANGLES, "it is {triangles} triangles");
        let mut lowest_pennant = f32::MAX;
        for (_, slot, mesh) in sculpted.meshes_at(0) {
            for vertex in &mesh.vertices {
                assert!(
                    vertex.pos.norm() < 1.3,
                    "{slot:?} reaches {} m",
                    vertex.pos.norm()
                );
                if slot == PENNANT {
                    lowest_pennant = lowest_pennant.min(vertex.pos.y);
                }
            }
        }
        assert!(
            (lowest_pennant - WATERLINE).abs() < 0.015,
            "its pennants end {lowest_pennant} m up, the water is at {WATERLINE} m"
        );
    }
}
