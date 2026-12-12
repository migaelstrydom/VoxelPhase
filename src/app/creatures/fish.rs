//! Fish — small fish that dart away from the player.
//!
//! A swimmer ([`Swimmer`]) with a skittish brain: it noses about the water
//! until something comes close, then bolts. It cannot be hurt and is not a
//! threat; it is there to make the water look lived in, and to be lovely
//! where the bestiary is not. There are two kinds, one picked by each
//! fish's position, so a shoal authored in one spot is not a row of
//! copies. `visual_bench fish` shows them.
//!
//! ```text
//!   pearl flier   slim and silver, steel along its back, a rose sheen
//!                 down its flank; wide white fins it could fly on, and a
//!                 forked tail
//!   veil fish     deep and round, pearl flushed coral above; a tall
//!                 sail of a dorsal fin and a long drooping veil of a tail
//! ```
//!
//! Each is a clay body (`BODY`, mother-of-pearl), its fins rayed webs
//! (`FIN`, horn: nacre on a web catches the sun too hot) and bead eyes
//! (`EYE`), in about three thousand triangles: decorative, and many.

use std::f32::consts::PI;
use std::sync::Arc;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::anatomy::add_bead_eye;
use super::fish_anatomy::Countershade;
use super::in_water::spawn_point_in_water;
use super::look::{Likeness, Painted};
use super::palette::{self, Paint, BESTIARY};
use super::sculpted::Exhibit;
use crate::animation::swim::{Flap, Stroke, SwimRig, Wave};
use crate::app::spawnables::shared::textures::seed_from_ground;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::character::CharacterIntent;
use crate::components::{
    Orientation, Position, ProceduralMesh, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::creature::{Brain, Perception, Swimmer};
use crate::model::Transform;
use crate::physics::{ColliderDesc, ConstraintKind, RigidBodyDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::sculpture::{Mottle, Part, Sculpture, Slot, Spot, Tint};
use crate::shape::{Ellipsoid, Fin, FinPaint, FinRay, Ovoid, Scaled, Sweep};
use crate::systems::PhysicsResource;

/// As dense as the water, so it neither sinks nor floats: buoyancy holds it
/// where it swims and its fins only have to move it.
const DENSITY: f32 = 1000.0;

/// Radius of the sphere it collides as, m: its body's depth, not its length,
/// so it can slip close past a rock.
const COLLIDER_RADIUS: f32 = 0.1;

/// Its slots, and the bestiary paint each is drawn in: a body of
/// eggshell, which reads as painted where anything glossier reads as
/// plastic or chrome.
const BODY: Slot = Slot(0);
const FIN: Slot = Slot(1);
const EYE: Slot = Slot(2);
const PAINTS: [Paint; 3] = [Paint::Shell, Paint::Horn, Paint::Wet];

/// Sides round a body, and rings from one station of its profile to the
/// next.
const BODY_SIDES: u32 = 16;
const BODY_RINGS: u32 = 3;

/// A fish's body: round sections swept from its snout to its tail, then
/// drawn in from side to side.
struct Profile {
    /// Its stations, snout first: how far forward each is, how high its
    /// middle, and its half-depth there, m.
    stations: &'static [(f32, f32, f32)],
    /// Its half-width over its half-depth.
    width: f32,
}

impl Profile {
    /// The body as a shape, in `colour`.
    fn body(&self, colour: Colour) -> Scaled<Sweep> {
        let path = self
            .stations
            .iter()
            .map(|&(z, y, r)| (v(0.0, y, z), r))
            .collect();
        let sweep = Sweep::through(path)
            .sides(BODY_SIDES)
            .rings(BODY_RINGS)
            .colour(colour);
        Scaled::new(sweep, Vector3::zeros(), v(self.width, 1.0, 1.0))
    }

    /// Its middle's height and its half-depth at `z`, between stations.
    fn at(&self, z: f32) -> (f32, f32) {
        let pair = self
            .stations
            .windows(2)
            .find(|pair| z <= pair[0].0 && z >= pair[1].0);
        match pair {
            Some([a, b]) => {
                let t = (a.0 - z) / (a.0 - b.0).max(1e-6);
                (a.1 + (b.1 - a.1) * t, a.2 + (b.2 - a.2) * t)
            }
            _ => (0.0, 0.0),
        }
    }

    /// The height of its back at `z`, m.
    fn back(&self, z: f32) -> f32 {
        let (y, r) = self.at(z);
        y + r
    }

    /// The height of its belly at `z`, m.
    fn belly(&self, z: f32) -> f32 {
        let (y, r) = self.at(z);
        y - r
    }
}

/// The pearl flier's body: a torpedo, a blunt snout, a slim tail stalk.
const PEARL_FLIER_BODY: Profile = Profile {
    stations: &[
        (0.197, -0.004, 0.0002),
        (0.19, -0.004, 0.013),
        (0.17, -0.002, 0.03),
        (0.13, 0.002, 0.046),
        (0.06, 0.003, 0.055),
        (-0.02, 0.003, 0.052),
        (-0.1, 0.004, 0.036),
        (-0.17, 0.006, 0.017),
        (-0.198, 0.006, 0.0105),
        (-0.205, 0.006, 0.0002),
    ],
    width: 0.78,
};

/// The veil fish's body: deep and short, its tail stalk short too.
const VEIL_FISH_BODY: Profile = Profile {
    stations: &[
        (0.153, 0.0, 0.0002),
        (0.148, 0.0, 0.016),
        (0.13, 0.006, 0.045),
        (0.09, 0.01, 0.072),
        (0.03, 0.006, 0.086),
        (-0.04, 0.002, 0.08),
        (-0.1, 0.002, 0.045),
        (-0.138, 0.004, 0.014),
        (-0.15, 0.004, 0.0002),
    ],
    width: 0.42,
};

/// A kind of fish: what its look is catalogued as, its sculpture, and
/// its look.
struct Kind {
    name: &'static str,
    describe: fn() -> Sculpture,
    look: &'static Likeness,
    /// How it swims.
    stroke: fn() -> Stroke,
    /// How far below its origin its lowest fin reaches, m: how high a tool
    /// holds it off the ground.
    depth: f32,
}

static PEARL_FLIER: Likeness = Likeness::new(pearl_flier, &PAINTS);
static VEIL_FISH: Likeness = Likeness::new(veil_fish, &PAINTS);

/// The kinds, one picked by each fish's position.
static KINDS: [Kind; 2] = [
    Kind {
        name: "fish_pearl_flier",
        describe: pearl_flier,
        look: &PEARL_FLIER,
        stroke: pearl_flier_stroke,
        depth: 0.1,
    },
    Kind {
        name: "fish_veil_fish",
        describe: veil_fish,
        look: &VEIL_FISH,
        stroke: veil_fish_stroke,
        depth: 0.17,
    },
];

/// The pearl flier's stroke: a quick, tight beat of its tail, and its
/// wings lifted and lowered a little behind it.
fn pearl_flier_stroke() -> Stroke {
    Stroke {
        waves: vec![Wave {
            start: 0.08,
            ramp: 0.28,
            wavelength: 0.38,
            sway: (0.012, 0.03),
        }],
        flap: Some(Flap {
            beyond: 0.042,
            swing: (0.18, 0.4),
            lag: 1.2,
        }),
    }
}

/// The veil fish's stroke: a longer, looser wave, which its veil carries
/// on behind it, and its small pectorals sculling.
fn veil_fish_stroke() -> Stroke {
    Stroke {
        waves: vec![Wave {
            start: 0.05,
            ramp: 0.25,
            wavelength: 0.42,
            sway: (0.014, 0.03),
        }],
        flap: Some(Flap {
            beyond: 0.034,
            swing: (0.25, 0.4),
            lag: 1.2,
        }),
    }
}

/// The seed of the fin on `side` (+1 its right, −1 its left) of a pair
/// seeded from `base`.
fn sided_seed(base: u32, side: f32) -> u32 {
    if side > 0.0 {
        base
    } else {
        base + 1
    }
}

/// A point as three numbers.
fn v(x: f32, y: f32, z: f32) -> Vector3<f32> {
    Vector3::new(x, y, z)
}

/// The fins' faint unevenness, and the body's.
const FIN_MOTTLE: Mottle = Mottle {
    frequency: 30.0,
    value: 0.08,
    warmth: 0.04,
    seed: 41,
};
const BODY_MOTTLE: Mottle = Mottle {
    frequency: 22.0,
    value: 0.07,
    warmth: 0.05,
    seed: 42,
};

/// A fin as fine as a small fish's: thin rays, a thinner web, its edge
/// barely scalloped and whole (these fish are young and well).
fn fin(rays: Vec<FinRay>, paint: FinPaint, seed: u32, rows: u32) -> Fin {
    Fin::on(rays, paint, seed)
        .thick(0.0014, 0.0005)
        .edged(0.035, 0.0)
        .divided(2, rows)
}

/// The edge of a gill cover crossing the flank at `z` (m forward), bowed
/// back above and below: a fine dark crescent, the one line that says
/// where the head ends.
fn gill(z: f32) -> impl Tint {
    Painted(move |spot: &Spot, paint: Vector3<f32>| {
        let edge = z - 6.0 * spot.pos.y * spot.pos.y;
        let off = (spot.pos.z - edge) / 0.0045;
        let line = (-off * off).exp() * spot.normal.x.abs();
        paint * (1.0 - 0.35 * line)
    })
}

/// `part` with a bead eye of `radius` on each side at `centre` (its +X
/// side), turned a little forward of straight out.
fn eyes(part: Part, radius: f32, centre: Vector3<f32>, iris: (f32, f32, f32)) -> Part {
    [1.0_f32, -1.0].into_iter().fold(part, |part, side| {
        let look = v(side, 0.05, 0.25).normalize();
        let at = Isometry3::from_parts(
            Translation3::new(side * centre.x, centre.y, centre.z),
            UnitQuaternion::face_towards(&look, &Vector3::y()),
        );
        add_bead_eye(part, radius, iris, at, EYE)
    })
}

/// A slim silver fish after the one leaping past the unicorn in the
/// garden: a torpedo of a body, steel along its back and white beneath,
/// a rose sheen along its flank; two wide white fins held up like wings,
/// a forked tail, a small dorsal fin and two pelvic fins; big eyes ringed
/// in pale gold. In its body's frame: +Z forward, +Y up, the collider's
/// centre at the origin.
fn pearl_flier() -> Sculpture {
    let silver = Colour::new(0.8, 0.82, 0.85, 1.0);
    let body = PEARL_FLIER_BODY.body(silver);

    let white = FinPaint {
        ray: (0.86, 0.86, 0.85),
        web: (0.72, 0.74, 0.76),
        edge: (0.95, 0.94, 0.9),
    };
    let mut part = Part::new().shape(body, BODY);
    // The wings: seven rays from just behind the gill, the leading one
    // longest, held high and swept back.
    for side in [1.0_f32, -1.0] {
        let rays = (0..7)
            .map(|ray| {
                let a = ray as f32 / 6.0;
                let root = v(side * 0.038, -0.004 - 0.008 * a, 0.078 - 0.03 * a);
                let sweep = 0.35 + 1.0 * a;
                let lift = 0.75 - 0.5 * a;
                let way = v(
                    side * sweep.cos() * lift.cos(),
                    lift.sin(),
                    -sweep.sin() * lift.cos(),
                );
                let long = 0.22 - 0.1 * a.powf(1.2);
                FinRay::new(root, root + way * long).bowed(v(0.0, -0.05 * long, -0.04 * long))
            })
            .collect();
        let wing = fin(rays, white, sided_seed(61, side), 5).bellied(side * 0.006);
        part = part.shape(wing, FIN);
        // Pelvic fins, small, down and back.
        let rays = (0..3)
            .map(|ray| {
                let a = ray as f32 / 2.0;
                let root = v(side * 0.014, -0.044, 0.0 - 0.012 * a);
                let way = v(side * 0.35, -0.75, -0.6 - 0.4 * a).normalize();
                FinRay::new(root, root + way * (0.045 - 0.012 * a))
            })
            .collect();
        part = part.shape(fin(rays, white, sided_seed(63, side), 4), FIN);
    }
    // A forked tail: seven rays fanned up and down, the outer ones long.
    let tail = (0..7)
        .map(|ray| {
            let a = ray as f32 / 3.0 - 1.0;
            let root = v(0.0, 0.006 + 0.008 * a, -0.192);
            let angle = 0.72 * a;
            let way = v(0.0, angle.sin(), -angle.cos());
            let long = 0.055 + 0.08 * a.abs().powf(1.5);
            FinRay::new(root, root + way * long)
        })
        .collect();
    part = part.shape(fin(tail, white, 67, 5), FIN);
    // A small dorsal fin, leaning back.
    let dorsal = (0..4)
        .map(|ray| {
            let a = ray as f32 / 3.0;
            let z = 0.04 - 0.08 * a;
            let root = v(0.0, PEARL_FLIER_BODY.back(z) - 0.006, z);
            let lean = 0.55 + 0.35 * a;
            FinRay::new(
                root,
                root + v(0.0, lean.cos(), -lean.sin()) * (0.06 - 0.035 * a),
            )
        })
        .collect();
    part = part.shape(fin(dorsal, white, 68, 5), FIN);

    let part = eyes(part, 0.014, v(0.031, 0.012, 0.128), (0.5, 0.5, 0.46))
        .tint(
            BODY,
            Countershade {
                span: (-0.06, 0.06),
                back: v(0.36, 0.44, 0.56),
                belly: v(1.12, 1.1, 1.06),
                flank: (0.3, 0.62),
            },
        )
        .tint(
            BODY,
            // A rose sheen along the flank, as on the leaping fish where
            // the low sun catches it.
            Painted(|spot: &Spot, paint: Vector3<f32>| {
                let line = 0.004 - 0.03 * (spot.pos.z - 0.1).min(0.0);
                let off = (spot.pos.y - line) / 0.012;
                let sheen = (-off * off).exp() * (1.0 - spot.normal.y.abs());
                paint.component_mul(&v(1.0, 1.0, 1.0).lerp(&v(1.12, 0.92, 0.98), sheen))
            }),
        )
        .tint(BODY, gill(0.1))
        .tint(BODY, BODY_MOTTLE)
        .tint(FIN, FIN_MOTTLE);
    Sculpture::new().part(part)
}

/// A deep, round fish: pearl, flushed coral along its back and over its
/// small pouting mouth; a tall sail of a dorsal fin swept back to a point,
/// a matching fin beneath, two long ventral streamers, small round
/// pectorals, and a veil of a tail that droops behind it as it swims. Gold
/// eyes. In its body's frame, as the pearl flier is.
fn veil_fish() -> Sculpture {
    let pearl = Colour::new(0.86, 0.78, 0.7, 1.0);
    let lips = Colour::new(0.82, 0.48, 0.42, 1.0);
    let body = VEIL_FISH_BODY.body(pearl);
    let mouth = Ovoid::new(
        Ellipsoid::new((0.01, 0.009, 0.011), (0.0, -0.002, 0.15)),
        lips,
    )
    .segments(10);

    let coral = FinPaint {
        ray: (0.82, 0.4, 0.34),
        web: (0.8, 0.5, 0.44),
        edge: (0.96, 0.86, 0.78),
    };
    let mut part = Part::new().shape(body, BODY).shape(mouth, BODY);
    // The sail: rooted along the back, rising swept back, longest behind.
    let sail = (0..6)
        .map(|ray| {
            let a = ray as f32 / 5.0;
            let z = 0.06 - 0.13 * a;
            let root = v(0.0, VEIL_FISH_BODY.back(z) - 0.007, z);
            let lean = 0.3 + 0.75 * a;
            let long = 0.07 + 0.1 * a;
            FinRay::new(root, root + v(0.0, lean.cos(), -lean.sin()) * long).bowed(v(
                0.0,
                0.0,
                -0.08 * long,
            ))
        })
        .collect();
    part = part.shape(fin(sail, coral, 71, 6), FIN);
    // Its fellow beneath.
    let anal = (0..5)
        .map(|ray| {
            let a = ray as f32 / 4.0;
            let z = 0.0 - 0.09 * a;
            let root = v(0.0, VEIL_FISH_BODY.belly(z) + 0.007, z);
            let lean = 0.35 + 0.7 * a;
            let long = 0.05 + 0.07 * a;
            FinRay::new(root, root + v(0.0, -lean.cos(), -lean.sin()) * long)
        })
        .collect();
    part = part.shape(fin(anal, coral, 72, 6), FIN);
    // The veil: drooping, its middle trailing longest, its lobes spread.
    let veil = (0..7)
        .map(|ray| {
            let a = ray as f32 / 3.0 - 1.0;
            let root = v(0.0, 0.004 + 0.009 * a, -0.143);
            let angle = 0.85 * a - 0.2;
            let way = v(0.0, angle.sin(), -angle.cos());
            let long = 0.17 + 0.06 * (1.0 - a * a);
            FinRay::new(root, root + way * long).bowed(v(0.012 * a, -0.035 * long, 0.0))
        })
        .collect();
    part = part.shape(fin(veil, coral, 73, 6).bellied(0.006), FIN);
    for side in [1.0_f32, -1.0] {
        // Round little pectorals.
        let rays = (0..4)
            .map(|ray| {
                let a = ray as f32 / 3.0;
                let root = v(side * 0.03, -0.018 - 0.006 * a, 0.06 - 0.01 * a);
                let sweep = 0.5 + 0.7 * a;
                let way = v(side * sweep.cos(), -0.55, -sweep.sin()).normalize();
                FinRay::new(root, root + way * (0.055 - 0.012 * a))
            })
            .collect();
        part = part.shape(fin(rays, coral, sided_seed(74, side), 4), FIN);
        // A ventral streamer each side: two rays close together, long.
        let rays = (0..2)
            .map(|ray| {
                let root = v(side * 0.012, -0.072, 0.03 - 0.012 * ray as f32);
                let way = v(side * 0.15, -0.8, -0.58).normalize();
                let long = 0.11 - 0.02 * ray as f32;
                FinRay::new(root, root + way * long).bowed(v(0.0, 0.0, -0.12 * long))
            })
            .collect();
        part = part.shape(fin(rays, coral, sided_seed(76, side), 5), FIN);
    }

    let part = eyes(part, 0.012, v(0.026, 0.022, 0.105), (0.42, 0.22, 0.06))
        .tint(
            BODY,
            Countershade {
                span: (-0.085, 0.085),
                back: v(1.0, 0.5, 0.42),
                belly: v(1.08, 1.06, 1.04),
                flank: (0.35, 0.58),
            },
        )
        .tint(BODY, gill(0.078))
        .tint(BODY, BODY_MOTTLE)
        .tint(FIN, FIN_MOTTLE);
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

    /// Which of [`KINDS`] it is.
    fn kind(&self) -> &'static Kind {
        &KINDS[seed_from_ground(self.pos, 7) as usize % KINDS.len()]
    }

    /// Its rig: its look at its finest, in the level's bestiary
    /// materials, and its stroke.
    fn rig(&self, bestiary: &[MaterialId]) -> SwimRig {
        let kind = self.kind();
        SwimRig::new(
            Arc::new(kind.look.rest_meshes(bestiary)),
            Arc::new((kind.stroke)()),
        )
    }

    /// Each kind's rig in the palette's own slots, named: for tools that
    /// draw its stroke.
    pub fn swim_rigs() -> Vec<(&'static str, SwimRig)> {
        let palette: Vec<MaterialId> = Paint::ALL.iter().map(|paint| paint.id()).collect();
        KINDS
            .iter()
            .map(|kind| {
                let rest = Arc::new(kind.look.rest_meshes(&palette));
                (kind.name, SwimRig::new(rest, Arc::new((kind.stroke)())))
            })
            .collect()
    }

    /// Each kind, set out level for a tool to draw.
    pub fn exhibits() -> Vec<Exhibit> {
        KINDS
            .iter()
            .map(|kind| Exhibit {
                name: kind.name,
                model: kind.look.exhibited(),
                poses: vec![Transform::default()],
                shaped: Vec::new(),
                lift: kind.depth + 0.02,
                reach: 0.45,
            })
            .collect()
    }
}

impl Spawnable for FishDef {
    fn material_count(&self) -> usize {
        Paint::ALL.len()
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(ctx.palette(BESTIARY, palette::materials))
    }

    fn sculpt_looks(&self) {
        self.kind().look.sculpted();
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
            beat_swing: 0.12,
            beat_phase: self.pos.0 * 3.1 + self.pos.1 * 1.7,
        };
        let Some(start) =
            spawn_point_in_water(world, self.pos, swimmer.depth_share, swimmer.clearance)
        else {
            return Vec::new();
        };
        let rig = self.rig(materials);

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
            .with(ProceduralMesh {
                primitives: rig.rest_meshes(),
            })
            .with(rig)
            .with(Renderable)
            .with(CharacterIntent::default())
            .with(Perception::ground_creature(10.0))
            .with(Brain::skittish(self.flee_range))
            .with(swimmer)
            .build()]
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`). One a kind.
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    KINDS
        .iter()
        .map(|kind| (kind.name, (kind.describe)()))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Most triangles a kind may have at its finest: fish are decorative,
    /// and a level holds many.
    const MOST_TRIANGLES: usize = 3200;

    #[test]
    fn each_kind_is_whole_and_cheap_enough_to_shoal() {
        for kind in &KINDS {
            let sculpted = (kind.describe)().sculpt();
            let triangles: usize = sculpted
                .meshes_at(0)
                .map(|(_, _, mesh)| mesh.indices.len() / 3)
                .sum();
            assert!(triangles > 500, "{} is next to nothing", kind.name);
            assert!(
                triangles <= MOST_TRIANGLES,
                "{} is {triangles} triangles",
                kind.name
            );
            for (_, slot, mesh) in sculpted.meshes_at(0) {
                for vertex in &mesh.vertices {
                    assert!(
                        vertex.pos.norm() < 0.4,
                        "{}: {slot:?} reaches {} m from its middle",
                        kind.name,
                        vertex.pos.norm()
                    );
                }
            }
        }
    }
}
