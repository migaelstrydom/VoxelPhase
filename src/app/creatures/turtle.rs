//! Turtle — a sea turtle that cruises the shallows.
//!
//! It looks like a creature out of Bosch's garden rather than the sea (see
//! [`TurtleDef::model`]); `visual_bench turtle` shows it. A swimmer ([`Swimmer`]) like the fish, slower and calmer: it keeps just
//! under the surface, where it can be seen from the shore, and only edges
//! away when someone comes right up to it. It cannot be hurt.

use std::f32::consts::PI;
use std::sync::{Arc, OnceLock};

use nalgebra::Vector3;
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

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
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{Material, MaterialId, SurfaceFinish};
use crate::resources::textures::TextureManager;
use crate::sculpture::{
    Clouds, ContactShade, Mottle, Part, Sculpted, Sculpture, SkinPattern, Slot, Spots, Veins,
};
use crate::shape::{Ellipsoid, Ovoid, Warp};
use crate::systems::PhysicsResource;
use crate::terrain::GroundSpot;
use crate::utils::noise::scatter;

use super::in_water::spawn_point_in_water;

/// As dense as the water: buoyancy carries it and its flippers only move it.
const DENSITY: f32 = 1000.0;

/// Radius of the sphere it collides as, m.
const COLLIDER_RADIUS: f32 = 0.3;

/// The shell's and face's finish: the soft sheen of eggshell or oil glaze,
/// not the tight highlight of plastic.
const GLAZE: SurfaceFinish = SurfaceFinish {
    roughness: 0.55,
    metallic: 0.0,
};

/// The glaze's microstructure: fine enough to read as a surface, not as
/// bumps (about 24 features a metre), and faint, so that it breaks up the
/// highlight without roughening the shell.
const GLAZE_GRAIN: GrainSpec = GrainSpec::STONE.with_scale(1.0).with_strength(0.14);

/// Skin: matte, with only a breath of sheen.
const SKIN: SurfaceFinish = SurfaceFinish {
    roughness: 0.8,
    metallic: 0.0,
};

/// Skin's microstructure: a pebbly hide, coarser and stronger than the
/// glaze's.
const SKIN_GRAIN: GrainSpec = GrainSpec::STONE.with_scale(1.2).with_strength(0.28);

/// Eyes: glossy, but softer than a polished bead.
const BEAD: SurfaceFinish = SurfaceFinish {
    roughness: 0.3,
    metallic: 0.0,
};

/// The finial's gilding.
const GILT: SurfaceFinish = SurfaceFinish {
    roughness: 0.35,
    metallic: 0.5,
};

/// Rings of studs on the dome: each ring's elevation above the dome's
/// equator, radians, and how many studs it holds.
const STUD_RINGS: [(f32, usize); 3] = [(0.3, 16), (0.65, 12), (1.0, 7)];

/// Radius of a stud, m, and how far a stud's radius strays from it, as a
/// share of it.
const STUD_RADIUS: f32 = 0.02;
const STUD_SIZE_SPREAD: f32 = 0.3;

/// How far a stud strays from its place in the ring, as a share of the
/// spacing round the ring, and up or down it, radians.
const STUD_AZIMUTH_SPREAD: f32 = 0.25;
const STUD_ELEVATION_SPREAD: f32 = 0.07;

/// Patches over the whole body.
const MOTTLE: Mottle = Mottle {
    frequency: 7.0,
    value: 0.24,
    warmth: 0.15,
    seed: 11,
};

/// The shade where one part meets another.
const CONTACT_SHADE: ContactShade = ContactShade {
    reach: 0.05,
    depth: 0.6,
    floor: 0.3,
};

/// How many materials [`TurtleDef::materials`] makes.
const MATERIAL_COUNT: usize = 4;

/// Its slots, one per material [`TurtleDef::materials`] makes, in its
/// order: the glaze, the skin, the eyes' beads and the finial's gilt.
const GLAZE_SLOT: Slot = Slot(0);
const SKIN_SLOT: Slot = Slot(1);
const BEAD_SLOT: Slot = Slot(2);
const GILT_SLOT: Slot = Slot(3);
const SLOTS: [Slot; MATERIAL_COUNT] = [GLAZE_SLOT, SKIN_SLOT, BEAD_SLOT, GILT_SLOT];

/// Its look, sculpted the first time a turtle is spawned.
static LOOK: OnceLock<Sculpted> = OnceLock::new();

/// The glaze's paint: soft clouds, a few rose veins, warm freckles and
/// pale pores. Frequencies are per unit of a part's radius, so on the
/// dome (about 0.3 m) a freckle is 1.3 to 3.3 cm across.
const SHELL_PATTERN: SkinPattern = SkinPattern {
    width: 1024,
    clouds: Clouds {
        frequency: 4.0,
        value: 0.08,
        seed: 21,
    },
    veins: Veins {
        frequency: 1.6,
        width: 0.025,
        tint: Vector3::new(0.95, 0.82, 0.8),
        seed: 22,
    },
    freckles: Spots {
        frequency: 7.0,
        presence: 0.5,
        radius: (0.15, 0.38),
        tint: Vector3::new(0.55, 0.4, 0.3),
        salt: 23,
    },
    pores: Spots {
        frequency: 30.0,
        presence: 0.3,
        radius: (0.12, 0.25),
        tint: Vector3::new(0.85, 0.8, 0.74),
        salt: 24,
    },
};

/// Skin's paint: finer and busier than the shell's, mostly pores.
const SKIN_PATTERN: SkinPattern = SkinPattern {
    width: 1024,
    clouds: Clouds {
        frequency: 5.0,
        value: 0.1,
        seed: 31,
    },
    veins: Veins {
        frequency: 2.0,
        width: 0.03,
        tint: Vector3::new(0.92, 0.78, 0.76),
        seed: 32,
    },
    freckles: Spots {
        frequency: 9.0,
        presence: 0.4,
        radius: (0.12, 0.3),
        tint: Vector3::new(0.62, 0.48, 0.4),
        salt: 33,
    },
    pores: Spots {
        frequency: 40.0,
        presence: 0.45,
        radius: (0.15, 0.3),
        tint: Vector3::new(0.88, 0.82, 0.78),
        salt: 34,
    },
};

/// A turtle.
#[derive(Deserialize)]
pub struct TurtleDef {
    /// The bed of the water it starts in.
    pub pos: GroundSpot,
    /// How close the player may come before it edges away, m.
    #[serde(default = "TurtleDef::default_flee_range")]
    pub flee_range: f32,
}

impl TurtleDef {
    pub fn default_flee_range() -> f32 {
        2.0
    }

    fn mass() -> f32 {
        (4.0 / 3.0) * PI * COLLIDER_RADIUS.powi(3) * DENSITY
    }
}

impl TurtleDef {
    /// Its materials, one per finish, in the order [`Self::model`] indexes
    /// them: a glaze for the shell painted with freckles and veins
    /// ([`SHELL_PATTERN`]), a softer one for skin painted with pores
    /// ([`SKIN_PATTERN`]), glossy eyes, and gilt for the finial. Bakes the
    /// two patterns' textures.
    pub fn materials(textures: &TextureManager) -> EngineResult<Vec<Material>> {
        let painted = |pattern: &SkinPattern| -> EngineResult<Material> {
            let texture = textures.create_from_rgba(
                pattern.width,
                pattern.height(),
                &pattern.texture(),
                true,
            )?;
            Ok(Material::textured(texture))
        };
        let plain = || Material::coloured(Colour::WHITE);
        Ok(vec![
            painted(&SHELL_PATTERN)?
                .with_finish(GLAZE)
                .with_grain(GLAZE_GRAIN),
            painted(&SKIN_PATTERN)?
                .with_finish(SKIN)
                .with_grain(SKIN_GRAIN),
            plain().with_finish(BEAD),
            plain().with_finish(GILT),
        ])
    }

    /// How it looks, every level, drawn in `materials` (registered from
    /// [`Self::materials`], in order), in its body's frame (+Z forward,
    /// +Y up, the collider's centre at the origin): [`sculpture`].
    pub fn model(materials: &[MaterialId]) -> Model {
        Self::sculpted().model(&materials[..MATERIAL_COUNT], Vector3::zeros())
    }

    /// It sculpted, once a run.
    fn sculpted() -> &'static Sculpted {
        LOOK.get_or_init(|| sculpture().sculpt())
    }
}

/// An ovoid of `shape` in `look`'s colour, bent by `warps` in order, with
/// the slot it is drawn in.
fn ovoid(shape: Ellipsoid, look: (Colour, Slot), warps: &[Warp]) -> (Ovoid, Slot) {
    let (colour, slot) = look;
    let ovoid = warps
        .iter()
        .fold(Ovoid::new(shape, colour), |ovoid, warp| ovoid.warped(*warp));
    (ovoid, slot)
}

/// A creature out of a painted garden rather than a sea: a high pearl
/// dome studded with lapis beads and crowned by a gilt finial that
/// breaks the surface as it swims, a frill of rose lobes round its rim,
/// a cream hood over a slate-blue face that ends in a hooked beak, and
/// long rose-cream flippers that thin to their tips and sweep back. Every
/// part is mottled ([`MOTTLE`]) and shaded where it meets another
/// ([`CONTACT_SHADE`]).
fn sculpture() -> Sculpture {
    let pearl = (Colour::new(0.9, 0.8, 0.64, 1.0), GLAZE_SLOT);
    let rose = (Colour::new(0.86, 0.36, 0.38, 1.0), GLAZE_SLOT);
    let cream = (Colour::new(0.92, 0.7, 0.6, 1.0), SKIN_SLOT);
    let hood = (Colour::new(0.94, 0.86, 0.74, 1.0), SKIN_SLOT);
    let slate = (Colour::new(0.2, 0.3, 0.5, 1.0), GLAZE_SLOT);
    let beak = (Colour::new(0.1, 0.14, 0.26, 1.0), GLAZE_SLOT);
    let lapis = (Colour::new(0.05, 0.08, 0.24, 1.0), GLAZE_SLOT);
    let ink = (Colour::new(0.02, 0.02, 0.03, 1.0), BEAD_SLOT);
    let gold = (Colour::new(1.0, 0.62, 0.18, 1.0), GILT_SLOT);

    let dome = ovoid(
        Ellipsoid::new((0.28, 0.24, 0.35), (0.0, 0.02, 0.0)),
        pearl,
        &[Warp::Lumps {
            frequency: 5.0,
            amplitude: 0.012,
            seed: 3,
        }],
    );
    let forward = Vector3::z();
    let back = -Vector3::z();
    let down = -Vector3::y();
    let mut shapes = vec![
        // A frill round the rim, its edge in lobes.
        ovoid(
            Ellipsoid::new((0.31, 0.06, 0.38), (0.0, 0.0, 0.0)),
            rose,
            &[Warp::Scallop {
                lobes: 14,
                bulge: 0.07,
                lift: 0.015,
            }],
        ),
        ovoid(
            Ellipsoid::new((0.28, 0.07, 0.34), (0.0, -0.03, 0.0)),
            cream,
            &[],
        ),
        // Neck, hood, the face set in its front, and a beak that
        // narrows to a hooked point.
        ovoid(
            Ellipsoid::new((0.07, 0.065, 0.13), (0.0, 0.03, 0.36)).pitched(-0.25),
            cream,
            &[Warp::Taper {
                along: forward,
                tip: 0.75,
            }],
        ),
        // A cowl drawn back to a point behind the head.
        ovoid(
            Ellipsoid::new((0.09, 0.085, 0.13), (0.0, 0.085, 0.46)),
            hood,
            &[
                Warp::Taper {
                    along: back,
                    tip: 0.3,
                },
                Warp::Bend {
                    along: back,
                    toward: Vector3::y(),
                    amount: 0.05,
                },
            ],
        ),
        ovoid(
            Ellipsoid::new((0.07, 0.065, 0.05), (0.0, 0.07, 0.54)),
            slate,
            &[],
        ),
        ovoid(
            Ellipsoid::new((0.036, 0.034, 0.095), (0.0, 0.055, 0.6)).pitched(0.1),
            beak,
            &[
                Warp::Taper {
                    along: forward,
                    tip: 0.4,
                },
                Warp::Bend {
                    along: forward,
                    toward: down,
                    amount: 0.055,
                },
            ],
        ),
        ovoid(
            Ellipsoid::ball(0.013, Vector3::new(0.05, 0.095, 0.56)),
            ink,
            &[],
        ),
        ovoid(
            Ellipsoid::ball(0.013, Vector3::new(-0.05, 0.095, 0.56)),
            ink,
            &[],
        ),
        // The finial: a lapis collar on the crown, a gilt stem, a ball
        // and a point.
        ovoid(
            Ellipsoid::new((0.075, 0.03, 0.075), (0.0, 0.25, 0.0)),
            lapis,
            &[],
        ),
        ovoid(
            Ellipsoid::new((0.016, 0.07, 0.016), (0.0, 0.32, 0.0)),
            gold,
            &[],
        ),
        ovoid(
            Ellipsoid::ball(0.04, Vector3::new(0.0, 0.39, 0.0)),
            gold,
            &[],
        ),
        ovoid(
            Ellipsoid::new((0.009, 0.04, 0.009), (0.0, 0.46, 0.0)),
            gold,
            &[],
        ),
        // A short tail, tapering and drooping.
        ovoid(
            Ellipsoid::new((0.04, 0.025, 0.08), (0.0, -0.01, -0.4)).pitched(0.2),
            cream,
            &[
                Warp::Taper {
                    along: back,
                    tip: 0.2,
                },
                Warp::Bend {
                    along: back,
                    toward: down,
                    amount: 0.02,
                },
            ],
        ),
    ];
    // Flippers that thin to their tips and sweep back.
    for side in [1.0_f32, -1.0] {
        let out = Vector3::x() * side;
        shapes.push(ovoid(
            Ellipsoid::new((0.26, 0.026, 0.08), (0.36 * side, -0.01, 0.2))
                .yawed(0.5 * side)
                .rolled(-0.15 * side),
            cream,
            &[
                Warp::Taper {
                    along: out,
                    tip: 0.55,
                },
                Warp::Bend {
                    along: out,
                    toward: back,
                    amount: 0.07,
                },
            ],
        ));
        shapes.push(ovoid(
            Ellipsoid::new((0.13, 0.022, 0.065), (0.22 * side, -0.02, -0.33)).yawed(-0.7 * side),
            cream,
            &[
                Warp::Taper {
                    along: out,
                    tip: 0.45,
                },
                Warp::Bend {
                    along: out,
                    toward: back,
                    amount: 0.03,
                },
            ],
        ));
    }
    let studs = STUD_RINGS
        .iter()
        .enumerate()
        .flat_map(|(ring, &(elevation, count))| {
            let stagger = if ring % 2 == 0 { 0.0 } else { 0.5 };
            (0..count).map(move |i| (ring, elevation, count, stagger, i))
        })
        .map(|(ring, elevation, count, stagger, i)| {
            let key = (ring * 64 + i) as u32;
            let azimuth = (i as f32 + stagger + STUD_AZIMUTH_SPREAD * scatter(key, 0))
                / count as f32
                * 2.0
                * PI;
            let elevation = elevation + STUD_ELEVATION_SPREAD * scatter(key, 1);
            let radius = STUD_RADIUS * (1.0 + STUD_SIZE_SPREAD * scatter(key, 2));
            let (point, normal) = dome.0.surface_at(azimuth, elevation);
            ovoid(
                Ellipsoid::ball(radius, point - normal * radius * 0.5),
                lapis,
                &[],
            )
        })
        .collect::<Vec<_>>();
    shapes.extend(studs);
    shapes.push(dome);

    let part = shapes
        .into_iter()
        .fold(Part::new(), |part, (shape, slot)| part.shape(shape, slot));
    let part = SLOTS
        .into_iter()
        .fold(part, |part, slot| part.tint(slot, MOTTLE));
    Sculpture::new().part(part).contact_shade(CONTACT_SHADE)
}

impl Spawnable for TurtleDef {
    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(Self::materials(ctx.textures)?
            .into_iter()
            .map(|material| ctx.materials.register(material))
            .collect())
    }

    fn sculpt_looks(&self) {
        Self::sculpted();
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let swimmer = Swimmer {
            mass: Self::mass(),
            yaw_inertia: 0.4 * Self::mass() * COLLIDER_RADIUS * COLLIDER_RADIUS,
            sprint_speed: 1.4,
            cruise_speed: 0.5,
            accel_time: 1.2,
            depth_share: 0.0,
            clearance: 0.3,
            beat_rate: 0.7,
            beat_swing: 0.06,
            beat_phase: 0.0,
            turn_rate: 4.0,
        };
        let Some(start) =
            spawn_point_in_water(world, self.pos, swimmer.depth_share, swimmer.clearance)
        else {
            return Vec::new();
        };
        let model = Arc::new(Self::model(materials));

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
            .with(ModelInstance::new(model))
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
    vec![("turtle", sculpture())]
}
