//! Giant garden fruit: a cherry, a peach, a blackberry, each the size of a
//! barrel, to float on a lake or lie on a lawn.
//!
//! ```text
//!   FruitKind ──parts──▶ SculptedParts ──painted_model──▶ Model
//!   FruitDef ──spawn──▶ WeightedBall: one sphere, floating, stalk up
//! ```
//!
//! `visual_bench fruit` shows them.

use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Entity, World, WorldExt};

use super::shared::weighted_ball::WeightedBall;
use super::{MaterialCtx, Spawnable};
use crate::app::sculpt::{
    painted_model, scatter, Clouds, ContactShade, Ellipsoid, Mottle, SculptedPart, SkinPattern,
    Spots, Veins, Warp,
};
use crate::burst::{Burstable, Juice};
use crate::core::error::EngineResult;
use crate::model::Model;
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{Material, MaterialId, SurfaceFinish};
use crate::rendering::physical_finish::PhysicalSurface;
use crate::resources::textures::TextureManager;
use crate::stains::StainKind;

/// A fruit's flesh: soft, grippy, and light enough, with its hollow, to
/// float with most of it out of the water.
const FLESH: PhysicalSurface = PhysicalSurface {
    restitution: 0.25,
    friction: 0.6,
    density: 600.0,
};

/// A cherry's skin: taut and wet-looking, but short of a mirror, which
/// would cut it in two along the horizon it reflects.
const GLOSS: SurfaceFinish = SurfaceFinish {
    roughness: 0.3,
    metallic: 0.0,
};

/// A drupelet's skin: a soft bloom, so each carries a glint the size of
/// itself and not a pinhead.
const BLOOM: SurfaceFinish = SurfaceFinish {
    roughness: 0.4,
    metallic: 0.0,
};

/// A peach's skin: down, with no highlight to speak of.
const DOWN: SurfaceFinish = SurfaceFinish {
    roughness: 0.9,
    metallic: 0.0,
};

/// Down's microstructure: fine and soft.
const DOWN_GRAIN: GrainSpec = GrainSpec::STONE.with_scale(1.4).with_strength(0.2);

/// Stalks and leaves: matte.
const STALK: SurfaceFinish = SurfaceFinish {
    roughness: 0.85,
    metallic: 0.0,
};

/// Flesh: wet and glossy where it is torn open.
const FLESH_FINISH: SurfaceFinish = SurfaceFinish {
    roughness: 0.25,
    metallic: 0.0,
};

/// How many big pieces a fruit bursts into, and how many small.
const BIG_PIECES: u32 = 4;
const SMALL_PIECES: u32 = 7;

/// A big piece's size against the fruit's radius, as a range, and a small
/// one's.
const BIG_PIECE_SIZE: (f32, f32) = (0.25, 0.45);
const SMALL_PIECE_SIZE: (f32, f32) = (0.1, 0.2);

/// How many petals of torn skin a burst fruit leaves lying open.
const PETALS: u32 = 4;

/// Texels round a fruit's skin pattern.
const PATTERN_WIDTH: u32 = 512;

/// How many materials [`FruitDef::materials`] makes.
const MATERIAL_COUNT: usize = 3;

/// No veins: a fruit's skin has none.
const NO_VEINS: Veins = Veins {
    frequency: 1.0,
    width: 0.0,
    tint: Vector3::new(1.0, 1.0, 1.0),
    seed: 0,
};

/// Rings of drupelets on a blackberry, as elevations above its equator,
/// radians, and the spacing between neighbours round a ring, as a share of
/// the fruit's radius.
const DRUPELET_RINGS: [f32; 7] = [-1.25, -0.85, -0.45, -0.05, 0.35, 0.75, 1.12];
const DRUPELET_SPACING: f32 = 0.36;

/// A drupelet's radius, as a share of the fruit's, and how far one strays
/// from it, as a share of that.
const DRUPELET_RADIUS: f32 = 0.2;
const DRUPELET_SIZE_SPREAD: f32 = 0.18;

/// The share of drupelets still red.
const UNRIPE_SHARE: f32 = 0.1;

/// Which fruit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
pub enum FruitKind {
    /// Deep red and glossy, on a long bent stalk.
    Cherry,
    /// Downy rose and gold, cleft down one side, with a leaf.
    Peach,
    /// A cluster of black drupelets, a few still red, under a green calyx.
    Blackberry,
}

impl FruitKind {
    /// Every kind, for tools that show them all.
    pub const ALL: [FruitKind; 3] = [FruitKind::Cherry, FruitKind::Peach, FruitKind::Blackberry];

    /// Its skin's finish and grain.
    fn skin(self) -> (SurfaceFinish, GrainSpec) {
        match self {
            FruitKind::Cherry => (GLOSS, GrainSpec::NONE),
            FruitKind::Blackberry => (BLOOM, GrainSpec::NONE),
            FruitKind::Peach => (DOWN, DOWN_GRAIN),
        }
    }

    /// The pattern painted on its skin. Frequencies are per radius of the
    /// part painted, so the same pattern serves a fruit of any size.
    fn pattern(self) -> SkinPattern {
        let none = Spots {
            frequency: 1.0,
            presence: 0.0,
            radius: (0.1, 0.1),
            tint: Vector3::new(1.0, 1.0, 1.0),
            salt: 0,
        };
        match self {
            // Pale lenticels and a little cloud under the shine.
            FruitKind::Cherry => SkinPattern {
                width: PATTERN_WIDTH,
                clouds: Clouds {
                    frequency: 3.0,
                    value: 0.14,
                    seed: 41,
                },
                veins: NO_VEINS,
                freckles: none,
                pores: Spots {
                    frequency: 22.0,
                    presence: 0.3,
                    radius: (0.1, 0.2),
                    tint: Vector3::new(1.5, 1.25, 1.1),
                    salt: 42,
                },
            },
            // A blush in broad soft patches, and red freckles over it.
            FruitKind::Peach => SkinPattern {
                width: PATTERN_WIDTH,
                clouds: Clouds {
                    frequency: 2.5,
                    value: 0.1,
                    seed: 51,
                },
                veins: NO_VEINS,
                freckles: Spots {
                    frequency: 1.7,
                    presence: 0.6,
                    radius: (0.55, 0.95),
                    tint: Vector3::new(0.95, 0.5, 0.55),
                    salt: 52,
                },
                pores: Spots {
                    frequency: 13.0,
                    presence: 0.5,
                    radius: (0.15, 0.35),
                    tint: Vector3::new(0.86, 0.6, 0.56),
                    salt: 53,
                },
            },
            FruitKind::Blackberry => SkinPattern {
                width: PATTERN_WIDTH,
                clouds: Clouds {
                    frequency: 2.0,
                    value: 0.2,
                    seed: 61,
                },
                veins: NO_VEINS,
                freckles: none,
                pores: none,
            },
        }
    }

    /// Patches over the whole fruit, of radius `radius`: a peach's blush is
    /// this, a cherry's is only a little unevenness.
    /// The stain its juice leaves.
    fn stain(self) -> StainKind {
        match self {
            FruitKind::Cherry => StainKind::Cherry,
            FruitKind::Peach => StainKind::Peach,
            FruitKind::Blackberry => StainKind::Blackberry,
        }
    }

    /// Its flesh's colour, linear: what its pieces are.
    fn flesh(self) -> Vector3<f32> {
        match self {
            FruitKind::Cherry => Vector3::new(0.3, 0.012, 0.03),
            FruitKind::Peach => Vector3::new(0.85, 0.45, 0.12),
            FruitKind::Blackberry => Vector3::new(0.1, 0.01, 0.08),
        }
    }

    /// Its flesh as a part is painted: its colour, in the flesh material.
    fn flesh_look(self, looks: Looks) -> (Colour, MaterialId) {
        let flesh = self.flesh();
        (Colour::new(flesh.x, flesh.y, flesh.z, 1.0), looks.flesh)
    }

    /// Its juice in the air, linear: darker and clearer than its flesh.
    fn juice(self) -> Vector3<f32> {
        match self {
            FruitKind::Cherry => Vector3::new(0.18, 0.005, 0.015),
            FruitKind::Peach => Vector3::new(0.45, 0.22, 0.05),
            FruitKind::Blackberry => Vector3::new(0.07, 0.006, 0.05),
        }
    }

    /// Its skin's vertex colour, as its whole body is painted.
    fn skin_colour(self) -> Colour {
        match self {
            FruitKind::Cherry => Colour::new(0.36, 0.014, 0.03, 1.0),
            FruitKind::Peach => Colour::new(0.86, 0.44, 0.26, 1.0),
            FruitKind::Blackberry => Colour::new(0.035, 0.015, 0.07, 1.0),
        }
    }

    fn mottle(self, radius: f32) -> Mottle {
        let (frequency, value, warmth) = match self {
            FruitKind::Cherry => (2.0, 0.22, 0.1),
            FruitKind::Peach => (1.3, 0.16, 0.34),
            FruitKind::Blackberry => (2.5, 0.2, 0.1),
        };
        Mottle {
            frequency: frequency / radius,
            value,
            warmth,
            seed: 7,
        }
    }
}

/// A giant fruit. `pos` is its centre.
#[derive(Deserialize)]
pub struct FruitDef {
    pub pos: (f32, f32, f32),
    pub kind: FruitKind,
    /// Radius of the sphere it collides as, m.
    #[serde(default = "FruitDef::default_radius")]
    pub radius: f32,
}

impl FruitDef {
    pub fn default_radius() -> f32 {
        0.5
    }

    /// A `kind` of fruit's materials, in the order [`Self::model`] indexes
    /// them: its skin, painted with its pattern, a matte one for stalk and
    /// leaf, and a glossy one for its flesh. Bakes the pattern's texture.
    pub fn materials(kind: FruitKind, textures: &TextureManager) -> EngineResult<Vec<Material>> {
        let pattern = kind.pattern();
        let texture =
            textures.create_from_rgba(pattern.width, pattern.height(), &pattern.texture(), true)?;
        let (finish, grain) = kind.skin();
        Ok(vec![
            Material::textured(texture)
                .with_finish(finish)
                .with_grain(grain),
            Material::coloured(Colour::WHITE).with_finish(STALK),
            Material::coloured(Colour::WHITE).with_finish(FLESH_FINISH),
        ])
    }

    /// How a `kind` of fruit of `radius` looks, drawn in `materials`
    /// (registered from [`Self::materials`], in order), round its centre
    /// with its stalk up.
    pub fn model(kind: FruitKind, radius: f32, materials: &[MaterialId]) -> Model {
        let looks = Looks::from(materials);
        let parts = match kind {
            FruitKind::Cherry => cherry(radius, looks),
            FruitKind::Peach => peach(radius, looks),
            FruitKind::Blackberry => blackberry(radius, looks),
        };
        let shade = ContactShade {
            reach: 0.12 * radius,
            depth: 0.65,
            floor: 0.3,
        };
        painted_model(&parts, &kind.mottle(radius), &shade)
    }
}

/// A fruit's materials.
#[derive(Clone, Copy)]
struct Looks {
    skin: MaterialId,
    stalk: MaterialId,
    flesh: MaterialId,
}

impl Looks {
    /// Its materials, in the order [`FruitDef::materials`] makes them.
    fn from(materials: &[MaterialId]) -> Self {
        Self {
            skin: materials[0],
            stalk: materials[1],
            flesh: materials[2],
        }
    }

    /// Stalk wood and leaf green.
    fn wood(self) -> (Colour, MaterialId) {
        (Colour::new(0.24, 0.25, 0.07, 1.0), self.stalk)
    }

    fn leaf(self) -> (Colour, MaterialId) {
        (Colour::new(0.17, 0.33, 0.07, 1.0), self.stalk)
    }
}

/// A point `(x, y, z)` in shares of `radius`.
fn at(radius: f32, x: f32, y: f32, z: f32) -> (f32, f32, f32) {
    (x * radius, y * radius, z * radius)
}

/// A cherry: heart-shaped, narrowing to its tip, with a faint seam down
/// one side and a dimple where a long bent stalk leaves it.
fn cherry(r: f32, looks: Looks) -> Vec<SculptedPart> {
    let red = (FruitKind::Cherry.skin_colour(), looks.skin);
    let up = Vector3::y();
    vec![
        SculptedPart::new(Ellipsoid::new(at(r, 0.97, 1.0, 0.97), (0.0, 0.0, 0.0)), red)
            .warped(Warp::Taper {
                along: -up,
                tip: 0.8,
            })
            .warped(Warp::Cleft {
                pole: up,
                side: Vector3::z(),
                width: 0.3,
                depth: 0.04,
            })
            .warped(Warp::Dimple {
                at: up,
                width: 0.3,
                depth: 0.17 * r,
            })
            .warped(Warp::Lumps {
                frequency: 1.6 / r,
                amplitude: 0.02 * r,
                seed: 5,
            }),
        SculptedPart::new(
            Ellipsoid::new(at(r, 0.035, 0.46, 0.035), at(r, 0.0, 1.25, 0.0)),
            looks.wood(),
        )
        .warped(Warp::Bend {
            along: up,
            toward: Vector3::x(),
            amount: 0.3 * r,
        }),
        // The knuckle it was picked at.
        SculptedPart::new(
            Ellipsoid::new(at(r, 0.075, 0.05, 0.06), at(r, 0.3, 1.7, 0.0)),
            looks.wood(),
        ),
    ]
}

/// A peach: cleft down one side, dimpled at the top, with a stub of stalk
/// and one leaf.
fn peach(r: f32, looks: Looks) -> Vec<SculptedPart> {
    let rose = (FruitKind::Peach.skin_colour(), looks.skin);
    let up = Vector3::y();
    let forward = Vector3::z();
    vec![
        SculptedPart::new(Ellipsoid::new(at(r, 1.0, 0.92, 1.0), (0.0, 0.0, 0.0)), rose)
            .warped(Warp::Cleft {
                pole: up,
                side: forward,
                width: 0.24,
                depth: 0.09,
            })
            .warped(Warp::Dimple {
                at: up,
                width: 0.34,
                depth: 0.15 * r,
            })
            .warped(Warp::Lumps {
                frequency: 1.2 / r,
                amplitude: 0.025 * r,
                seed: 9,
            }),
        SculptedPart::new(
            Ellipsoid::new(at(r, 0.05, 0.13, 0.05), at(r, 0.0, 0.86, 0.0)),
            looks.wood(),
        ),
        SculptedPart::new(
            Ellipsoid::new(at(r, 0.2, 0.03, 0.4), at(r, 0.05, 1.0, -0.36))
                .yawed(2.9)
                .pitched(-0.35),
            looks.leaf(),
        )
        .warped(Warp::Taper {
            along: forward,
            tip: 0.12,
        })
        .warped(Warp::Bend {
            along: forward,
            toward: -up,
            amount: 0.1 * r,
        }),
    ]
}

/// A blackberry: drupelets in rings round a core that narrows to its tip,
/// under a calyx of five sepals and a stub of stalk.
fn blackberry(r: f32, looks: Looks) -> Vec<SculptedPart> {
    let black = FruitKind::Blackberry.skin_colour();
    let unripe = Colour::new(0.2, 0.012, 0.04, 1.0);
    let core = SculptedPart::new(
        Ellipsoid::new(at(r, 0.78, 0.84, 0.78), at(r, 0.0, -0.04, 0.0)),
        (black, looks.skin),
    )
    .warped(Warp::Taper {
        along: -Vector3::y(),
        tip: 0.7,
    });

    let mut parts = Vec::new();
    for (ring, &elevation) in DRUPELET_RINGS.iter().enumerate() {
        let round = TAU * 0.78 * elevation.cos();
        let count = ((round / DRUPELET_SPACING).round() as usize).max(3);
        let stagger = if ring % 2 == 0 { 0.0 } else { 0.5 };
        for i in 0..count {
            let key = (ring * 64 + i) as u32;
            let azimuth = (i as f32 + stagger + 0.2 * scatter(key, 0)) / count as f32 * TAU;
            let (point, normal) = core.surface_at(azimuth, elevation + 0.05 * scatter(key, 1));
            let radius = DRUPELET_RADIUS * r * (1.0 + DRUPELET_SIZE_SPREAD * scatter(key, 2));
            let colour = if scatter(key, 3) * 0.5 + 0.5 < UNRIPE_SHARE {
                unripe
            } else {
                black
            };
            parts.push(SculptedPart::new(
                Ellipsoid::ball(radius, point - normal * radius * 0.2),
                (colour, looks.skin),
            ));
        }
    }
    // One at the tip, where the rings close.
    let (tip, _) = core.surface_at(0.0, -FRAC_PI_2);
    parts.push(SculptedPart::new(
        Ellipsoid::ball(DRUPELET_RADIUS * r, tip),
        (black, looks.skin),
    ));

    for i in 0..5 {
        let azimuth = i as f32 / 5.0 * TAU;
        let out = Vector3::new(azimuth.sin(), 0.0, azimuth.cos());
        let centre = out * 0.24 * r + Vector3::y() * 0.9 * r;
        parts.push(
            SculptedPart::new(
                Ellipsoid::new(at(r, 0.1, 0.025, 0.24), (centre.x, centre.y, centre.z))
                    .yawed(azimuth)
                    .pitched(0.3),
                looks.leaf(),
            )
            .warped(Warp::Taper {
                along: Vector3::z(),
                tip: 0.15,
            }),
        );
    }
    parts.push(SculptedPart::new(
        Ellipsoid::new(at(r, 0.05, 0.16, 0.05), at(r, 0.0, 1.02, 0.0)),
        looks.wood(),
    ));
    parts.push(core);
    parts
}

impl FruitDef {
    /// What a `kind` of fruit of `radius` bursts into, drawn in `materials`
    /// (registered from [`Self::materials`], in order).
    pub fn juice(kind: FruitKind, radius: f32, materials: &[MaterialId]) -> Juice {
        let looks = Looks::from(materials);
        let shade = ContactShade {
            reach: 0.05 * radius,
            depth: 0.5,
            floor: 0.4,
        };
        let mottle = kind.mottle(radius);
        let pieces = (0..BIG_PIECES + SMALL_PIECES)
            .map(|i| {
                let size = if i < BIG_PIECES {
                    BIG_PIECE_SIZE
                } else {
                    SMALL_PIECE_SIZE
                };
                Arc::new(painted_model(
                    &piece(kind, radius, size, looks, i),
                    &mottle,
                    &shade,
                ))
            })
            .collect();
        Juice {
            stain: kind.stain(),
            spray: kind.juice(),
            pieces,
            remains: Arc::new(painted_model(
                &remains(kind, radius, looks),
                &mottle,
                &shade,
            )),
        }
    }
}

/// The `i`th piece a fruit of `radius` bursts into, of a size in `size`
/// (shares of the radius): a lump of flesh with a curl of skin on its back,
/// or for a blackberry a cluster of drupelets on a scrap of core, turned
/// every which way.
fn piece(
    kind: FruitKind,
    radius: f32,
    size: (f32, f32),
    looks: Looks,
    i: u32,
) -> Vec<SculptedPart> {
    let key = 0x5eed + i * 17;
    let share = 0.5 + 0.5 * scatter(key, 0);
    let s = radius * (size.0 + (size.1 - size.0) * share);
    let turn = |part: Ellipsoid| {
        part.yawed(scatter(key, 1) * PI)
            .pitched(scatter(key, 2) * PI)
            .rolled(scatter(key, 3) * PI)
    };
    let lump = SculptedPart::new(
        turn(Ellipsoid::new((s, 0.65 * s, 0.85 * s), (0.0, 0.0, 0.0))),
        kind.flesh_look(looks),
    )
    .warped(Warp::Lumps {
        frequency: 2.5 / s,
        amplitude: 0.2 * s,
        seed: key,
    });
    if kind == FruitKind::Blackberry {
        let drupelets = 3 + (0.5 + 0.5 * scatter(key, 4)) as u32 * 3;
        let mut parts = vec![lump];
        for d in 0..drupelets {
            let around = d as f32 / drupelets as f32 * TAU + scatter(key + d, 5);
            let at = Vector3::new(around.cos() * 0.6 * s, 0.45 * s, around.sin() * 0.6 * s);
            parts.push(SculptedPart::new(
                turn(Ellipsoid::ball(0.45 * s, at)),
                (kind.skin_colour(), looks.skin),
            ));
        }
        return parts;
    }
    vec![
        lump,
        SculptedPart::new(
            turn(Ellipsoid::new(
                (1.05 * s, 0.22 * s, 0.95 * s),
                (0.0, 0.5 * s, 0.0),
            )),
            (kind.skin_colour(), looks.skin),
        )
        .warped(Warp::Bend {
            along: Vector3::x(),
            toward: -Vector3::y(),
            amount: 0.3 * s,
        }),
    ]
}

/// What a fruit of `radius` leaves where it burst, lying on the ground
/// (its frame's y up): a glossy heap of flesh with a few torn, cupped
/// petals of skin of no two sizes lying open round it, flesh side up, and
/// a cherry's stalk beside them.
fn remains(kind: FruitKind, r: f32, looks: Looks) -> Vec<SculptedPart> {
    let mut parts = vec![SculptedPart::new(
        Ellipsoid::new(at(r, 0.5, 0.3, 0.45), at(r, 0.0, 0.12, 0.0)),
        kind.flesh_look(looks),
    )
    .warped(Warp::Lumps {
        frequency: 3.0 / r,
        amplitude: 0.06 * r,
        seed: 0xbe7a,
    })];
    for i in 0..PETALS {
        let key = 0xfe7a1 + i * 13;
        // Torn, not cut: no two the same size, spaced unevenly, each lying
        // a little askew.
        let turn = (i as f32 + 0.45 * scatter(key, 0)) / PETALS as f32 * TAU;
        let size = 1.15 + 0.45 * scatter(key, 2);
        let out = Vector3::new(turn.cos(), 0.0, turn.sin()) * (0.45 + 0.15 * scatter(key, 1)) * r;
        let skew = 0.5 * scatter(key, 3);
        let skin = Ellipsoid::new(
            at(r, 0.36 * size, 0.06, 0.22 * size),
            (out.x, 0.04 * r, out.z),
        )
        .yawed(-turn + skew)
        .rolled(0.25 * scatter(key, 4));
        let lining = Ellipsoid::new(
            at(r, 0.3 * size, 0.04, 0.18 * size),
            (out.x, 0.07 * r, out.z),
        )
        .yawed(-turn + skew)
        .rolled(0.25 * scatter(key, 4));
        // The petal's tip curls up off the ground, as torn skin does.
        let curl = Warp::Bend {
            along: Vector3::new(turn.cos(), 0.0, turn.sin()),
            toward: Vector3::y(),
            amount: 0.25 * r,
        };
        parts.push(
            SculptedPart::new(skin, (kind.skin_colour(), looks.skin))
                .warped(curl)
                .warped(Warp::Lumps {
                    frequency: 5.0 / r,
                    amplitude: 0.03 * r,
                    seed: key + 1,
                }),
        );
        parts.push(
            SculptedPart::new(lining, kind.flesh_look(looks))
                .warped(curl)
                .warped(Warp::Lumps {
                    frequency: 4.0 / r,
                    amplitude: 0.015 * r,
                    seed: key,
                }),
        );
    }
    if kind == FruitKind::Cherry {
        parts.push(
            SculptedPart::new(
                Ellipsoid::new(at(r, 0.035, 0.46, 0.035), at(r, 0.95, 0.04, 0.3))
                    .pitched(FRAC_PI_2),
                looks.wood(),
            )
            .warped(Warp::Bend {
                along: Vector3::z(),
                toward: Vector3::x(),
                amount: 0.2 * r,
            }),
        );
    }
    parts
}

impl Spawnable for FruitDef {
    fn validate(&self) -> Result<(), String> {
        if self.radius > 0.0 {
            Ok(())
        } else {
            Err(format!(
                "a fruit's radius must be positive, not {}",
                self.radius
            ))
        }
    }

    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        Ok(Self::materials(self.kind, ctx.textures)?
            .into_iter()
            .map(|material| ctx.materials.register(material))
            .collect())
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let ball = WeightedBall {
            radius: self.radius,
            surface: FLESH,
        };
        let centre = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        let fruit = ball.spawn(
            world,
            centre,
            Self::model(self.kind, self.radius, materials),
        );
        let burstable = Burstable::new(Self::juice(self.kind, self.radius, materials), self.radius);
        let _ = world.write_storage::<Burstable>().insert(fruit, burstable);
        vec![fruit]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::burst::{Blow, BurstThresholds, Rind, Verdict};
    use crate::debug::DebugLines;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::{PhysicsWorld, SequentialStepper, Stepper};

    const FRAME: f32 = 1.0 / 60.0;

    /// The worst a fruit of the default radius dropped from `height` (its
    /// underside above flat ground) comes to, over the seconds it takes to
    /// land and settle.
    fn dropped(height: f32) -> Verdict {
        let radius = FruitDef::default_radius();
        let ball = WeightedBall {
            radius,
            surface: FLESH,
        };
        let mut world = PhysicsWorld::default();
        let (body, _) = ball.create_body(&mut world, Point3::new(0.0, radius + height, 0.0));
        world.wake_body(body);
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let ground = FlatQuadGeometry::new(20.0);
        let mut debug = DebugLines::default();
        let thresholds = BurstThresholds::default();
        let mut worst = Verdict::Holds;
        for _ in 0..(3.0 / FRAME) as usize {
            stepper.step(&mut world, FRAME, &ground, &[], &[], &mut debug);
            if let Some(blow) = Blow::hardest(&world, body, &thresholds) {
                match blow.verdict(&Rind::Whole, &thresholds) {
                    Verdict::Bursts => return Verdict::Bursts,
                    Verdict::Splits => worst = Verdict::Splits,
                    Verdict::Holds => {}
                }
            }
        }
        worst
    }

    #[test]
    fn a_fruit_set_down_holds() {
        assert_eq!(dropped(0.3), Verdict::Holds);
    }

    #[test]
    fn a_fruit_dropped_off_a_low_wall_splits() {
        assert_eq!(dropped(2.0), Verdict::Splits);
    }

    #[test]
    fn a_fruit_dropped_off_a_terrace_bursts() {
        assert_eq!(dropped(5.0), Verdict::Bursts);
    }

    #[test]
    fn every_kind_bursts_into_pieces_and_leaves_its_own_stain() {
        let materials = [MaterialId(0); MATERIAL_COUNT];
        for kind in FruitKind::ALL {
            let juice = FruitDef::juice(kind, 0.5, &materials);
            assert_eq!(juice.pieces.len(), (BIG_PIECES + SMALL_PIECES) as usize);
            assert_eq!(juice.stain, kind.stain());
        }
    }
}
