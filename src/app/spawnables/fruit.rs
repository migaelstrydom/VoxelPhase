//! Giant garden fruit: a cherry, a peach, a blackberry, each the size of a
//! barrel, to float on a lake or lie on a lawn.
//!
//! ```text
//!   FruitKind ──sculpture──▶ Sculpture (ovoids, mottled, shaded where they
//!                            meet) ──sculpt, once a kind and size──▶ Model
//!   FruitDef ──spawn──▶ WeightedBall: one sphere, floating, stalk up
//! ```
//!
//! Each is drawn down to the ball's underside, so that it neither floats
//! over the ground nor sinks into it at rest. Its stalk and leaves touch
//! nothing: they are soft, and the ball comes to rest with them in the air.
//!
//! One may hold a solid (`FruitDef::holds`), which goes with it until it
//! bursts (`objective::Enclosed`), and sparks circle it until then
//! (`objective::Attendant`). Size is a fruit's armour against a
//! grenade, so a big one has to be rolled or dropped to get at it.
//!
//! `visual_bench fruit` shows them.

use std::f32::consts::{FRAC_PI_2, TAU};
use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector3};
use serde::Deserialize;
use specs::{Entity, World, WorldExt};

use super::platonic_solid::PlatonicSolidDef;
use super::shared::juicy::JuicyLooks;
use super::shared::weighted_ball::WeightedBall;
use super::{MaterialCtx, Spawnable};
use crate::burst::{BurstThresholds, Burstable, Juice};
use crate::core::error::EngineResult;
use crate::geometry::PlatonicSolid;
use crate::model::Model;
use crate::objective::{Attendant, Enclosed};
use crate::rendering::colour::Colour;
use crate::rendering::grain::GrainSpec;
use crate::rendering::material::{Emission, Material, MaterialId, SurfaceFinish};
use crate::rendering::physical_finish::PhysicalSurface;
use crate::resources::textures::TextureManager;
use crate::sculpture::{
    millimetres, Clouds, ContactShade, Mottle, Part, SculptCache, Sculpted, Sculpture, SkinPattern,
    Slot, Spots, Veins,
};
use crate::shape::{Ellipsoid, Ovoid, Warp};
use crate::stains::StainKind;
use crate::utils::noise::scatter;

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

/// Light come through a peach's flesh: gold turned to amber on the way,
/// brightest where it comes straight at the eye through its middle.
const LIT_FLESH: Emission = Emission {
    colour: Colour::new(1.0, 0.5, 0.12, 1.0),
    strength: 2.1,
    rim_strength: -1.0,
    rim_power: 0.4,
};

/// How hard a knock bursts a glowing peach, m/s: riper than other fruit, so
/// that a trench stops one rolling down a slope hard enough, and a bend in
/// the slope does not.
const RIPE_BURST: f32 = 4.5;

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

/// Texels round a fruit's skin pattern.
const PATTERN_WIDTH: u32 = 512;

/// How many materials [`FruitDef::materials`] makes.
const MATERIAL_COUNT: usize = 3;

/// The slots of a fruit's look, in [`FruitDef::materials`]' order: its
/// painted skin, its stalk and leaves, and its flesh (only its burst's
/// pieces show it).
const SKIN_SLOT: Slot = Slot(0);
const STALK_SLOT: Slot = Slot(1);
const FLESH_SLOT: Slot = Slot(2);

/// Fruit sculpted, by kind and radius in millimetres.
static SCULPTED: LazyLock<SculptCache<(FruitKind, i32)>> = LazyLock::new(SculptCache::new);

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
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Deserialize)]
pub enum FruitKind {
    /// Deep red and glossy, on a long bent stalk.
    Cherry,
    /// Downy rose and gold, cleft down one side, with a leaf.
    Peach,
    /// A peach lit from within, by a solid it holds, and so ripe that a
    /// lesser knock bursts it.
    GlowingPeach,
    /// A cluster of black drupelets, a few still red, under a green calyx.
    Blackberry,
}

impl FruitKind {
    /// Every kind, for tools that show them all.
    pub const ALL: [FruitKind; 4] = [
        FruitKind::Cherry,
        FruitKind::Peach,
        FruitKind::GlowingPeach,
        FruitKind::Blackberry,
    ];

    /// Its name in the sculpture catalogue, and its burst's pieces'.
    fn names(self) -> (&'static str, &'static str) {
        match self {
            FruitKind::Cherry => ("fruit_cherry", "fruit_cherry_piece"),
            FruitKind::Peach => ("fruit_peach", "fruit_peach_piece"),
            FruitKind::GlowingPeach => ("fruit_glowing_peach", "fruit_glowing_peach_piece"),
            FruitKind::Blackberry => ("fruit_blackberry", "fruit_blackberry_piece"),
        }
    }

    /// Its skin's finish and grain.
    fn skin_finish(self) -> (SurfaceFinish, GrainSpec) {
        match self {
            FruitKind::Cherry => (GLOSS, GrainSpec::NONE),
            FruitKind::Blackberry => (BLOOM, GrainSpec::NONE),
            FruitKind::Peach | FruitKind::GlowingPeach => (DOWN, DOWN_GRAIN),
        }
    }

    /// The light its skin gives of itself.
    fn emission(self) -> Emission {
        match self {
            FruitKind::GlowingPeach => LIT_FLESH,
            FruitKind::Cherry | FruitKind::Peach | FruitKind::Blackberry => Emission::NONE,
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
            FruitKind::Peach | FruitKind::GlowingPeach => SkinPattern {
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
    /// How hard a knock or a blast splits and bursts it.
    fn thresholds(self) -> BurstThresholds {
        match self {
            FruitKind::GlowingPeach => BurstThresholds {
                burst: RIPE_BURST,
                ..BurstThresholds::default()
            },
            FruitKind::Cherry | FruitKind::Peach | FruitKind::Blackberry => {
                BurstThresholds::default()
            }
        }
    }

    /// The stain its juice leaves.
    fn stain(self) -> StainKind {
        match self {
            FruitKind::Cherry => StainKind::Cherry,
            FruitKind::Peach | FruitKind::GlowingPeach => StainKind::Peach,
            FruitKind::Blackberry => StainKind::Blackberry,
        }
    }

    /// Its flesh's colour, linear: what its pieces are.
    fn flesh(self) -> Vector3<f32> {
        match self {
            FruitKind::Cherry => Vector3::new(0.3, 0.012, 0.03),
            FruitKind::Peach | FruitKind::GlowingPeach => Vector3::new(0.85, 0.45, 0.12),
            FruitKind::Blackberry => Vector3::new(0.1, 0.01, 0.08),
        }
    }

    /// Its flesh as a piece is painted: its colour, in the flesh material.
    fn flesh_look(self, material: MaterialId) -> (Colour, MaterialId) {
        let flesh = self.flesh();
        (Colour::new(flesh.x, flesh.y, flesh.z, 1.0), material)
    }

    /// Its juice in the air, linear: darker and clearer than its flesh.
    fn juice(self) -> Vector3<f32> {
        match self {
            FruitKind::Cherry => Vector3::new(0.18, 0.005, 0.015),
            FruitKind::Peach | FruitKind::GlowingPeach => Vector3::new(0.45, 0.22, 0.05),
            FruitKind::Blackberry => Vector3::new(0.07, 0.006, 0.05),
        }
    }

    /// Its skin's vertex colour, as its whole body is painted.
    fn skin_colour(self) -> Colour {
        match self {
            FruitKind::Cherry => Colour::new(0.36, 0.014, 0.03, 1.0),
            FruitKind::Peach => Colour::new(0.86, 0.44, 0.26, 1.0),
            // Ripe and deep, so that most of its light is its own.
            FruitKind::GlowingPeach => Colour::new(0.72, 0.13, 0.1, 1.0),
            FruitKind::Blackberry => Colour::new(0.035, 0.015, 0.07, 1.0),
        }
    }

    /// How a fruit of `radius` drawn in `materials` looks when it bursts.
    fn juicy_looks(self, radius: f32, materials: &[MaterialId]) -> JuicyLooks {
        JuicyLooks {
            skin: (self.skin_colour(), materials[SKIN_SLOT.0]),
            flesh: self.flesh_look(materials[FLESH_SLOT.0]),
            beaded: self == FruitKind::Blackberry,
            mottle: self.mottle(radius),
            stain: self.stain(),
            spray: self.juice(),
        }
    }

    fn mottle(self, radius: f32) -> Mottle {
        let (frequency, value, warmth) = match self {
            FruitKind::Cherry => (2.0, 0.22, 0.1),
            FruitKind::Peach | FruitKind::GlowingPeach => (1.3, 0.16, 0.34),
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
    /// The solid shut inside it, let out where it bursts.
    #[serde(default)]
    pub holds: Option<PlatonicSolid>,
}

impl FruitDef {
    /// The solid it holds, at its middle.
    fn held(&self) -> Option<PlatonicSolidDef> {
        self.holds.map(|kind| PlatonicSolidDef {
            pos: self.pos,
            kind,
        })
    }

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
        let (finish, grain) = kind.skin_finish();
        Ok(vec![
            Material::textured(texture)
                .with_finish(finish)
                .with_grain(grain)
                .with_emission(kind.emission()),
            Material::coloured(Colour::WHITE).with_finish(STALK),
            Material::coloured(Colour::WHITE).with_finish(FLESH_FINISH),
        ])
    }

    /// How a `kind` of fruit of `radius` looks, drawn in `materials`
    /// (registered from [`Self::materials`], in order), round its centre
    /// with its stalk up.
    pub fn model(kind: FruitKind, radius: f32, materials: &[MaterialId]) -> Model {
        Self::sculpted(kind, radius).model(materials, Vector3::zeros())
    }

    /// A `kind` of fruit of `radius` sculpted, once a run for each.
    fn sculpted(kind: FruitKind, radius: f32) -> Arc<Sculpted> {
        SCULPTED.get((kind, millimetres(radius)), || sculpture(kind, radius))
    }
}

/// A `kind` of fruit of `radius`, round its centre with its stalk up: its
/// parts mottled, and shaded where they meet.
fn sculpture(kind: FruitKind, radius: f32) -> Sculpture {
    let Shapes { skin, stalk } = match kind {
        FruitKind::Cherry => cherry(radius),
        FruitKind::Peach | FruitKind::GlowingPeach => peach(radius, kind.skin_colour()),
        FruitKind::Blackberry => blackberry(radius),
    };
    let mottle = kind.mottle(radius);
    let part = skin
        .into_iter()
        .map(|ovoid| (ovoid, SKIN_SLOT))
        .chain(stalk.into_iter().map(|ovoid| (ovoid, STALK_SLOT)))
        .fold(Part::new(), |part, (ovoid, slot)| part.shape(ovoid, slot))
        .tint(SKIN_SLOT, mottle)
        .tint(STALK_SLOT, mottle);
    Sculpture::new().part(part).contact_shade(ContactShade {
        reach: 0.12 * radius,
        depth: 0.65,
        floor: 0.3,
    })
}

/// A fruit's shapes: its skin's, and its stalk's and leaves'.
struct Shapes {
    skin: Vec<Ovoid>,
    stalk: Vec<Ovoid>,
}

/// Stalk wood and leaf green.
const WOOD: Colour = Colour::new(0.24, 0.25, 0.07, 1.0);
const LEAF: Colour = Colour::new(0.17, 0.33, 0.07, 1.0);

/// A point `(x, y, z)` in shares of `radius`.
fn at(radius: f32, x: f32, y: f32, z: f32) -> (f32, f32, f32) {
    (x * radius, y * radius, z * radius)
}

/// A cherry: heart-shaped, narrowing to its tip, with a faint seam down
/// one side and a dimple where a long bent stalk leaves it.
fn cherry(r: f32) -> Shapes {
    let red = FruitKind::Cherry.skin_colour();
    let up = Vector3::y();
    let skin = vec![
        Ovoid::new(Ellipsoid::new(at(r, 0.97, 1.0, 0.97), (0.0, 0.0, 0.0)), red)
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
    ];
    let stalk = vec![
        Ovoid::new(
            Ellipsoid::new(at(r, 0.035, 0.46, 0.035), at(r, 0.0, 1.25, 0.0)),
            WOOD,
        )
        .warped(Warp::Bend {
            along: up,
            toward: Vector3::x(),
            amount: 0.3 * r,
        }),
        // The knuckle it was picked at.
        Ovoid::new(
            Ellipsoid::new(at(r, 0.075, 0.05, 0.06), at(r, 0.3, 1.7, 0.0)),
            WOOD,
        ),
    ];
    Shapes { skin, stalk }
}

/// A peach: cleft down one side, dimpled at the top, with a stub of stalk
/// and one leaf.
fn peach(r: f32, rose: Colour) -> Shapes {
    let up = Vector3::y();
    let forward = Vector3::z();
    let skin = vec![
        // Flat across its shoulders, and down to the ball's underside.
        Ovoid::new(
            Ellipsoid::new(at(r, 1.0, 0.96, 1.0), at(r, 0.0, -0.04, 0.0)),
            rose,
        )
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
    ];
    let stalk = vec![
        Ovoid::new(
            Ellipsoid::new(at(r, 0.05, 0.13, 0.05), at(r, 0.0, 0.86, 0.0)),
            WOOD,
        ),
        Ovoid::new(
            Ellipsoid::new(at(r, 0.2, 0.03, 0.4), at(r, 0.05, 1.0, -0.36))
                .yawed(2.9)
                .pitched(-0.35),
            LEAF,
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
    ];
    Shapes { skin, stalk }
}

/// A blackberry: drupelets in rings round a core that narrows to its tip,
/// under a calyx of five sepals and a stub of stalk.
fn blackberry(r: f32) -> Shapes {
    let black = FruitKind::Blackberry.skin_colour();
    let unripe = Colour::new(0.2, 0.012, 0.04, 1.0);
    let core = Ovoid::new(
        Ellipsoid::new(at(r, 0.78, 0.84, 0.78), at(r, 0.0, -0.04, 0.0)),
        black,
    )
    .warped(Warp::Taper {
        along: -Vector3::y(),
        tip: 0.7,
    });

    let mut skin = Vec::new();
    let mut stalk = Vec::new();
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
            skin.push(Ovoid::new(
                Ellipsoid::ball(radius, point - normal * radius * 0.2),
                colour,
            ));
        }
    }
    // One at the tip, where the rings close, sunk in its core as far as the
    // ball's underside.
    let (tip, _) = core.surface_at(0.0, -FRAC_PI_2);
    let tip = Vector3::new(tip.x, (DRUPELET_RADIUS - 1.0) * r, tip.z);
    skin.push(Ovoid::new(Ellipsoid::ball(DRUPELET_RADIUS * r, tip), black));

    for i in 0..5 {
        let azimuth = i as f32 / 5.0 * TAU;
        let out = Vector3::new(azimuth.sin(), 0.0, azimuth.cos());
        let centre = out * 0.24 * r + Vector3::y() * 0.9 * r;
        stalk.push(
            Ovoid::new(
                Ellipsoid::new(at(r, 0.1, 0.025, 0.24), (centre.x, centre.y, centre.z))
                    .yawed(azimuth)
                    .pitched(0.3),
                LEAF,
            )
            .warped(Warp::Taper {
                along: Vector3::z(),
                tip: 0.15,
            }),
        );
    }
    stalk.push(Ovoid::new(
        Ellipsoid::new(at(r, 0.05, 0.16, 0.05), at(r, 0.0, 1.02, 0.0)),
        WOOD,
    ));
    skin.push(core);
    Shapes { skin, stalk }
}

impl FruitDef {
    /// What a `kind` of fruit of `radius` bursts into, drawn in `materials`
    /// (registered from [`Self::materials`], in order).
    pub fn juice(kind: FruitKind, radius: f32, materials: &[MaterialId]) -> Juice {
        kind.juicy_looks(radius, materials).juice(radius)
    }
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

    /// Its own, then those of the solid it holds.
    fn material_count(&self) -> usize {
        MATERIAL_COUNT + self.held().map_or(0, |solid| solid.material_count())
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let mut ids: Vec<MaterialId> = Self::materials(self.kind, ctx.textures)?
            .into_iter()
            .map(|material| ctx.materials.register(material))
            .collect();
        if let Some(solid) = self.held() {
            ids.extend(solid.create_materials(ctx)?);
        }
        Ok(ids)
    }

    fn sculpt_looks(&self) {
        Self::sculpted(self.kind, self.radius);
        // The materials a burst is drawn in do not enter its pieces' sculptures.
        let looks = self
            .kind
            .juicy_looks(self.radius, &[MaterialId(0); MATERIAL_COUNT]);
        looks.pieces_sculpted(self.radius).for_each(drop);
        if let Some(solid) = self.held() {
            solid.sculpt_looks();
        }
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let (materials, solids) = materials.split_at(MATERIAL_COUNT);
        let ball = WeightedBall {
            radius: self.radius,
            surface: FLESH,
            fittings: Vec::new(),
        };
        let centre = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        let (fruit, _) = ball.spawn(
            world,
            centre,
            Self::model(self.kind, self.radius, materials),
        );
        let burstable = Burstable::new(Self::juice(self.kind, self.radius, materials), self.radius)
            .giving_at(self.kind.thresholds());
        let _ = world.write_storage::<Burstable>().insert(fruit, burstable);
        let mut entities = vec![fruit];
        if let Some(solid) = self.held() {
            for entity in solid.spawn(world, solids) {
                let _ = world
                    .write_storage::<Enclosed>()
                    .insert(entity, Enclosed { within: fruit });
                entities.push(entity);
                entities.extend(Attendant::circling(world, entity, self.radius));
            }
        }
        entities
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    let radius = FruitDef::default_radius();
    let materials = [MaterialId(0); MATERIAL_COUNT];
    FruitKind::ALL
        .into_iter()
        .flat_map(|kind| {
            let (whole, piece) = kind.names();
            let pieces = kind.juicy_looks(radius, &materials);
            [
                (whole, sculpture(kind, radius)),
                (piece, pieces.piece(radius, 0)),
            ]
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::burst::{Blow, Rind, Verdict};
    use crate::debug::DebugLines;
    use crate::explosion::Explosion;
    use crate::fit::model_triangles;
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
            fittings: Vec::new(),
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

    /// What a grenade going off `offset` from the middle of a fruit of
    /// `radius` sitting on the ground does to it.
    fn blasted(radius: f32, offset: Vector3<f32>) -> Verdict {
        let ball = WeightedBall {
            radius,
            surface: FLESH,
            fittings: Vec::new(),
        };
        let mut world = PhysicsWorld::default();
        let centre = Point3::new(3.0, radius, 1.0);
        let (body, _) = ball.create_body(&mut world, centre);
        world.wake_body(body);
        let ground = FlatQuadGeometry::new(50.0);
        SequentialStepper::new(1.0 / 240.0, 12).step(
            &mut world,
            FRAME,
            &ground,
            &[Explosion::new(centre + offset).physics_impulse()],
            &[],
            &mut DebugLines::default(),
        );
        let thresholds = BurstThresholds::default();
        Blow::hardest(&world, body, &thresholds).map_or(Verdict::Holds, |blow| {
            blow.verdict(&Rind::Whole, &thresholds)
        })
    }

    /// Size is its armour: the grenade that bursts a small fruit only rolls
    /// a great one, however close and wherever it goes off.
    #[test]
    fn a_grenade_bursts_a_small_fruit_and_not_a_great_one() {
        for way in [Vector3::x(), Vector3::y(), Vector3::new(0.8, -0.6, 0.0)] {
            assert_eq!(blasted(0.5, way * 0.65), Verdict::Bursts);
            assert_eq!(blasted(1.5, way * 1.65), Verdict::Holds);
        }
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

    /// Upright, as it comes to rest, each is drawn down to where its ball
    /// meets the ground: neither over it nor into it, whatever its size.
    #[test]
    fn every_kind_is_drawn_down_to_where_its_ball_rests() {
        let radius = FruitDef::default_radius();
        for kind in FruitKind::ALL {
            let mut drawn = Vec::new();
            let model = FruitDef::model(kind, radius, &[MaterialId(0); MATERIAL_COUNT]);
            model_triangles(&model, &mut drawn);
            let lowest = drawn
                .iter()
                .flat_map(|triangle| [triangle.v0, triangle.v1, triangle.v2])
                .map(|corner| corner.y)
                .fold(f32::MAX, f32::min);
            let gap = lowest / radius + 1.0;
            assert!(
                gap.abs() < 0.015,
                "a {kind:?} is drawn {gap:.3} of its radius over the ground"
            );
        }
    }

    #[test]
    fn every_kind_bursts_into_pieces_and_leaves_its_own_stain() {
        let materials = [MaterialId(0); MATERIAL_COUNT];
        for kind in FruitKind::ALL {
            let juice = FruitDef::juice(kind, 0.5, &materials);
            assert!(juice.pieces.len() > 4);
            assert_eq!(juice.stain, kind.stain());
        }
    }
}
