//! Framed window — a free-standing gothic window whose glass cracks.
//!
//! ```text
//!                 ▲ finial
//!               ╱   ╲            main arch: a lancet, banded in marble
//!             ╱  ○○○  ╲          oculus: a twelve-sided rose, banded
//!           ╱  ╱╲ ╱╲    ╲        two lights: smaller lancets, banded
//!    ▲     │  │  │  │  │    ▲    pinnacles on the buttresses
//!    █     │  │  │  │  │    █    buttresses: slate blocks either side
//!   ═══════════════════════════  sill, then a slate base slab it stands on
//! ```
//!
//! One dynamic compound body. The stone is one part, which never comes
//! apart; the three panes are glass parts of the same body, bonded to each
//! stone they touch at `frame_grip` and crazing where they are hit exactly
//! as a [`GlassSheet`](super::GlassSheetDef) does. Because the
//! body is dynamic the frame itself can be knocked over, and a frame that
//! stops dead loads its glass through the joints that carry it: a window
//! toppled onto its face shatters, one nudged does not.
//!
//! The tracery is honest about its gaps: the eyes between the oculus band,
//! the lights' heads and the main arch are open air, as pierced tracery is.

use std::f32::consts::PI;
use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, Vector2, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::glass_sheet::{glass_piece, GlassFaces};
use super::shared::models::{build_convex_hull, SolidFace};
use super::shared::orientation::Yaw;
use super::shared::textures::seed_from_position;
use super::{MaterialCtx, Spawnable};
use crate::collision::convex_hull::ConvexHull;
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::fracture::{Bond, CompoundFracture, Cuttable, FaceMesher, PartGraph};
use crate::glass::{BrittleSheet, ConvexPolygon, CrackWeb, CrazeRule, SheetFrame};
use crate::model::PartLooks;
use crate::physics::{ColliderDesc, ColliderHandle, RigidBodyDesc};
use crate::rendering::material::MaterialId;
use crate::rendering::pattern;
use crate::rendering::substance::{self, ColliderSubstance, Substance};
use crate::sculpture::{millimetres, Part, SculptCache, Sculpted, Sculpture, Slot};
use crate::shape::{Block, HullSolid, SurfaceUvs};
use crate::systems::PhysicsResource;

const TEXTURE_SIZE: u32 = 128;

/// Hairline the glass sits inside its band, so no shard starts flush with
/// the stone and freezes against it in CCD.
const GLAZING_GAP: f32 = 0.0008;
/// Width of the stone band around each opening, in metres.
const BAND: f32 = 0.10;
/// Depth of the stonework through the window, in metres.
const DEPTH: f32 = 0.12;
/// Width of the tracery bars between the lights and around the oculus.
const BAR: f32 = 0.06;
/// Segments per side of a lancet's arch.
const ARCH_SEGMENTS: usize = 6;
const OCULUS_SIDES: usize = 12;

/// The window's materials, in the order `create_materials` makes them.
const GLASS: Slot = Slot(0);
const MARBLE: Slot = Slot(1);
const SLATE: Slot = Slot(2);

/// Windows sculpted, by width, height and glass thickness in millimetres.
static WINDOWS: LazyLock<SculptCache<[i32; 3]>> = LazyLock::new(SculptCache::new);

#[derive(Deserialize)]
pub struct FramedWindowDef {
    /// Centre of the base slab's underside: where the window stands.
    pub pos: (f32, f32, f32),

    /// Rotation about `+Y`, in degrees. The glass faces along `+Z` at zero.
    #[serde(default)]
    pub yaw: f32,

    /// Width of the glazed opening, in metres. The arch rises from the
    /// springing line by 0.87 of this: a pointed arch is as tall as it is
    /// wide, near enough.
    #[serde(default = "FramedWindowDef::default_width")]
    pub width: f32,

    /// Height of the opening's straight sides below the arch, in metres.
    #[serde(default = "FramedWindowDef::default_height")]
    pub height: f32,

    /// Glass thickness, in metres.
    #[serde(default = "FramedWindowDef::default_thickness")]
    pub thickness: f32,

    /// Contact spike, in N·s, that cracks a pane.
    #[serde(default = "FramedWindowDef::default_impact_threshold")]
    pub impact_threshold: f32,

    /// Blast impulse, in N·s, that breaks a shard free of its neighbours.
    #[serde(default = "FramedWindowDef::default_blast_threshold")]
    pub blast_threshold: f32,

    /// What pulls a pane out of the stone it touches: a blast loading at the
    /// band, in N·s/m², and a contact spike there, in N·s, unless a spike
    /// that would not crack the pane (`impact_threshold`) is larger.
    #[serde(default = "FramedWindowDef::default_frame_grip")]
    pub frame_grip: f32,
}

impl FramedWindowDef {
    pub fn default_width() -> f32 {
        1.2
    }

    pub fn default_height() -> f32 {
        1.1
    }

    pub fn default_thickness() -> f32 {
        0.02
    }

    pub fn default_impact_threshold() -> f32 {
        25.0
    }

    pub fn default_blast_threshold() -> f32 {
        8.0
    }

    /// Well above the impact threshold, so a blow on the stone next to a
    /// pane does not pull the pane out of its band.
    pub fn default_frame_grip() -> f32 {
        150.0
    }

    /// Contact spike, in N·s, that pulls a pane out of its stone: never
    /// below what cracks the pane, so a pane cracks before it comes out.
    fn frame_toughness(&self) -> f32 {
        self.frame_grip.max(self.impact_threshold)
    }

    /// Half-extents, along the window's own `X` and `Z`, of the slab it
    /// stands on: the ground it needs.
    pub fn base_half_footprint(width: f32) -> (f32, f32) {
        (width * 0.5 + 0.4, 0.4)
    }

    fn crazing(&self) -> CrazeRule {
        CrazeRule {
            threshold: self.impact_threshold,
            web: CrackWeb {
                core_radius: 0.06,
                ring_growth: 1.7,
                rings: 4,
                background_spacing: 0.3,
            },
            min_area: 0.002,
        }
    }

    /// Every piece of the window, in the body's frame with the origin at the
    /// base's underside.
    fn design(&self) -> Design {
        let (half_base_w, half_base_d) = Self::base_half_footprint(self.width);
        let base_height = 0.24;
        let sill_height = 0.12;
        let sill_top = base_height + sill_height;
        let w = self.width;
        let opening = lancet(0.0, sill_top, w, self.height, ARCH_SEGMENTS);
        let apex = sill_top + self.height + w * (3.0f32).sqrt() * 0.5;

        let mut stone = Vec::new();
        stone.push(Stone::Block {
            half_extents: Vector3::new(half_base_w, base_height * 0.5, half_base_d),
            offset: Vector3::new(0.0, base_height * 0.5, 0.0),
            dark: true,
        });
        stone.push(Stone::Block {
            half_extents: Vector3::new(
                w * 0.5 + BAND + 0.18,
                sill_height * 0.5,
                DEPTH * 0.5 + 0.08,
            ),
            offset: Vector3::new(0.0, base_height + sill_height * 0.5, 0.0),
            dark: false,
        });
        let buttress_height = self.height + 0.35;
        let buttress_x = w * 0.5 + BAND + 0.1;
        for side in [-1.0, 1.0] {
            stone.push(Stone::Block {
                half_extents: Vector3::new(0.1, buttress_height * 0.5, DEPTH * 0.5 + 0.1),
                offset: Vector3::new(side * buttress_x, base_height + buttress_height * 0.5, 0.0),
                dark: true,
            });
            stone.push(Stone::Pinnacle {
                base_centre: Vector3::new(side * buttress_x, base_height + buttress_height, 0.0),
                half: 0.09,
                height: 0.32,
            });
        }
        stone.push(Stone::Pinnacle {
            base_centre: Vector3::new(0.0, apex + BAND * 1.3, 0.0),
            half: 0.07,
            height: 0.3,
        });
        for quad in band(&opening, BAND) {
            stone.push(Stone::Band(quad));
        }

        // Two lights under a rose: the tracery.
        let light_w = (w - BAR) * 0.5;
        let light_x = (light_w + BAR) * 0.5;
        let light_h = self.height * 0.8;
        let mut glass = Vec::new();
        for side in [-1.0, 1.0] {
            let light = lancet(
                side * light_x,
                sill_top,
                light_w,
                light_h,
                ARCH_SEGMENTS - 1,
            );
            for quad in band(&light, BAR * 0.5) {
                stone.push(Stone::Band(quad));
            }
            glass.push(light);
        }
        let light_apex = sill_top + light_h + light_w * (3.0f32).sqrt() * 0.5;
        let radius = (w * 0.5 - BAR) * 0.42;
        let rose = regular(
            Vector2::new(0.0, light_apex + BAR + radius),
            radius,
            OCULUS_SIDES,
        );
        for quad in band(&rose, BAR * 0.6) {
            stone.push(Stone::Band(quad));
        }
        glass.push(rose);

        Design { stone, glass }
    }
}

/// The window laid out, before it is a body.
struct Design {
    stone: Vec<Stone>,
    glass: Vec<ConvexPolygon>,
}

impl Design {
    /// Each opening glazed: set inside its band by the glazing gap, and cut
    /// as a prism of `frame`'s thickness. An opening too small to glaze is
    /// left open.
    fn panes(&self, frame: &SheetFrame) -> Vec<Pane> {
        self.glass
            .iter()
            .filter_map(|opening| opening.inset(GLAZING_GAP))
            .map(|glazed| {
                let (hull, centroid) = frame.prism(&glazed);
                Pane {
                    hull: Arc::new(hull),
                    at: frame.lift(centroid, 0.0),
                    glazed,
                }
            })
            .collect()
    }
}

/// One pane of glass as it is set in the window.
struct Pane {
    /// Its outline in the window plane, inside its band.
    glazed: ConvexPolygon,
    /// The hull it collides as, about its own centre.
    hull: Arc<ConvexHull>,
    /// Where that centre sits in the window's frame.
    at: Vector3<f32>,
}

/// One piece of stonework.
enum Stone {
    /// A plain block; `dark` picks the slate over the marble.
    Block {
        half_extents: Vector3<f32>,
        offset: Vector3<f32>,
        dark: bool,
    },
    /// A quad of the band around an opening, in the window plane.
    Band(ConvexPolygon),
    /// A square pyramid standing on `base_centre`.
    Pinnacle {
        base_centre: Vector3<f32>,
        half: f32,
        height: f32,
    },
}

impl Stone {
    /// The solid it is and where that sits in the window's frame, cut through
    /// the stonework's depth by `frame`.
    fn solid(&self, frame: &SheetFrame) -> (StoneSolid, Vector3<f32>) {
        match self {
            Stone::Block {
                half_extents,
                offset,
                ..
            } => (StoneSolid::Box(*half_extents), *offset),
            Stone::Band(quad) => {
                let (hull, centroid) = frame.prism(quad);
                (StoneSolid::Hull(Arc::new(hull)), frame.lift(centroid, 0.0))
            }
            Stone::Pinnacle {
                base_centre,
                half,
                height,
            } => (
                StoneSolid::Hull(Arc::new(pyramid(*half, *height))),
                *base_centre,
            ),
        }
    }

    /// What it is cut from, and the slot that draws it: slate for a dark
    /// block, marble for the rest.
    fn substance(&self) -> (&'static Substance, Slot) {
        match self {
            Stone::Block { dark: true, .. } => (&substance::SLATE, SLATE),
            _ => (&substance::MARBLE, MARBLE),
        }
    }

    /// Its outline in the window plane, for the glass it holds, if it has
    /// one there.
    fn footprint(&self, frame: &SheetFrame) -> Option<ConvexPolygon> {
        match self {
            Stone::Block {
                half_extents,
                offset,
                ..
            } => frame
                .polygon_of(&ColliderDesc::box_shape(*half_extents).shape, *offset)
                .map(|(polygon, _)| polygon),
            Stone::Band(quad) => Some(quad.clone()),
            Stone::Pinnacle { .. } => None,
        }
    }
}

/// A piece of stonework's solid, about its own centre.
enum StoneSolid {
    Box(Vector3<f32>),
    Hull(Arc<ConvexHull>),
}

impl StoneSolid {
    fn collider(&self) -> ColliderDesc {
        match self {
            StoneSolid::Box(half_extents) => ColliderDesc::box_shape(*half_extents),
            StoneSolid::Hull(hull) => ColliderDesc::convex_hull(hull.clone()),
        }
    }

    /// Its part of the window's look, in `slot`: a box with its pattern once
    /// across each face, or a hull drawn as it collides, fitted the same way.
    fn part(&self, slot: Slot) -> Part {
        match self {
            StoneSolid::Box(half_extents) => Part::new().shape(Block::new(*half_extents), slot),
            StoneSolid::Hull(hull) => Part::new().shape(
                HullSolid::new(hull.as_ref().clone(), SurfaceUvs::Fitted),
                slot,
            ),
        }
    }
}

/// A pointed arch opening standing on `bottom`: straight sides up to the
/// springing line, then two arcs each centred on the opposite springer, so
/// the arch is as wide as its radius and the sides meet the arcs smoothly.
fn lancet(
    centre_x: f32,
    bottom: f32,
    width: f32,
    side_height: f32,
    segments: usize,
) -> ConvexPolygon {
    let half = width * 0.5;
    let springing = bottom + side_height;
    let mut points = vec![
        Vector2::new(centre_x - half, bottom),
        Vector2::new(centre_x + half, bottom),
    ];
    let arc = |centre_x: f32, from: f32, to: f32, points: &mut Vec<Vector2<f32>>| {
        for i in 0..=segments {
            let angle = from + (to - from) * i as f32 / segments as f32;
            points.push(Vector2::new(
                centre_x + width * angle.cos(),
                springing + width * angle.sin(),
            ));
        }
    };
    arc(centre_x - half, 0.0, PI / 3.0, &mut points);
    arc(centre_x + half, 2.0 * PI / 3.0, PI, &mut points);
    ConvexPolygon::new(points).expect("a lancet is convex")
}

/// A regular polygon.
fn regular(centre: Vector2<f32>, radius: f32, sides: usize) -> ConvexPolygon {
    let points = (0..sides)
        .map(|i| {
            let angle = 2.0 * PI * i as f32 / sides as f32;
            centre + Vector2::new(radius * angle.cos(), radius * angle.sin())
        })
        .collect();
    ConvexPolygon::new(points).expect("a regular polygon is convex")
}

/// The ring of quads `width` wide just outside `opening`, one per edge, with
/// mitred corners so neighbouring quads share their full sides.
fn band(opening: &ConvexPolygon, width: f32) -> Vec<ConvexPolygon> {
    let inner = opening.vertices();
    let n = inner.len();
    let outward = |i: usize| {
        let edge = inner[(i + 1) % n] - inner[i];
        Vector2::new(edge.y, -edge.x).normalize()
    };
    let outer: Vec<Vector2<f32>> = (0..n)
        .map(|i| {
            let before = outward((i + n - 1) % n);
            let after = outward(i);
            let bisector = before + after;
            inner[i] + bisector * (width / (1.0 + before.dot(&after)))
        })
        .collect();
    (0..n)
        .filter_map(|i| {
            let j = (i + 1) % n;
            ConvexPolygon::new(vec![inner[i], inner[j], outer[j], outer[i]])
        })
        .collect()
}

/// A square pyramid on a base of half-width `half`, apex `height` above it,
/// with its own origin at the base's centre.
fn pyramid(half: f32, height: f32) -> ConvexHull {
    let vertices = [
        Vector3::new(-half, 0.0, -half),
        Vector3::new(half, 0.0, -half),
        Vector3::new(half, 0.0, half),
        Vector3::new(-half, 0.0, half),
        Vector3::new(0.0, height, 0.0),
    ];
    let faces = [
        SolidFace {
            vertex_indices: vec![0, 1, 2, 3],
            opposite_vertex: 4,
        },
        SolidFace {
            vertex_indices: vec![0, 1, 4],
            opposite_vertex: 2,
        },
        SolidFace {
            vertex_indices: vec![1, 2, 4],
            opposite_vertex: 3,
        },
        SolidFace {
            vertex_indices: vec![2, 3, 4],
            opposite_vertex: 0,
        },
        SolidFace {
            vertex_indices: vec![3, 0, 4],
            opposite_vertex: 1,
        },
    ];
    build_convex_hull(&vertices, &faces)
}

impl Spawnable for FramedWindowDef {
    fn material_count(&self) -> usize {
        3
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let seed = |index| seed_from_position(self.pos, index);
        Ok(vec![
            ctx.patterned(&substance::GLASS, &pattern::GLASS, seed(0), TEXTURE_SIZE)?,
            ctx.patterned(&substance::MARBLE, &pattern::MARBLE, seed(1), TEXTURE_SIZE)?,
            ctx.patterned(&substance::SLATE, &pattern::SLATE, seed(2), TEXTURE_SIZE)?,
        ])
    }

    fn sculpt_looks(&self) {
        self.sculpted();
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let (glass_material, marble, slate) = (materials[0], materials[1], materials[2]);
        let origin = Point3::new(self.pos.0, self.pos.1, self.pos.2);
        let rotation = Yaw::degrees(self.yaw).rotation();
        let design = self.design();
        let stone_frame = SheetFrame::upright(DEPTH);
        let glass_frame = SheetFrame::upright(self.thickness);

        let mut physics = world.write_resource::<PhysicsResource>();
        let body = physics.world.create_body(
            RigidBodyDesc::dynamic()
                .position(origin)
                .rotation(rotation)
                .linear_damping(0.01)
                .angular_damping(0.005),
        );

        // A look per piece, the stonework's first and then the panes', as
        // `sculpture` lays them out.
        let mut drawn = self
            .sculpted()
            .looks(&[glass_material, marble, slate])
            .into_iter()
            .map(Arc::new);
        let mut looks = PartLooks::default();
        let mut stones: Vec<ColliderHandle> = Vec::new();
        let mut stone_footprints: Vec<ConvexPolygon> = Vec::new();

        for piece in &design.stone {
            let look = drawn.next().expect("a look per piece of stone");
            let (solid, at) = piece.solid(&stone_frame);
            let (substance, _) = piece.substance();
            let desc = solid.collider().offset_translation(at).of(substance);
            let Some(child) = physics.world.attach_collider(body, desc) else {
                continue;
            };
            looks.insert(child, look);
            stones.push(child);
            stone_footprints.extend(piece.footprint(&stone_frame));
        }

        // The stonework is one part: nothing in the game takes it apart.
        let mut graph = PartGraph::default();
        let frame = graph.add_part(stones);
        let faces = Arc::new(GlassFaces {
            material: glass_material,
        });
        let mut glass = Cuttable::new(faces.clone());
        for pane in design.panes(&glass_frame) {
            let look = drawn.next().expect("a look per pane");
            let Some(child) = physics.world.attach_collider(
                body,
                faces
                    .collider(pane.hull.clone())
                    .offset_translation(pane.at),
            ) else {
                continue;
            };
            looks.insert(child, look);
            glass = glass.with(child, Vector3::zeros());
            // Each pane is held by every stone it touches, where it touches.
            let pane_part = graph.add_part([child]);
            for polygon in &stone_footprints {
                if pane.glazed.touches(polygon, 0.01) {
                    let centre = polygon.centroid();
                    let reach = polygon
                        .vertices()
                        .iter()
                        .map(|v| (v - centre).norm())
                        .fold(0.0, f32::max);
                    graph.bond(Bond {
                        a: frame,
                        b: pane_part,
                        anchor: Point3::from(stone_frame.lift(centre, 0.0)),
                        reach: 2.0 * reach,
                        threshold: self.frame_grip,
                        toughness: Some(self.frame_toughness()),
                    });
                }
            }
        }

        let fracture = CompoundFracture::new(graph)
            .breaking_on_impact_at(self.impact_threshold)
            .shedding_debris();
        let model = looks
            .drawn(&physics.world, body)
            .expect("a window has something to draw");
        drop(physics);

        let sheet = BrittleSheet::whole(glass_frame, self.crazing(), self.blast_threshold, glass);

        vec![world
            .create_entity()
            .with(Position(origin.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation(rotation))
            .with(RigidBodyComponent(body))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .with(looks)
            .with(fracture)
            .with(sheet)
            .build()]
    }
}

impl FramedWindowDef {
    /// The window sculpted, once for every window of its proportions.
    fn sculpted(&self) -> Arc<Sculpted> {
        let key = [self.width, self.height, self.thickness].map(millimetres);
        WINDOWS.get(key, || self.sculpture())
    }

    /// The window's look: a part per piece of stone, in the order of the
    /// design, then a part per pane, each in its collider's frame.
    fn sculpture(&self) -> Sculpture {
        let design = self.design();
        let stone_frame = SheetFrame::upright(DEPTH);
        let stone = design.stone.iter().map(|piece| {
            let (solid, _) = piece.solid(&stone_frame);
            let (_, slot) = piece.substance();
            solid.part(slot)
        });
        let glass = design
            .panes(&SheetFrame::upright(self.thickness))
            .into_iter()
            .map(|pane| Part::new().shape(glass_piece(&pane.hull, Vector3::zeros()), GLASS));
        stone
            .chain(glass)
            .fold(Sculpture::new(), |sculpture, part| sculpture.part(part))
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    let window = FramedWindowDef {
        pos: (0.0, 0.0, 0.0),
        yaw: 0.0,
        width: FramedWindowDef::default_width(),
        height: FramedWindowDef::default_height(),
        thickness: FramedWindowDef::default_thickness(),
        impact_threshold: FramedWindowDef::default_impact_threshold(),
        blast_threshold: FramedWindowDef::default_blast_threshold(),
        frame_grip: FramedWindowDef::default_frame_grip(),
    };
    vec![("framed_window", window.sculpture())]
}

#[cfg(test)]
mod tests {
    use specs::Join;

    use super::*;
    use crate::app::breakage;
    use crate::debug::DebugLines;
    use crate::fracture::Debris;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::stepping::{SequentialStepper, Stepper};
    use crate::physics::{PhysicsConfig, PhysicsWorld};
    use crate::time::Time;

    const FRAME_DT: f32 = 1.0 / 60.0;

    fn default_def() -> FramedWindowDef {
        FramedWindowDef {
            pos: (0.0, 0.0, 0.0),
            yaw: 0.0,
            width: FramedWindowDef::default_width(),
            height: FramedWindowDef::default_height(),
            thickness: FramedWindowDef::default_thickness(),
            impact_threshold: FramedWindowDef::default_impact_threshold(),
            blast_threshold: FramedWindowDef::default_blast_threshold(),
            frame_grip: FramedWindowDef::default_frame_grip(),
        }
    }

    /// A world with one window standing on flat ground, ready to step.
    fn standing_window() -> (World, Entity) {
        let mut world = World::new();
        breakage::register(&mut world);
        world.insert(Time::fixed(FRAME_DT));
        world.insert(PhysicsResource::new(
            PhysicsWorld::new(PhysicsConfig::default()),
            Box::new(SequentialStepper::new(FRAME_DT, 4)),
        ));
        let materials = [MaterialId(0), MaterialId(1), MaterialId(2)];
        let entity = default_def().spawn(&mut world, &materials)[0];
        (world, entity)
    }

    fn frame(world: &mut World, stepper: &mut SequentialStepper, geometry: &FlatQuadGeometry) {
        {
            let mut physics = world.write_resource::<PhysicsResource>();
            let mut debug = DebugLines::default();
            stepper.step(&mut physics.world, FRAME_DT, geometry, &[], &[], &mut debug);
        }
        breakage::run(world);
    }

    fn children(world: &World, entity: Entity) -> Vec<ColliderHandle> {
        let bodies = world.read_storage::<RigidBodyComponent>();
        let physics = world.read_resource::<PhysicsResource>();
        bodies
            .get(entity)
            .and_then(|body| physics.world.body(body.0))
            .map_or_else(Vec::new, |body| body.colliders().to_vec())
    }

    fn glass_children(world: &World, entity: Entity) -> usize {
        let children = children(world, entity);
        let sheets = world.read_storage::<BrittleSheet>();
        let Some(sheet) = sheets.get(entity) else {
            return 0;
        };
        children
            .iter()
            .filter(|child| sheet.is_glass(**child))
            .count()
    }

    fn freed_shards(world: &World) -> usize {
        world.read_storage::<Debris>().join().count()
    }

    /// A window left alone on the ground is a window: nothing settles out
    /// of it, and its own weight coming onto the base is not a blow.
    #[test]
    fn a_window_standing_on_the_ground_keeps_its_glass() {
        let (mut world, entity) = standing_window();
        let geometry = FlatQuadGeometry::new(50.0);
        let mut stepper = SequentialStepper::new(FRAME_DT, 4);
        let panes = glass_children(&world, entity);
        assert_eq!(panes, 3);

        for _ in 0..180 {
            frame(&mut world, &mut stepper, &geometry);
        }

        assert_eq!(
            glass_children(&world, entity),
            panes,
            "a pane cracked by itself"
        );
        assert_eq!(freed_shards(&world), 0);
    }

    /// Carried and swung about — as the grab's orientation lock does to a held
    /// body, with a torque budget that yanks even a tonne of stone — the
    /// glass is loaded by nothing but its own frame, and stays whole. Only a
    /// frame that strikes something passes its jolt on.
    #[test]
    fn a_window_swung_about_in_the_air_keeps_its_glass() {
        let (mut world, entity) = standing_window();
        let geometry = FlatQuadGeometry::new(50.0);
        let mut stepper = SequentialStepper::new(FRAME_DT, 4);
        let handle = world
            .read_storage::<RigidBodyComponent>()
            .get(entity)
            .expect("the window has a body")
            .0;
        {
            let mut physics = world.write_resource::<PhysicsResource>();
            physics.world.wake_body(handle);
            let body = physics.world.body_mut(handle).expect("live body");
            body.set_position(Point3::new(0.0, 3.0, 0.0));
        }

        for i in 0..40 {
            {
                let mut physics = world.write_resource::<PhysicsResource>();
                let body = physics.world.body_mut(handle).expect("live body");
                body.set_linear_velocity(Vector3::zeros());
                let swing = if i % 2 == 0 { 1.5 } else { -1.5 };
                body.set_angular_velocity(Vector3::new(0.0, swing, 0.0));
            }
            frame(&mut world, &mut stepper, &geometry);
        }

        assert_eq!(
            glass_children(&world, entity),
            3,
            "a pane cracked in the air"
        );
        assert_eq!(freed_shards(&world), 0);
    }

    /// Tipped over onto its face, the frame stops dead on the ground and the
    /// jolt shatters the glass, while the stonework stays one body.
    #[test]
    fn a_window_toppled_onto_its_face_shatters_but_the_frame_holds() {
        let (mut world, entity) = standing_window();
        let geometry = FlatQuadGeometry::new(50.0);
        let mut stepper = SequentialStepper::new(FRAME_DT, 4);
        let stone = children(&world, entity).len() - glass_children(&world, entity);

        {
            let bodies = world.read_storage::<RigidBodyComponent>();
            let handle = bodies.get(entity).expect("the window has a body").0;
            let mut physics = world.write_resource::<PhysicsResource>();
            physics.world.wake_body(handle);
            let body = physics.world.body_mut(handle).expect("live body");
            body.set_angular_velocity(Vector3::new(2.5, 0.0, 0.0));
        }

        for _ in 0..140 {
            frame(&mut world, &mut stepper, &geometry);
        }

        assert!(
            freed_shards(&world) > 10,
            "only {} shards came out",
            freed_shards(&world)
        );
        let children = children(&world, entity);
        let sheets = world.read_storage::<BrittleSheet>();
        let sheet = sheets
            .get(entity)
            .expect("the sheet component stays with the frame");
        let stone_left = children
            .iter()
            .filter(|child| !sheet.is_glass(**child))
            .count();
        assert_eq!(stone_left, stone, "the stonework lost pieces");
    }

    #[test]
    fn a_lancet_is_as_tall_above_its_springing_as_it_is_wide_is_high() {
        let arch = lancet(0.0, 0.0, 1.0, 0.5, 6);
        let (low, high) = arch.bounds();
        assert!((low.x + 0.5).abs() < 1e-5 && (high.x - 0.5).abs() < 1e-5);
        assert!((high.y - (0.5 + 0.75f32.sqrt())).abs() < 1e-4);
    }

    #[test]
    fn a_band_wraps_its_opening_without_gaps() {
        let opening = lancet(0.0, 0.0, 1.0, 0.5, 6);
        let quads = band(&opening, 0.1);
        assert_eq!(quads.len(), opening.vertices().len());
        for (i, quad) in quads.iter().enumerate() {
            let next = &quads[(i + 1) % quads.len()];
            assert!(quad.touches(next, 0.05), "quad {i} does not meet the next");
            assert!(
                quad.touches(&opening, 0.05),
                "quad {i} does not meet the glass"
            );
        }
    }

    #[test]
    fn every_pane_is_held_by_some_stone() {
        let def = FramedWindowDef {
            pos: (0.0, 0.0, 0.0),
            yaw: 0.0,
            width: FramedWindowDef::default_width(),
            height: FramedWindowDef::default_height(),
            thickness: FramedWindowDef::default_thickness(),
            impact_threshold: 25.0,
            blast_threshold: 8.0,
            frame_grip: 150.0,
        };
        let design = def.design();
        assert_eq!(design.glass.len(), 3);
        for pane in &design.glass {
            let glazed = pane
                .inset(GLAZING_GAP)
                .expect("a pane survives its glazing gap");
            let held = design.stone.iter().any(|piece| match piece {
                Stone::Band(quad) => glazed.touches(quad, 0.01),
                _ => false,
            });
            assert!(held, "a pane touches no band");
        }
    }
}
