//! The outcrop spawnable: a sculpted garden rock of a form from the
//! catalogue, welded into the ground, whose limbs a blast breaks off.
//!
//! ```text
//!   form + seed ──▶ Design ──▶ pieces at scale ─┬─▶ Sculpture: a part per piece
//!                                               └─▶ one body: a part per piece,
//!                                                   limbs bonded to the base,
//!   ground under the footprint ──▶ foot ──▶ the base welded there (a tie)
//! ```
//!
//! Like the fountain it is one compound, welded where it stands and passing
//! through the ground while the weld holds. A blast near a limb (a spike, a
//! horn, the ring) breaks its bond and throws it off; a brittle limb (a
//! spike) right beside a blast cleaves into wedges instead, keeping its
//! sculpted skin. Once the ground under it is blasted away the weld lets go
//! and it is a loose stone.

use std::f32::consts::TAU;
use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::design::{sculpture, Piece};
use super::form::OutcropForm;
use crate::app::spawnables::shared::finish::ColliderSurface;
use crate::app::spawnables::shared::rose_stone::{self, STONE};
use crate::app::spawnables::shared::textures::seed_from_ground;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::cleave::{BrittleSolid, CleaveRule};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, TerrainAnchored, Velocity,
};
use crate::core::error::EngineResult;
use crate::fracture::{
    Bond, BreakFace, CarvedBlock, CarvedPieces, CompoundFracture, Cuttable, PartGraph,
};
use crate::model::{Look, PartLooks};
use crate::physics::{ColliderDesc, ColliderHandle, ConstraintKind, RigidBodyDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::{Material, MaterialId};
use crate::rendering::substance;
use crate::sculpture::{millimetres, Mottle, SculptCache, Sculpted, Sculpture};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;

/// Every outcrop's look, by form, scale in millimetres and seed.
static LOOKS: LazyLock<SculptCache<(OutcropForm, i32, u32)>> = LazyLock::new(SculptCache::new);

/// Blast loading that breaks a limb off, N·s/m², and the knock that does,
/// N·s: a grenade's loading falls from 2250 at its centre to nothing 5 m
/// out, so one within about 2.5 m of a spike's middle breaks it off (one
/// landing at the plinth's foot does), one across a clearing does not, and
/// nothing walking into it comes near.
const LIMB_STRENGTH: f32 = 1100.0;
const LIMB_TOUGHNESS: f32 = 3000.0;

/// The blow that cleaves a brittle limb, N·s/m² or N·s: a grenade right
/// beside a spike, where one that only breaks it off can be further away.
const CLEAVE_BLOW: f32 = 1750.0;
/// Most wedges one blow makes, how far its cuts lean off the block's axes,
/// degrees, and the least a wedge may hold, m³ at scale 1.
const CLEAVE_PIECES: u32 = 3;
const CLEAVE_TILT: f32 = 18.0;
const MIN_WEDGE_VOLUME: f32 = 0.004;
/// The inside of the stone, where it has just broken.
const FRESH: Colour = Colour::new(0.74, 0.62, 0.50, 1.0);

/// How far under the foot the ground must still be there for the weld to
/// hold, m.
const ANCHOR_PROBE: f32 = 0.1;
/// Where round its footprint the ground is felt for its foot, as a share of
/// the footprint's radius, and at how many points.
const FOOT_REACH: f32 = 0.7;
const FOOT_SAMPLES: usize = 8;

/// A sculpted garden rock from the catalogue.
#[derive(Deserialize)]
pub struct OutcropDef {
    /// Position (x, z). It stands on the ground there.
    pub pos: (f32, f32),
    /// Which form, and what is chosen of it.
    pub form: OutcropForm,
    /// Its size against the form at scale 1.
    #[serde(default = "OutcropDef::default_scale")]
    pub scale: f32,
    /// Rotation about +Y, degrees.
    #[serde(default)]
    pub yaw: f32,
    /// What varies it from others of its form; by default one taken from
    /// where it stands.
    #[serde(default)]
    pub seed: Option<u32>,
}

impl OutcropDef {
    pub fn default_scale() -> f32 {
        1.0
    }

    /// The seed its form is varied by.
    fn seed(&self) -> u32 {
        self.seed.unwrap_or_else(|| seed_from_ground(self.pos, 0))
    }

    /// Its pieces at its scale.
    fn pieces(&self) -> Vec<Piece> {
        self.form.design(self.seed()).pieces(self.scale)
    }

    /// Its look, sculpted once for its form, scale and seed.
    fn sculpted(&self) -> Arc<Sculpted> {
        LOOKS.get((self.form, millimetres(self.scale), self.seed()), || {
            look(&self.pieces(), self.scale)
        })
    }

    /// How a brittle limb cleaves.
    fn cleaving(&self) -> CleaveRule {
        CleaveRule {
            threshold: CLEAVE_BLOW,
            pieces: CLEAVE_PIECES,
            tilt: CLEAVE_TILT,
            min_volume: MIN_WEDGE_VOLUME * self.scale.powi(3),
        }
    }

    /// The height its foot is set at near `(x, z)`: the lowest ground
    /// round its footprint, so that on a slope no side of it floats.
    fn foot_height(&self, terrain: &TerrainWorld) -> Option<f32> {
        let reach = FOOT_REACH * self.form.footprint() * self.scale;
        let around = (0..FOOT_SAMPLES).map(|k| {
            let azimuth = TAU * k as f32 / FOOT_SAMPLES as f32;
            (
                self.pos.0 + reach * azimuth.cos(),
                self.pos.1 + reach * azimuth.sin(),
            )
        });
        let centre = terrain.mesh_surface_height_at(self.pos.0, self.pos.1)?;
        Some(
            around
                .filter_map(|(x, z)| terrain.mesh_surface_height_at(x, z))
                .fold(centre, f32::min),
        )
    }
}

/// The look of `pieces` at `scale`.
fn look(pieces: &[Piece], scale: f32) -> Sculpture {
    sculpture(pieces, scale, stone_mottle(scale))
}

/// The stone's mottle on an outcrop of `scale`.
fn stone_mottle(scale: f32) -> Mottle {
    Mottle {
        seed: 31,
        ..rose_stone::mottle(3.0 * scale)
    }
}

impl Spawnable for OutcropDef {
    fn validate(&self) -> Result<(), String> {
        if self.scale <= 0.0 {
            return Err(format!(
                "an outcrop's scale must be positive, not {}",
                self.scale
            ));
        }
        self.form.validate()
    }

    fn material_count(&self) -> usize {
        2
    }

    /// The stone and the glass, in the order of its sculpture's slots.
    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        let glass = substance::GLASS.shade(Material::coloured(Colour::WHITE));
        Ok(vec![
            ctx.materials.register(rose_stone::stone()),
            ctx.materials.register(glass),
        ])
    }

    fn sculpt_looks(&self) {
        self.sculpted();
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let foot = {
            let terrain = world.read_resource::<TerrainWorld>();
            self.foot_height(&terrain)
        };
        let Some(foot) = foot else {
            return Vec::new();
        };
        vec![self.spawn_on(world, Point3::new(self.pos.0, foot, self.pos.1), materials)]
    }
}

impl OutcropDef {
    /// Spawn it standing on the ground at `foot`, welded there, drawn in
    /// `materials`.
    fn spawn_on(&self, world: &mut World, foot: Point3<f32>, materials: &[MaterialId]) -> Entity {
        let pieces = self.pieces();
        let looks = self.sculpted().looks(materials);
        let turn = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), self.yaw.to_radians());

        let mut physics = world.write_resource::<PhysicsResource>();
        // Welded with its foot in the ground, which it passes through until
        // released: the weld holds it where the ground would.
        let body = physics.world.create_body(
            RigidBodyDesc::dynamic()
                .position(foot)
                .rotation(turn)
                .linear_damping(0.02)
                .angular_damping(0.1)
                .ignores_static(true),
        );
        let handles: Vec<Vec<ColliderHandle>> = pieces
            .iter()
            .map(|piece| {
                piece
                    .blocks
                    .iter()
                    .map(|block| {
                        physics
                            .world
                            .attach_collider(
                                body,
                                block
                                    .collider
                                    .clone()
                                    .offset_translation(block.frame.translation.vector)
                                    .offset_rotation(block.frame.rotation)
                                    .with_physical_surface(STONE),
                            )
                            .expect("a body just made takes colliders")
                    })
                    .collect()
            })
            .collect();
        // The body's origin goes to its centre of mass; what was measured
        // from the foot follows it.
        let moved = physics.world.recenter_on_colliders(body);
        let weld = physics.world.create_constraint(ConstraintKind::world_fixed(
            body,
            foot,
            -moved,
            &turn,
            0.0,
            f32::MAX,
        ));

        let mut graph = PartGraph::default();
        let parts: Vec<_> = handles
            .iter()
            .map(|piece| graph.add_part(piece.iter().copied()))
            .collect();
        for (piece, &part) in pieces.iter().zip(&parts).skip(1) {
            let root = piece.root.expect("every piece but the base is rooted");
            graph.bond(Bond {
                a: parts[0],
                b: part,
                anchor: Point3::from(root.at - moved),
                reach: root.reach,
                threshold: LIMB_STRENGTH,
                toughness: Some(LIMB_TOUGHNESS),
            });
        }
        graph.tie(weld, parts[0]);

        let brittle = self.brittle(&pieces, &handles, &looks, materials);
        let part_looks = PartLooks::new(
            handles
                .iter()
                .zip(looks)
                .map(|(piece, look)| (piece[0], Arc::new(look))),
        );
        let model = part_looks
            .drawn(&physics.world, body)
            .expect("an outcrop has stone to draw");
        drop(physics);

        let mut entity = world
            .create_entity()
            .with(Position(foot.coords + turn * moved))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation(turn))
            .with(RigidBodyComponent(body))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .with(part_looks)
            .with(CompoundFracture::new(graph))
            .with(TerrainAnchored {
                constraints: vec![weld],
                anchor_points: vec![foot - Vector3::y() * ANCHOR_PROBE],
                released_model: None,
            });
        if let Some(brittle) = brittle {
            entity = entity.with(brittle);
        }
        entity.build()
    }

    /// What cleaves its brittle blocks, if it has any: each with how its
    /// piece looks whole, cut where it breaks and closed with fresh stone.
    fn brittle(
        &self,
        pieces: &[Piece],
        handles: &[Vec<ColliderHandle>],
        looks: &[Look],
        materials: &[MaterialId],
    ) -> Option<BrittleSolid> {
        // Only a piece of one block cleaves: its look is that block's.
        let stones: Vec<_> = pieces
            .iter()
            .zip(handles)
            .zip(looks)
            .filter(|((piece, _), _)| piece.blocks.len() == 1)
            .filter_map(|((piece, handles), look)| {
                let block = &piece.blocks[0];
                Some((block.stone.clone()?, block.frame, handles[0], look))
            })
            .collect();
        if stones.is_empty() {
            return None;
        }
        let blocks = stones
            .iter()
            .map(|(hull, frame, _, look)| CarvedBlock {
                hull: hull.clone(),
                frame: *frame,
                look: Arc::new((*look).clone()),
            })
            .collect();
        let mesher = CarvedPieces::new(
            blocks,
            BreakFace {
                material: materials[0],
                colour: FRESH.to_vec4(),
                texture_span: 1.0,
            },
            |hull| ColliderDesc::convex_hull(hull).with_physical_surface(STONE),
        );
        let cuttable = stones.iter().fold(
            Cuttable::new(Arc::new(mesher)),
            |cuttable, (_, frame, handle, _)| cuttable.with(*handle, frame.translation.vector),
        );
        Some(BrittleSolid::new(self.cleaving(), cuttable))
    }
}

/// Every look this file makes, as sculptures: each form of the catalogue at
/// scale 1 and one seed, for the sculpture catalogue's tests and bench
/// sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    OutcropForm::catalogue()
        .into_iter()
        .map(|(name, form)| (name, look(&form.design(1).pieces(1.0), 1.0)))
        .collect()
}

#[cfg(test)]
mod tests {
    use specs::Join;

    use super::*;
    use crate::app::breakage;
    use crate::app::spawnables::outcrop::form::SpireStyle;
    use crate::debug::DebugLines;
    use crate::explosion::Explosion;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::{PhysicsImpulseQueue, SequentialStepper, Stepper};
    use crate::time::Time;

    fn world() -> World {
        let mut world = World::new();
        breakage::register(&mut world);
        world.insert(Time::fixed(1.0 / 60.0));
        world.insert(PhysicsResource::default());
        world
    }

    /// `frames` frames of physics, each followed by the break pipeline.
    fn step(world: &mut World, frames: usize) {
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let ground = FlatQuadGeometry::new(50.0);
        let mut lines = DebugLines::default();
        for _ in 0..frames {
            {
                let mut queue = world.write_resource::<PhysicsImpulseQueue>();
                let impulses: Vec<_> = queue.drain().collect();
                let mut physics = world.write_resource::<PhysicsResource>();
                stepper.step(
                    &mut physics.world,
                    1.0 / 60.0,
                    &ground,
                    &impulses,
                    &[],
                    &mut lines,
                );
            }
            lines.clear();
            breakage::run(world);
        }
    }

    fn spires() -> OutcropDef {
        OutcropDef {
            pos: (0.0, 0.0),
            form: OutcropForm::Spires {
                spikes: 5,
                style: SpireStyle::Finials,
            },
            scale: 1.0,
            yaw: 0.0,
            seed: Some(7),
        }
    }

    fn blast(world: &mut World, at: Point3<f32>) {
        world
            .write_resource::<PhysicsImpulseQueue>()
            .push(Explosion::new(at).physics_impulse());
        step(world, 1);
    }

    /// How many bodies the outcrop is now.
    fn pieces(world: &World) -> usize {
        (&world.entities(), &world.read_storage::<PartLooks>())
            .join()
            .count()
    }

    /// Where the base stands after `frames` more frames.
    fn base_after(world: &mut World, outcrop: Entity, frames: usize) -> Vector3<f32> {
        step(world, frames);
        let body = world
            .read_storage::<RigidBodyComponent>()
            .get(outcrop)
            .unwrap()
            .0;
        world
            .read_resource::<PhysicsResource>()
            .world
            .body(body)
            .unwrap()
            .position()
            .coords
    }

    #[test]
    fn whole_it_stands_where_it_is_welded() {
        let mut world = world();
        let outcrop = spires().spawn_on(
            &mut world,
            Point3::origin(),
            &[MaterialId(0), MaterialId(1)],
        );
        let start = base_after(&mut world, outcrop, 0);
        let end = base_after(&mut world, outcrop, 120);
        assert!(
            (end - start).norm() < 1.0e-3,
            "it moved {}",
            (end - start).norm()
        );
        assert_eq!(pieces(&world), 1);
    }

    #[test]
    fn a_blast_across_the_clearing_breaks_nothing() {
        let mut world = world();
        spires().spawn_on(
            &mut world,
            Point3::origin(),
            &[MaterialId(0), MaterialId(1)],
        );
        blast(&mut world, Point3::new(8.0, 1.0, 0.0));
        assert_eq!(pieces(&world), 1);
    }

    #[test]
    fn a_blast_beside_a_spike_breaks_it_off_and_the_base_stands() {
        let def = spires();
        let design = def.pieces();
        let spike = design[2].root.unwrap().at;
        let out = Vector3::new(spike.x, 0.0, spike.z).normalize();
        let mut world = world();
        let outcrop = def.spawn_on(
            &mut world,
            Point3::origin(),
            &[MaterialId(0), MaterialId(1)],
        );
        blast(
            &mut world,
            Point3::from(spike + out * 1.2 + Vector3::y() * 0.5),
        );
        assert!(pieces(&world) > 1, "the spike held");
        // Its origin follows its centre of mass, which the spike took some of.
        let start = base_after(&mut world, outcrop, 1);
        let end = base_after(&mut world, outcrop, 60);
        assert!((end - start).norm() < 1.0e-2, "the base moved");
    }
}
