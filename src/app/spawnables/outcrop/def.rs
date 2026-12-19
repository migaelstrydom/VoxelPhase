//! The outcrop spawnable: a sculpted garden rock of a form from the
//! catalogue, welded into the ground, whose limbs a blast breaks off.
//!
//! ```text
//!   form + seed ──▶ Design ──▶ pieces at scale ─┬─▶ Sculpture: the stone
//!                                               │   whole, and each glass
//!                                               └─▶ Laid: the stone's look
//!                                                   cut into tiles, one body,
//!                                                   a part per tile, bonded
//!   ground under the footprint ──▶ foot ──▶ each tile on the floor welded
//!                                           there (a tie)
//! ```
//!
//! Like the fountain it is one compound, welded where it stands and passing
//! through the ground while the welds hold. A blast near a limb (a spike, a
//! horn, the ring) breaks it off at its neck; near a shell it breaks tiles
//! out of the wall, and near a solid base the corners that meet the rest
//! over little stone. A limb's tile or a shell's right beside a blast
//! cleaves into wedges instead, keeping its sculpted skin. A tile whose
//! ground is blasted away is let go of.

use std::f32::consts::TAU;
use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::design::{sculpture, Piece};
use super::form::OutcropForm;
use super::laid::Laid;
use super::stone::OutcropStone;
use crate::app::spawnables::shared::finish::ColliderSurface;
use crate::app::spawnables::shared::rose_stone::STONE;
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
use crate::glass::GlassBubbles;
use crate::model::PartLooks;
use crate::physics::{ColliderDesc, ColliderHandle, ConstraintKind, RigidBodyDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::{Material, MaterialId};
use crate::rendering::substance;
use crate::sculpture::{millimetres, SculptCache, Sculpted, Sculpture};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;

/// What one outcrop's look is told apart by: its form, its scale in
/// millimetres, its seed, and the paint of its stone.
type LookKey = (OutcropForm, i32, u32, [u32; 5]);

/// Every outcrop's look, by its [`LookKey`].
static LOOKS: LazyLock<SculptCache<LookKey>> = LazyLock::new(SculptCache::new);

/// The blast loading at a glass bubble's middle that bursts it, N·s/m²,
/// and the blow on it that does, N·s: a grenade within about 3.5 m bursts
/// it, well before one breaks the stone round it; a body thrown into it
/// does, and a hand laid on it does not.
const GLASS_STRENGTH: f32 = 700.0;
const GLASS_TOUGHNESS: f32 = 120.0;

/// The blow that cleaves a brittle limb, N·s/m² or N·s: a grenade right
/// beside a spike, where one that only breaks it off can be further away.
const CLEAVE_BLOW: f32 = 1750.0;
/// Most wedges one blow makes, how far its cuts lean off the block's axes,
/// degrees, and the least a wedge may hold, m³ at scale 1.
const CLEAVE_PIECES: u32 = 3;
const CLEAVE_TILT: f32 = 18.0;
const MIN_WEDGE_VOLUME: f32 = 0.004;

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
    /// The stone it is carved from.
    #[serde(default)]
    pub stone: OutcropStone,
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

    /// Its look, sculpted once for its form, scale, seed and stone.
    fn sculpted(&self) -> Arc<Sculpted> {
        let key = (
            self.form,
            millimetres(self.scale),
            self.seed(),
            self.stone.look_key(),
        );
        LOOKS.get(key, || look(&self.pieces(), self.scale, &self.stone))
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

/// The look of `pieces` at `scale`, carved from `stone`.
fn look(pieces: &[Piece], scale: f32, stone: &OutcropStone) -> Sculpture {
    sculpture(pieces, scale, stone.colour(), stone.mottle(scale))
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
            ctx.materials.register(self.stone.material()),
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
        let design = self.form.design(self.seed());
        let breaks = BreakFace {
            material: materials[0],
            colour: self.stone.fresh().to_vec4(),
            texture_span: 1.0,
        };
        let laid = Laid::out(
            &design,
            design.pieces(self.scale),
            self.sculpted().looks(materials),
            self.scale,
            &breaks,
        );
        let turn = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), self.yaw.to_radians());

        let mut physics = world.write_resource::<PhysicsResource>();
        // Welded with its foot in the ground, which it passes through until
        // released: the welds hold it where the ground would.
        let body = physics.world.create_body(
            RigidBodyDesc::dynamic()
                .position(foot)
                .rotation(turn)
                .linear_damping(0.02)
                .angular_damping(0.1)
                .ignores_static(true),
        );
        let handles: Vec<Vec<ColliderHandle>> = laid
            .parts
            .iter()
            .map(|part| {
                part.blocks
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

        let mut graph = PartGraph::default();
        let parts: Vec<_> = handles
            .iter()
            .map(|colliders| graph.add_part(colliders.iter().copied()))
            .collect();
        for bond in laid.bonds() {
            graph.bond(Bond {
                a: parts[bond.a],
                b: parts[bond.b],
                anchor: Point3::from(bond.at - moved),
                reach: bond.reach,
                threshold: bond.strength.0,
                toughness: Some(bond.strength.1),
            });
        }
        let mut welds = Vec::new();
        let mut anchor_points = Vec::new();
        for (part, at) in laid.feet() {
            let weld = physics.world.create_constraint(ConstraintKind::world_fixed(
                body,
                foot + turn * at,
                at - moved,
                &turn,
                0.0,
                f32::MAX,
            ));
            graph.tie(weld, parts[part]);
            welds.push(weld);
            anchor_points.push(foot + turn * at - Vector3::y() * ANCHOR_PROBE);
        }

        let brittle = self.brittle(&laid, &handles, &breaks);
        let bubbles = laid.bubbles(&handles);
        let part_looks = PartLooks::new(
            handles
                .iter()
                .zip(laid.parts)
                .map(|(colliders, part)| (colliders[0], Arc::new(part.look))),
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
                constraints: welds,
                anchor_points,
                released_model: None,
            });
        if let Some(brittle) = brittle {
            entity = entity.with(brittle);
        }
        if !bubbles.is_empty() {
            entity = entity.with(GlassBubbles {
                bubbles,
                strength: GLASS_STRENGTH,
                toughness: GLASS_TOUGHNESS,
            });
        }
        entity.build()
    }

    /// What cleaves its brittle blocks, if it has any: each with how its
    /// part looks whole, cut where it breaks and closed with fresh stone.
    fn brittle(
        &self,
        laid: &Laid,
        handles: &[Vec<ColliderHandle>],
        breaks: &BreakFace,
    ) -> Option<BrittleSolid> {
        // Only a part of one block cleaves: its look is that block's.
        let stones: Vec<_> = laid
            .parts
            .iter()
            .zip(handles)
            .filter(|(part, _)| part.blocks.len() == 1)
            .filter_map(|(part, handles)| {
                let block = &part.blocks[0];
                Some((block.stone.clone()?, block.frame, handles[0], &part.look))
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
        let mesher = CarvedPieces::new(blocks, *breaks, |hull| {
            ColliderDesc::convex_hull(hull).with_physical_surface(STONE)
        });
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
        .map(|(name, form)| {
            let stone = OutcropStone::default();
            (name, look(&form.design(1).pieces(1.0), 1.0, &stone))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use specs::Join;

    use super::*;
    use crate::app::breakage;
    use crate::app::spawnables::outcrop::design::{Hold, Limb};
    use crate::app::spawnables::outcrop::form::SpireStyle;
    use crate::app::spawnables::outcrop::laid::Part as Tile;
    use crate::collision::ConvexShape;
    use crate::debug::DebugLines;
    use crate::explosion::Explosion;
    use crate::flinders::Flinder;
    use crate::glass::GlassBubbles;
    use crate::model::MeshPrimitive;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::{ColliderShape, PhysicsImpulseQueue, SequentialStepper, Stepper};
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
            stone: OutcropStone::default(),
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
        let design = def.form.design(def.seed());
        let limb = &design.limbs[1];
        let spike = limb.root.at;
        let out = Vector3::new(spike.x, 0.0, spike.z).normalize();
        let mut world = world();
        let outcrop = def.spawn_on(
            &mut world,
            Point3::origin(),
            &[MaterialId(0), MaterialId(1)],
        );
        // The spike's own colliders still on the outcrop: a corner of the
        // plinth coming away is not the spike breaking off.
        let of_the_spike = |world: &World| {
            colliders_at(world, outcrop)
                .iter()
                .filter(|(_, at)| limb.holds(*at))
                .count()
        };
        assert!(of_the_spike(&world) > 0, "the spike is no part of its own");
        blast(
            &mut world,
            Point3::from(spike + out * 1.2 + Vector3::y() * 0.5),
        );
        assert_eq!(of_the_spike(&world), 0, "the spike held");
        // Its origin follows its centre of mass, which the spike took some of.
        let start = base_after(&mut world, outcrop, 1);
        let end = base_after(&mut world, outcrop, 60);
        assert!((end - start).norm() < 1.0e-2, "the base moved");
    }

    fn dome() -> OutcropDef {
        OutcropDef {
            pos: (0.0, 0.0),
            form: OutcropForm::Dome {
                holes: 3,
                notches: 1,
            },
            scale: 1.0,
            yaw: 0.0,
            seed: Some(7),
            stone: OutcropStone::default(),
        }
    }

    /// Where each collider still on the outcrop's own body is, world space.
    fn colliders_at(world: &World, outcrop: Entity) -> Vec<(ColliderHandle, Vector3<f32>)> {
        let body = world
            .read_storage::<RigidBodyComponent>()
            .get(outcrop)
            .unwrap()
            .0;
        let physics = world.read_resource::<PhysicsResource>();
        let rigid = physics.world.body(body).unwrap();
        rigid
            .colliders()
            .iter()
            .map(|&handle| {
                let collider = physics.world.collider(handle).unwrap();
                let at = collider.world_transform(rigid.position(), rigid.rotation());
                (handle, at.translation.vector)
            })
            .collect()
    }

    /// How many glass bubbles the outcrop still has.
    fn bubbles(world: &World, outcrop: Entity) -> usize {
        world
            .read_storage::<GlassBubbles>()
            .get(outcrop)
            .map_or(0, |glass| glass.bubbles.len())
    }

    /// How many shards are in flight.
    fn shards(world: &World) -> usize {
        world.read_storage::<Flinder>().join().count()
    }

    #[test]
    fn every_form_of_the_catalogue_spawns_and_stands() {
        for (name, form) in OutcropForm::catalogue() {
            let mut world = world();
            let def = OutcropDef { form, ..dome() };
            let outcrop = def.spawn_on(
                &mut world,
                Point3::origin(),
                &[MaterialId(0), MaterialId(1)],
            );
            let start = colliders_at(&world, outcrop);
            step(&mut world, 60);
            let end = colliders_at(&world, outcrop);
            assert_eq!(pieces(&world), 1, "{name} broke standing");
            for ((_, a), (_, b)) in start.iter().zip(&end) {
                assert!((a - b).norm() < 1.0e-3, "{name} moved");
            }
        }
    }

    #[test]
    fn a_dome_is_laid_in_tiles_and_stands_whole() {
        let mut world = world();
        let outcrop = dome().spawn_on(
            &mut world,
            Point3::origin(),
            &[MaterialId(0), MaterialId(1)],
        );
        let colliders = {
            let body = world
                .read_storage::<RigidBodyComponent>()
                .get(outcrop)
                .unwrap()
                .0;
            let physics = world.read_resource::<PhysicsResource>();
            physics.world.body(body).unwrap().colliders().len()
        };
        assert!(colliders > 8, "{colliders} colliders");
        assert_eq!(bubbles(&world, outcrop), 4);
        let start = base_after(&mut world, outcrop, 0);
        let end = base_after(&mut world, outcrop, 120);
        assert!(
            (end - start).norm() < 1.0e-3,
            "it moved {}",
            (end - start).norm()
        );
        assert_eq!(pieces(&world), 1);
        assert_eq!(bubbles(&world, outcrop), 4);
    }

    #[test]
    fn a_blast_a_few_metres_off_bursts_the_glass_and_leaves_the_stone() {
        let mut world = world();
        let outcrop = dome().spawn_on(
            &mut world,
            Point3::origin(),
            &[MaterialId(0), MaterialId(1)],
        );
        blast(&mut world, Point3::new(0.0, 4.2, 0.0));
        assert_eq!(pieces(&world), 1, "the stone broke");
        assert!(bubbles(&world, outcrop) < 4, "no glass burst");
        world.maintain();
        assert!(shards(&world) > 0, "the glass left no shards");
    }

    #[test]
    fn a_blast_against_a_dome_takes_a_bite_and_the_rest_stands() {
        let mut world = world();
        let outcrop = dome().spawn_on(
            &mut world,
            Point3::origin(),
            &[MaterialId(0), MaterialId(1)],
        );
        blast(&mut world, Point3::new(2.1, 0.4, 0.0));
        assert!(pieces(&world) > 1, "the shell held");
        step(&mut world, 1);
        let start = colliders_at(&world, outcrop);
        step(&mut world, 60);
        let end = colliders_at(&world, outcrop);
        let kept: Vec<_> = start
            .iter()
            .filter_map(|(handle, at)| Some((end.iter().find(|(h, _)| h == handle)?.1 - at).norm()))
            .collect();
        assert!(kept.len() > start.len() / 2, "most of it went");
        let drift = kept.iter().copied().fold(0.0, f32::max);
        assert!(drift < 1.0e-2, "the rest moved {drift}");
    }

    fn laid(def: &OutcropDef) -> Laid {
        let materials = [MaterialId(0), MaterialId(1)];
        let design = def.form.design(def.seed());
        let breaks = BreakFace {
            material: materials[0],
            colour: def.stone.fresh().to_vec4(),
            texture_span: 1.0,
        };
        Laid::out(
            &design,
            design.pieces(def.scale),
            def.sculpted().looks(&materials),
            def.scale,
            &breaks,
        )
    }

    /// How far outside `part`'s hull `at` is, in the outcrop's frame: the
    /// furthest it stands ahead of any face, which is near enough for a
    /// point close by. Negative inside.
    fn outside(part: &Tile, at: Vector3<f32>) -> f32 {
        let block = &part.blocks[0];
        let ColliderShape::Convex(ConvexShape::Hull { hull }) = &block.collider.shape else {
            panic!("a tile is a hull");
        };
        let local = block.frame.inverse() * Point3::from(at);
        hull.faces
            .iter()
            .map(|face| {
                face.normal
                    .dot(&(local.coords - hull.vertices[face.vertex_indices[0] as usize]))
            })
            .fold(f32::MIN, f32::max)
    }

    /// The corners of `part`'s hull, in the outcrop's frame.
    fn corners(part: &Tile) -> Vec<Vector3<f32>> {
        let block = &part.blocks[0];
        let ColliderShape::Convex(ConvexShape::Hull { hull }) = &block.collider.shape else {
            panic!("a tile is a hull");
        };
        hull.vertices
            .iter()
            .map(|corner| (block.frame * Point3::from(*corner)).coords)
            .collect()
    }

    /// The box `primitives` reach to, if they draw anything.
    fn reach(primitives: &[MeshPrimitive]) -> Option<(Vector3<f32>, Vector3<f32>)> {
        primitives
            .iter()
            .flat_map(|mesh| mesh.vertices.iter().map(|vertex| vertex.pos))
            .fold(None, |reach, at| {
                let (low, high) = reach.unwrap_or((at, at));
                Some((low.inf(&at), high.sup(&at)))
            })
    }

    /// What holds of the limbs of any outcrop, as `def` lays it, and how
    /// many of them the cuts freed. A limb held by a tile it does not
    /// stand on hangs in the air from it when the tiles under it are blown
    /// away; a part that is two limbs' stone collides as the air between
    /// them too; and a limb that a coarser level cuts otherwise is drawn,
    /// from afar, with its neighbour's stone or not at all.
    fn sound_limbs(name: &str, def: &OutcropDef, laid: &Laid) -> usize {
        /// How near a bond is to both the tiles it joins, m: they meet
        /// there, give or take the grid the meeting was found on.
        const AT_BOTH: f32 = 0.1;
        /// How much of a limb's hull is one limb's own stone.
        const ONE_LIMB_S: f32 = 0.9;
        let design = def.form.design(def.seed());
        let bonds = laid.bonds();
        let is_base = |part: usize| matches!(laid.parts[part].hold, Hold::Base);
        let is_limb = |part: usize| matches!(laid.parts[part].hold, Hold::Limb);
        for root in bonds
            .iter()
            .filter(|bond| is_base(bond.a) && is_limb(bond.b))
        {
            for part in [root.a, root.b] {
                let off = outside(&laid.parts[part], root.at);
                assert!(off < AT_BOTH, "{name}: a root {off} m from a tile it joins");
            }
        }
        // Every part is held, through its bonds, by a tile of the base.
        let mut held: Vec<bool> = (0..laid.parts.len()).map(is_base).collect();
        while bonds.iter().any(|bond| held[bond.a] != held[bond.b]) {
            for bond in &bonds {
                if held[bond.a] != held[bond.b] {
                    (held[bond.a], held[bond.b]) = (true, true);
                }
            }
        }
        assert!(held.iter().all(|held| *held), "{name}: a part hangs free");

        let mut freed = vec![false; design.limbs.len()];
        for part in laid
            .parts
            .iter()
            .filter(|part| matches!(part.hold, Hold::Limb))
        {
            let corners = corners(part);
            let on = |limb: &Limb| {
                corners
                    .iter()
                    .filter(|at| limb.near(*at / def.scale))
                    .count()
            };
            let (whose, most) = (0..design.limbs.len())
                .map(|limb| (limb, on(&design.limbs[limb])))
                .max_by_key(|(_, on)| *on)
                .expect("a limb's part in a design with limbs");
            assert!(
                most as f32 >= ONE_LIMB_S * corners.len() as f32,
                "{name}: a limb's part with {most} of {} corners on one limb",
                corners.len()
            );
            freed[whose] = true;
            let (low, high) = reach(part.look.primitives()).expect("a part draws something");
            for level in 1..=part.look.coarser_levels() {
                let (primitives, strays) = part.look.at_level(level);
                let off = match reach(primitives) {
                    Some((low_here, high_here)) => {
                        (low - low_here).amax().max((high - high_here).amax())
                    }
                    None => (high - low).amax(),
                };
                assert!(
                    off <= 2.0 * strays + 0.005,
                    "{name}: a limb drawn {off} m otherwise at level {level}, which strays {strays}"
                );
            }
        }
        freed.into_iter().filter(|freed| *freed).count()
    }

    /// A limb the cut at its neck did not free is no part: its stone stays
    /// on the base with no hull of its own.
    #[test]
    fn a_form_s_limbs_break_off_as_parts_of_their_own_held_by_the_tiles_they_stand_on() {
        for (name, form) in OutcropForm::catalogue() {
            for seed in [3, 7, 11, 19, 23, 42] {
                let def = OutcropDef {
                    form,
                    seed: Some(seed),
                    ..spires()
                };
                let limbs = def.form.design(seed).limbs.len();
                let freed = sound_limbs(&format!("{name} seed {seed}"), &def, &laid(&def));
                // Limbs set so close that they part nowhere are given up
                // to the base, by the design or by the cut that finds
                // them still joined; a form keeps most of what it asks
                // for.
                let asked = match form {
                    OutcropForm::Spires { spikes, .. } => spikes as usize,
                    OutcropForm::Horns { horns, ring } => horns as usize + ring as usize,
                    _ => 0,
                };
                assert!(limbs + 1 >= asked, "{name} seed {seed}: {limbs} of {asked}");
                assert!(freed + 1 >= limbs, "{name} seed {seed}: {freed} of {limbs}");
            }
        }
    }

    #[test]
    fn limbs_that_run_together_past_their_necks_are_cut_as_no_part_and_at_no_level() {
        let thorns = |spikes: u32, seed: u32| OutcropDef {
            form: OutcropForm::Spires {
                spikes,
                style: SpireStyle::Thorns,
            },
            seed: Some(seed),
            ..spires()
        };
        // Two thorns still joined above where one's neck was lifted to:
        // its cut frees them as one piece, which is neither's, so it
        // stays on the base; the other's cut, higher, frees it alone.
        let joined = thorns(5, 32);
        assert_eq!(joined.form.design(32).limbs.len(), 5);
        assert_eq!(sound_limbs("joined thorns", &joined, &laid(&joined)), 4);
        // Thorns that part at the finest level and run together at a
        // coarser one (the catalogue level's, at its seed there): every
        // limb is freed, and drawn as itself from any distance.
        let far = thorns(4, 3_171_115_734);
        assert_eq!(sound_limbs("thorns joined from afar", &far, &laid(&far)), 4);
    }

    #[cfg(feature = "fit_scenarios")]
    mod fit {
        use nalgebra::Isometry3;

        use super::*;
        use crate::fit::{gauge, look_triangles, Drawn, Fit, Shapes, Tolerance};

        /// How each tile of `def`'s shell fits its own share of the look.
        fn tiles_fitted(def: &OutcropDef) -> Vec<Fit> {
            laid(def)
                .parts
                .iter()
                .filter(|part| matches!(part.hold, Hold::Base))
                .map(|part| {
                    let mut triangles = Vec::new();
                    look_triangles(&part.look, &Isometry3::identity(), &mut triangles);
                    let shape = part.blocks[0].collider.shape.solid().clone();
                    gauge(
                        &Drawn::new(triangles),
                        &Shapes::new([(Isometry3::identity(), shape)]),
                        Tolerance::LOOSE.spacing(),
                    )
                })
                .collect()
        }

        /// A tile is a hull wrapped round its own look: no part of the look
        /// stands out of it past the tolerance, and it bridges the look's
        /// curve by what the tiling lets a tile stray, but for the few at
        /// an opening's rim that are as small as a tile gets.
        #[test]
        fn a_shell_s_tiles_collide_as_they_are_drawn() {
            /// How far a tile's hull may bridge its look, m: what the
            /// tiling aims at, and half as much again for what the grid it
            /// judges by cannot see.
            const BRIDGED: f32 = 0.18;
            /// The share of tiles that may bridge further.
            const AT_A_RIM: f32 = 0.1;
            /// How far a tile's look may stand out of its hull, m: the
            /// tolerance, and what a tile's few corners leave of the
            /// largest tiles' lumps.
            const ROUND_TO: f32 = 0.025;
            let egg = OutcropDef {
                form: OutcropForm::Egg { openings: 2 },
                ..dome()
            };
            let big = OutcropDef {
                scale: 3.5,
                ..dome()
            };
            for (name, def) in [("dome", dome()), ("egg", egg), ("big dome", big)] {
                let fits = tiles_fitted(&def);
                assert!(fits.len() > 16, "{name}: {} tiles", fits.len());
                let sunk = fits.iter().map(|fit| fit.sunk).fold(0.0, f32::max);
                assert!(
                    sunk <= ROUND_TO,
                    "{name}: a tile's look stands {sunk} m out of it"
                );
                let bridging = fits.iter().filter(|fit| fit.proud > BRIDGED).count();
                let worst = fits.iter().map(|fit| fit.proud).fold(0.0, f32::max);
                assert!(
                    bridging as f32 <= AT_A_RIM * fits.len() as f32,
                    "{name}: {bridging} of {} tiles bridge more than {BRIDGED} m, the worst {worst} m",
                    fits.len()
                );
            }
        }
    }
}
