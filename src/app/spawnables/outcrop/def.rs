//! The outcrop spawnable: a sculpted garden rock of a form from the
//! catalogue, welded into the ground, whose limbs a blast breaks off.
//!
//! ```text
//!   form + seed ──▶ Design ──▶ pieces at scale ─┬─▶ Sculpture: the stone
//!                                               │   whole, and each glass
//!                                               └─▶ Laid: the stone's look
//!                                                   cut into tiles, one body,
//!                                                   a part per tile, bonded
//!   ground under the footprint ──▶ foot ──▶ each tile standing in the ground
//!                                           on a footing of its own (a tie)
//! ```
//!
//! It is one compound, welded where it stands. While a weld holds it is a
//! static body that collides as the triangles of its skin, a surface per tile
//! (`crate::held`); a tile that leaves collides as its hull from then on. A
//! blast near a limb (a spike, a horn, the ring) breaks it off at its neck;
//! near a shell it breaks tiles out of the wall, and near a solid base the
//! corners that meet the rest over little stone. A limb's tile or a shell's
//! right beside a blast cleaves into wedges instead, keeping its sculpted
//! skin. The rock loses its hold tile by tile as the ground under each goes,
//! and falls when what is left does not carry it (`crate::footing`).

use std::f32::consts::TAU;
use std::sync::{Arc, LazyLock};

use nalgebra::{Point3, UnitQuaternion, Vector3};
use serde::Deserialize;
use specs::{Builder, Entity, World, WorldExt};

use super::design::{sculpture, Piece, STONE as STONE_SLOT};
use super::form::{OutcropForm, SUNK};
use super::laid::Laid;
use super::stone::OutcropStone;
use crate::app::spawnables::shared::finish::ColliderSurface;
use crate::app::spawnables::shared::rose_stone::STONE;
use crate::app::spawnables::shared::textures::seed_from_ground;
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::cleave::{BrittleSolid, CleaveRule};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::core::error::EngineResult;
use crate::fit::Tolerance;
use crate::footing::{Bed, Footing, TerrainAnchored, BEDDED};
use crate::fracture::{
    Bond, BreakFace, CarvedBlock, CarvedPieces, CompoundFracture, Cuttable, PartGraph, PieceTraits,
};
use crate::glass::GlassBubbles;
use crate::model::{Look, PartLooks};
use crate::physics::{ColliderDesc, ColliderHandle, RigidBodyDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::{Material, MaterialId};
use crate::rendering::substance;
use crate::sculpture::{millimetres, MadeOnce, SculptCache, Sculpted, Sculpture};
use crate::systems::PhysicsResource;
use crate::terrain::{GroundSpot, TerrainWorld};

/// What one outcrop's look is told apart by: its form, its scale in
/// millimetres, its seed, and the paint of its stone.
type LookKey = (OutcropForm, i32, u32, [u32; 5]);

/// Every outcrop's look, by its [`LookKey`].
static LOOKS: LazyLock<SculptCache<LookKey>> = LazyLock::new(SculptCache::new);

/// What one outcrop is laid out as is told apart by: its look, and the paint
/// its breaks are drawn in.
type LaidKey = (LookKey, [u32; 3]);

/// Every outcrop laid out, by its [`LaidKey`], drawn in its sculpture's slots.
static LAID: LazyLock<MadeOnce<LaidKey, Laid>> = LazyLock::new(MadeOnce::new);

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

/// How many times harder a knock a piece that broke off takes than the rock
/// does ([`PieceTraits::toughened`]): a felled spire or horn, up to six
/// tonnes of it, lands whole and can be walked on.
const PIECE_TOUGHNESS: f32 = 20.0;

/// Which of its pieces is its stone, the first of its design's.
const STONE_PIECE: usize = 0;
/// Its sculpture's slots, each standing for the material it will be drawn in:
/// the stone and the glass.
const SLOTS: [MaterialId; 2] = [MaterialId(0), MaterialId(1)];

/// Where round its footprint the ground is felt for its foot, as a share of
/// the footprint's radius, and at how many points.
const FOOT_REACH: f32 = 0.7;
const FOOT_SAMPLES: usize = 8;

/// A sculpted garden rock from the catalogue.
#[derive(Deserialize)]
pub struct OutcropDef {
    /// The ground it stands on.
    pub pos: GroundSpot,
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

    /// What its look is kept by.
    fn look_key(&self) -> LookKey {
        (
            self.form,
            millimetres(self.scale),
            self.seed(),
            self.stone.look_key(),
        )
    }

    /// Its look, sculpted once for its form, scale, seed and stone.
    fn sculpted(&self) -> Arc<Sculpted> {
        LOOKS.get(self.look_key(), || {
            look(&self.pieces(), self.scale, &self.stone)
        })
    }

    /// How a break in it is drawn, in `materials`, its sculpture's slots in
    /// order.
    fn breaks(&self, materials: &[MaterialId]) -> BreakFace {
        BreakFace {
            material: materials[STONE_SLOT.0 as usize],
            colour: self.stone.fresh().to_vec4(),
            texture_span: 1.0,
        }
    }

    /// Itself laid out, once for its look and how its breaks are drawn: in
    /// [`SLOTS`], for each place it stands to draw in materials of its own.
    fn laid(&self) -> Arc<Laid> {
        let fresh = self.stone.fresh().to_vec4();
        let key = (
            self.look_key(),
            [fresh.x, fresh.y, fresh.z].map(f32::to_bits),
        );
        LAID.get_or_make(key, || {
            let design = self.form.design(self.seed());
            let sculpted = self.sculpted();
            Laid::out(
                &design,
                design.pieces(self.scale),
                sculpted.looks(&SLOTS),
                &sculpted.collision_surface(STONE_PIECE, Tolerance::HELD),
                self.scale,
                &self.breaks(&SLOTS),
            )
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

    /// The height its foot is set at near its spot: the lowest ground
    /// round its footprint, so that on a slope no side of it floats. Ground
    /// that falls away from under its middle steeper than 45° is the foot of
    /// a drop it stands over, at a brink or on a spire narrower than itself.
    fn foot_height(&self, terrain: &TerrainWorld) -> Option<f32> {
        let centre = self.pos.ground(terrain)?;
        let reach = FOOT_REACH * self.form.footprint() * self.scale;
        let around = (0..FOOT_SAMPLES).map(|k| {
            let azimuth = TAU * k as f32 / FOOT_SAMPLES as f32;
            (
                self.pos.x + reach * azimuth.cos(),
                self.pos.z + reach * azimuth.sin(),
            )
        });
        Some(
            around
                .filter_map(|(x, z)| terrain.mesh_surface_height_near(x, centre, z))
                .filter(|ground| centre - ground <= reach)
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
        self.laid();
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let foot = {
            let terrain = world.read_resource::<TerrainWorld>();
            self.foot_height(&terrain)
        };
        let Some(foot) = foot else {
            return Vec::new();
        };
        vec![self.spawn_on(world, Point3::new(self.pos.x, foot, self.pos.z), materials)]
    }
}

impl OutcropDef {
    /// Spawn it standing on the ground at `foot`, every tile of it that is in
    /// the ground welded there, drawn in `materials`. In a world with no
    /// terrain the ground is level.
    fn spawn_on(&self, world: &mut World, foot: Point3<f32>, materials: &[MaterialId]) -> Entity {
        let laid = self.laid();
        let looks: Vec<Arc<Look>> = laid
            .parts
            .iter()
            .map(|part| Arc::new(part.look.in_materials(|slot| materials[slot.0 as usize])))
            .collect();
        let turn = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), self.yaw.to_radians());

        let mut physics = world.write_resource::<PhysicsResource>();
        // Static while a weld holds it, and a piece let go of passes through
        // the ground its foot is in only while it has a weld of its own.
        let body = physics.world.create_body(
            RigidBodyDesc::static_body()
                .position(foot)
                .rotation(turn)
                .linear_damping(0.02)
                .angular_damping(0.1)
                .ignores_static(true),
        );
        let handles: Vec<ColliderHandle> = laid
            .parts
            .iter()
            .map(|part| {
                let frame = part.block.frame;
                let collider = part
                    .standing()
                    .offset_translation(frame.translation.vector)
                    .offset_rotation(frame.rotation)
                    .with_physical_surface(STONE);
                physics
                    .world
                    .attach_collider(body, collider)
                    .expect("a body just made takes colliders")
            })
            .collect();

        let mut graph = PartGraph::default();
        let parts: Vec<_> = handles
            .iter()
            .map(|&collider| graph.add_part([collider]))
            .collect();
        for bond in laid.bonds() {
            graph.bond(Bond {
                a: parts[bond.a],
                b: parts[bond.b],
                anchor: Point3::from(bond.at),
                reach: bond.reach,
                threshold: bond.strength.0,
                toughness: Some(bond.strength.1),
            });
        }
        let footings = {
            let terrain = world.try_fetch::<TerrainWorld>();
            let ground = |x, z| match &terrain {
                Some(terrain) => terrain.mesh_surface_height_near(x, foot.y, z),
                None => Some(foot.y),
            };
            let least = BEDDED.min(0.5 * SUNK * self.scale);
            let mut footings = Vec::new();
            for (index, _) in laid.stones() {
                let footing = Bed::of_collider(&physics.world, body, handles[index], ground, least)
                    .and_then(|bed| Footing::weld(&mut physics.world, body, bed));
                for weld in footing.iter().flat_map(|footing| &footing.constraints) {
                    graph.tie(*weld, parts[index]);
                }
                footings.extend(footing);
            }
            footings
        };

        let brittle = self.brittle(&laid, &looks, &handles, &self.breaks(materials));
        let held = laid.held(&handles);
        let bubbles = laid.bubbles(&handles);
        let part_looks = PartLooks::new(handles.iter().copied().zip(looks));
        let model = part_looks
            .drawn(&physics.world, body)
            .expect("an outcrop has stone to draw");
        drop(physics);

        let mut entity = world
            .create_entity()
            .with(Position(foot.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation(turn))
            .with(RigidBodyComponent(body))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .with(part_looks)
            .with(CompoundFracture::new(graph).with_pieces(PieceTraits {
                toughened: PIECE_TOUGHNESS,
                ..PieceTraits::default()
            }))
            .with(TerrainAnchored::on(footings));
        if let Some(held) = held {
            entity = entity.with(held);
        }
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
        looks: &[Arc<Look>],
        handles: &[ColliderHandle],
        breaks: &BreakFace,
    ) -> Option<BrittleSolid> {
        let stones: Vec<_> = laid
            .parts
            .iter()
            .zip(looks)
            .zip(handles)
            .filter_map(|((part, look), &handle)| {
                Some((part.block.stone.clone()?, part.block.frame, handle, look))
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
                look: (*look).clone(),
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
    use std::f32::consts::PI;

    use nalgebra::Point2;
    use specs::{Join, RunNow};

    use super::*;
    use crate::app::breakage;
    use crate::app::spawnables::outcrop::design::{Hold, Limb};
    use crate::app::spawnables::outcrop::form::SpireStyle;
    use crate::app::spawnables::outcrop::laid::Part as Tile;
    use crate::collision::ConvexShape;
    use crate::debug::DebugLines;
    use crate::explosion::Explosion;
    use crate::flinders::Flinder;
    use crate::footing::{Held, Outline, TerrainAnchorSystem, ToppleRule, Verdict};
    use crate::glass::GlassBubbles;
    use crate::held::{HeldTiles, HeldTilesSystem};
    #[cfg(feature = "level_scenarios")]
    use crate::level::loader::shipped_levels;
    use crate::level::loader::{cave_level, CAVE_FLOOR};
    #[cfg(feature = "level_scenarios")]
    use crate::level::{load_level, LevelObject};
    use crate::level::{resolve_placements, Level};
    use crate::level_check::build_terrain;
    use crate::model::MeshPrimitive;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::{
        ColliderShape, PhysicsImpulseQueue, RigidBodyHandle, SequentialStepper, Stepper,
    };
    use crate::terrain::BlastConfig;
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
            pos: (0.0, 0.0).into(),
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
            pos: (0.0, 0.0).into(),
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

    /// None falls back on colliding as its hulls while it stands: each
    /// form's surface divides as its look does, at the scales levels use.
    #[test]
    fn every_form_of_the_catalogue_stands_on_its_skin() {
        for (name, form) in OutcropForm::catalogue() {
            for (scale, seed) in [(0.6, 3), (1.0, 7), (1.2, 11), (3.5, 19)] {
                let def = OutcropDef {
                    form,
                    scale,
                    seed: Some(seed),
                    ..dome()
                };
                assert_stands_on_its_skin(&format!("{name} x{scale}"), &def);
            }
        }
    }

    /// The surface `def`, called `name`, collides as while it stands divides
    /// as its look does, and every tile of its stone has its share.
    fn assert_stands_on_its_skin(name: &str, def: &OutcropDef) {
        let laid = def.laid();
        assert!(laid.division.is_some(), "{name} was not divided");
        for part in &laid.parts {
            let stone = !matches!(part.hold, Hold::Bubble);
            assert_eq!(part.skin.is_some(), stone, "{name}: a tile with no skin");
        }
    }

    /// Two spikes that part above one's neck as drawn, and in the surface
    /// they collide as touch there: that one's cut frees them as one piece,
    /// and itself once the other is off.
    #[test]
    fn spikes_that_touch_only_as_they_collide_are_divided_too() {
        let form = OutcropForm::Spires {
            spikes: 3,
            style: SpireStyle::Finials,
        };
        let def = OutcropDef {
            form,
            scale: 1.7,
            seed: Some(45),
            ..spires()
        };
        assert_stands_on_its_skin("touching spikes", &def);
    }

    /// No outcrop of a shipped level collides as its hulls while it stands.
    #[cfg(feature = "level_scenarios")]
    #[test]
    fn every_outcrop_of_a_shipped_level_stands_on_its_skin() {
        for path in shipped_levels() {
            let level = load_level(&path).expect("shipped level should load");
            let objects = level.segments.iter().flat_map(|segment| &segment.objects);
            for object in objects {
                let LevelObject::Outcrop {
                    pos,
                    form,
                    scale,
                    yaw,
                    seed,
                    stone,
                } = object
                else {
                    continue;
                };
                let def = OutcropDef {
                    pos: *pos,
                    form: *form,
                    scale: *scale,
                    yaw: *yaw,
                    seed: *seed,
                    stone: stone.clone(),
                };
                let name = format!("{form:?} at {pos:?} in {}", path.display());
                assert_stands_on_its_skin(&name, &def);
            }
        }
    }

    /// Level ground carries every form as it is authored, and would still
    /// with a good part of it gone.
    #[test]
    fn every_form_of_the_catalogue_stands_on_its_footings_with_room_to_spare() {
        /// How far inside its support a rock's centre is from its nearest
        /// side, as a share of the radius of a disc as large: at most one.
        const ROOM: f32 = 0.6;
        for (name, form) in OutcropForm::catalogue() {
            for (scale, seed) in [(0.6, 3), (0.7, 5), (1.0, 7), (1.2, 11), (3.5, 19)] {
                let mut world = world();
                let def = OutcropDef {
                    form,
                    scale,
                    seed: Some(seed),
                    ..dome()
                };
                let outcrop = def.spawn_on(
                    &mut world,
                    Point3::origin(),
                    &[MaterialId(0), MaterialId(1)],
                );
                let physics = world.read_resource::<PhysicsResource>();
                let body = body_of(&world, outcrop);
                let colliders = physics.world.body(body).unwrap().colliders();
                let (mass, centre) = physics.world.mass_centre_of(body, colliders).unwrap();
                let centre = Point2::new(centre.x, centre.z);
                let anchored = world.read_storage::<TerrainAnchored>();
                let anchor = anchored.get(outcrop).expect("it is held");
                let name = format!("{name} x{scale}");
                assert_eq!(
                    anchor.verdict(&Held { mass, centre }, &ToppleRule::default()),
                    Verdict::Stands,
                    "{name}"
                );
                let corners = anchor.footings().iter().flat_map(|f| f.outline.corners());
                let support = Outline::round(corners.copied());
                let room = support.margin(centre) / (support.area() / PI).sqrt();
                assert!(room > ROOM, "{name}: its centre has {room} of its support");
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

    /// The bodies of the outcrop's pieces, its own among them.
    fn piece_bodies(world: &World) -> Vec<RigidBodyHandle> {
        (
            &world.read_storage::<PartLooks>(),
            &world.read_storage::<RigidBodyComponent>(),
        )
            .join()
            .map(|(_, body)| body.0)
            .collect()
    }

    fn body_of(world: &World, outcrop: Entity) -> RigidBodyHandle {
        let bodies = world.read_storage::<RigidBodyComponent>();
        bodies.get(outcrop).unwrap().0
    }

    /// Cuts every part whose collider is at a place `gone` names loose.
    fn sever_where(world: &mut World, outcrop: Entity, gone: impl Fn(Vector3<f32>) -> bool) {
        let places = colliders_at(world, outcrop);
        let mut fractures = world.write_storage::<CompoundFracture>();
        let fracture = fractures.get_mut(outcrop).unwrap();
        for (handle, _) in places.iter().filter(|(_, at)| gone(*at)) {
            let part = fracture.graph.part_of(*handle).unwrap();
            fracture.sever(part, Vector3::zeros());
        }
    }

    fn is_static(world: &World, body: RigidBodyHandle) -> bool {
        let physics = world.read_resource::<PhysicsResource>();
        physics.world.body(body).unwrap().is_static()
    }

    #[test]
    fn a_rock_cut_in_two_stands_in_two_held_pieces() {
        let mut world = world();
        let outcrop = dome().spawn_on(
            &mut world,
            Point3::origin(),
            &[MaterialId(0), MaterialId(1)],
        );
        step(&mut world, 1);
        sever_where(&mut world, outcrop, |at| at.x.abs() < 0.45);
        step(&mut world, 1);
        let held: Vec<_> = piece_bodies(&world)
            .into_iter()
            .filter(|&body| is_static(&world, body))
            .collect();
        assert!(held.len() >= 2, "{} pieces are held", held.len());
        let tilings = world.read_storage::<HeldTiles>().count();
        assert_eq!(tilings, held.len(), "a held piece has no tiling");
        let places = |world: &World| -> Vec<Point3<f32>> {
            let physics = world.read_resource::<PhysicsResource>();
            held.iter()
                .map(|body| physics.world.body(*body).unwrap().position())
                .collect()
        };
        let before = places(&world);
        step(&mut world, 60);
        assert_eq!(before, places(&world), "a held piece moved");
        for &body in &held {
            assert!(is_static(&world, body), "a held piece was let go");
        }
    }

    /// Ground at height 0 shaped by `features`, as a level states them.
    fn ground(features: &str) -> TerrainWorld {
        let level = format!(
            r#"
            Level(
                name: "Ground",
                segments: [(
                    name: "main",
                    terrain: Terrain(
                        voxel_size: 0.5,
                        bounds: (min: (-16.0, -8.0, -16.0), max: (16.0, 8.0, 16.0)),
                        base_height: 0.0,
                        material_layers: [(depth: 999.0, material: Dirt)],
                        features: [{features}],
                    ),
                )],
                placements: [Root(segment: "main")],
                player_spawn: (10.0, 2.0, 10.0),
            )
        "#
        );
        let mut level: Level = ron::from_str(&level).expect("the level parses");
        level.frames = resolve_placements(&level).expect("its placement resolves");
        build_terrain(&level)
    }

    /// A big rock on a spire narrower than itself stands on its top, not on
    /// the ground at the spire's foot with the spire through it.
    #[test]
    fn on_a_spire_narrower_than_itself_it_stands_on_top() {
        let terrain = ground("Plateau(min: (-1.0, -1.0), max: (1.0, 1.0), height: 4.0)");
        let big = OutcropDef {
            scale: 2.0,
            ..spires()
        };
        let top = terrain.mesh_surface_height_at(0.0, 0.0).unwrap();
        assert!(top > 3.0, "the spire is {top} m high");
        let foot = big.foot_height(&terrain).unwrap();
        assert!(top - foot < 0.5, "its foot is at {foot} on a top at {top}");
    }

    /// Every footing of a rock that overhangs the spire it stands on is
    /// watched where there is ground: over the drop beside it, the first
    /// change of the terrain there would take the footing.
    #[test]
    fn a_rock_over_a_drop_is_watched_where_it_is_bedded() {
        let spire = "Plateau(min: (-1.0, -1.0), max: (1.0, 1.0), height: 4.0)";
        let egg = OutcropDef {
            form: OutcropForm::Egg { openings: 2 },
            scale: 2.0,
            ..dome()
        };
        for def in [egg, spires()] {
            let mut world = world();
            world.insert(ground(spire));
            let outcrop = def.spawn(&mut world, &[MaterialId(0), MaterialId(1)])[0];
            let terrain = world.read_resource::<TerrainWorld>();
            let anchored = world.read_storage::<TerrainAnchored>();
            let footings = anchored.get(outcrop).expect("it is held").footings();
            assert!(!footings.is_empty(), "it stands on nothing");
            for point in footings.iter().flat_map(|footing| &footing.points) {
                let top = terrain.mesh_surface_height_at(point.x, point.z);
                assert!(
                    top.is_some_and(|top| top >= point.y),
                    "{:?} is watched at {point}, over ground at {top:?}",
                    def.form
                );
            }
        }
    }

    /// In a cave only what stands in its floor holds a rock: under the hill
    /// over it is all of the rock, up to its top.
    #[test]
    fn in_a_cave_it_is_held_by_the_floor() {
        let mut world = world();
        world.insert(build_terrain(&cave_level("None")));
        let rock = OutcropDef {
            pos: (0.0, CAVE_FLOOR, 0.0).into(),
            ..dome()
        };
        let outcrop = rock.spawn(&mut world, &[MaterialId(0), MaterialId(1)])[0];
        let terrain = world.read_resource::<TerrainWorld>();
        let anchored = world.read_storage::<TerrainAnchored>();
        let footings = anchored.get(outcrop).expect("it is held").footings();
        assert!(!footings.is_empty(), "it stands on nothing");
        for point in footings.iter().flat_map(|footing| &footing.points) {
            let floor = terrain.mesh_surface_height_near(point.x, CAVE_FLOOR, point.z);
            assert!(
                floor.is_some_and(|floor| floor >= point.y),
                "it is held at {point}, over the floor at {floor:?}"
            );
        }
    }

    /// Where the ground under a foot goes, the whole outcrop is let go at
    /// once: it moves as one body of hulls, and starts without a jump.
    #[test]
    fn with_its_ground_gone_it_is_let_go_as_its_hulls() {
        let mut world = world();
        world.insert(ground(""));
        let outcrop = spires().spawn(&mut world, &[MaterialId(0), MaterialId(1)])[0];
        let body = body_of(&world, outcrop);
        {
            let mut terrain = world.write_resource::<TerrainWorld>();
            terrain.detonate(Point3::new(0.0, -0.5, 0.0), &BlastConfig::default());
            terrain.update();
        }
        TerrainAnchorSystem.run_now(&world);
        HeldTilesSystem.run_now(&world);

        assert!(!is_static(&world, body), "it hangs over the hole");
        assert_eq!(world.read_storage::<HeldTiles>().count(), 0);
        let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
        let mut lines = DebugLines::default();
        let mut physics = world.write_resource::<PhysicsResource>();
        let terrain = world.read_resource::<TerrainWorld>();
        assert!(physics
            .world
            .body(body)
            .unwrap()
            .colliders()
            .iter()
            .all(|c| matches!(
                physics.world.collider(*c).unwrap().shape(),
                ColliderShape::Convex(_)
            )));
        for frame in 1..=10 {
            stepper.step(
                &mut physics.world,
                1.0 / 60.0,
                &*terrain,
                &[],
                &[],
                &mut lines,
            );
            let speed = physics.world.body(body).unwrap().linear_velocity().norm();
            let falling = 9.81 * frame as f32 / 60.0;
            assert!(
                speed < falling + 0.2,
                "{speed} m/s after {frame} frames of falling"
            );
        }
    }

    /// How far outside `part`'s hull `at` is, in the outcrop's frame: the
    /// furthest it stands ahead of any face, which is near enough for a
    /// point close by. Negative inside.
    fn outside(part: &Tile, at: Vector3<f32>) -> f32 {
        let block = &part.block;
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
        let block = &part.block;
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

    /// No tile of a base collides, once loose, as any of a limb, though the
    /// base's stone may rise past the neck round the limb's foot: a hull that
    /// took in some of the foot would start in the limb.
    #[test]
    fn a_tile_of_the_base_stands_clear_of_every_limb() {
        let mut pairs = 0;
        for (name, form) in OutcropForm::catalogue() {
            for (seed, scale) in [(7, 1.0), (3, 1.2), (19, 3.5)] {
                let def = OutcropDef {
                    form,
                    seed: Some(seed),
                    scale,
                    ..dome()
                };
                let laid = def.laid();
                let held_as = |base: bool| {
                    laid.parts.iter().enumerate().filter(move |(_, part)| {
                        matches!((&part.hold, base), (Hold::Base, true) | (Hold::Limb, false))
                    })
                };
                for ((a, base), (b, limb)) in
                    held_as(true).flat_map(|base| held_as(false).map(move |limb| (base, limb)))
                {
                    pairs += 1;
                    let (hull, root) = (&base.block, &limb.block);
                    let at = root.frame.translation.vector;
                    let mut drawn = limb
                        .look
                        .primitives()
                        .iter()
                        .flat_map(|mesh| mesh.vertices.iter().map(|vertex| vertex.pos + at));
                    assert!(
                        !hull.overlaps(root) && !drawn.any(|corner| hull.holds(&corner)),
                        "{name} seed {seed} x{scale}: tile {a} has some of limb tile {b} in it"
                    );
                }
            }
        }
        assert!(pairs > 1000, "{pairs} pairs");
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
                let freed = sound_limbs(&format!("{name} seed {seed}"), &def, &def.laid());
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

    /// A tile of `def` cut loose with no blast, and nothing else of it
    /// changed but its glass, which is set into the stone round it, taken out:
    /// how far the tile goes in the first step, m. `None` past the last tile,
    /// and zero for one that starts in the ground and comes up out of it.
    fn thrown(def: &OutcropDef, tile: usize) -> Option<f32> {
        let mut world = world();
        let outcrop = def.spawn_on(
            &mut world,
            Point3::origin(),
            &[MaterialId(0), MaterialId(1)],
        );
        let body = body_of(&world, outcrop);
        if let Some(glass) = world.write_storage::<GlassBubbles>().remove(outcrop) {
            let physics = &mut world.write_resource::<PhysicsResource>().world;
            for bubble in glass.bubbles {
                physics.detach_collider(body, bubble.collider);
            }
            let kept = physics.body(body).unwrap().colliders().to_vec();
            let mut fractures = world.write_storage::<CompoundFracture>();
            fractures.get_mut(outcrop).unwrap().retain(&kept);
        }
        let (handle, stood) = *colliders_at(&world, outcrop).get(tile)?;
        {
            let physics = world.read_resource::<PhysicsResource>();
            let solid = physics.world.collider(handle).unwrap().shape().solid();
            let ConvexShape::Hull { hull } = solid else {
                panic!("a tile is a hull");
            };
            // An outcrop stands unturned about any axis but the upright.
            if hull.vertices.iter().any(|corner| stood.y + corner.y < 0.0) {
                return Some(0.0);
            }
        }
        {
            let mut fractures = world.write_storage::<CompoundFracture>();
            let fracture = fractures.get_mut(outcrop).unwrap();
            let part = fracture.graph.part_of(handle).unwrap();
            fracture.sever(part, Vector3::zeros());
        }
        step(&mut world, 2);
        let physics = world.read_resource::<PhysicsResource>();
        let bodies = world.read_storage::<RigidBodyComponent>();
        let mut pieces = bodies.join().filter_map(|body| physics.world.body(body.0));
        let loose = pieces
            .find(|rigid| rigid.is_dynamic() && rigid.colliders().contains(&handle))
            .expect("the tile is loose");
        let collider = physics.world.collider(handle).unwrap();
        let pose = collider.world_transform(loose.position(), loose.rotation());
        Some((pose.translation.vector - stood).norm())
    }

    /// Nothing of the rock round a tile cut loose, which it meets nowhere,
    /// throws it out of its place.
    #[test]
    fn a_tile_cut_loose_starts_where_it_stood() {
        let horns = OutcropForm::catalogue()
            .into_iter()
            .find(|(_, form)| matches!(form, OutcropForm::Horns { .. }))
            .expect("there are horns")
            .1;
        let rocks = [
            dome(),
            OutcropDef {
                scale: 3.5,
                ..dome()
            },
            OutcropDef {
                form: horns,
                ..dome()
            },
            spires(),
        ];
        for def in &rocks {
            let gone: Vec<f32> = (0..).map_while(|tile| thrown(def, tile)).collect();
            assert!(gone.len() > 20, "{} tiles", gone.len());
            let far: Vec<(usize, &f32)> = gone
                .iter()
                .enumerate()
                .filter(|(_, m)| **m > 0.01)
                .collect();
            assert!(
                far.is_empty(),
                "{:?} x{}, tile and metres: {far:?}",
                def.form,
                def.scale
            );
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
        assert_eq!(sound_limbs("joined thorns", &joined, &joined.laid()), 4);
        // Thorns that part at the finest level and run together at a
        // coarser one (the catalogue level's, at its seed there): every
        // limb is freed, and drawn as itself from any distance.
        let far = thorns(4, 3_171_115_734);
        assert_eq!(sound_limbs("thorns joined from afar", &far, &far.laid()), 4);
    }

    #[cfg(feature = "fit_scenarios")]
    mod fit {
        use nalgebra::Isometry3;

        use super::*;
        use crate::fit::{gauge, look_triangles, Drawn, Fit, Shapes, Tolerance};

        /// How each tile of `def`'s shell fits its own share of the look.
        fn tiles_fitted(def: &OutcropDef) -> Vec<Fit> {
            def.laid()
                .parts
                .iter()
                .filter(|part| matches!(part.hold, Hold::Base))
                .map(|part| {
                    let mut triangles = Vec::new();
                    look_triangles(&part.look, &Isometry3::identity(), &mut triangles);
                    let shape = part.block.collider.shape.solid().clone();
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
