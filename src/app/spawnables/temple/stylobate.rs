//! The temple's stepped floor, laid in paving blocks that each stand on the
//! ground alone.
//!
//! ```text
//!   Stylobate ── sculpture ──▶ a dressed stone per course (`paving`) ── drawn
//!             ── bulk ───────▶ one stepped solid ─┐
//!             ── plan ───────▶ CutPlan ───────────┴─▶ Laid: a course of a
//!                                                     block per tile
//!   once a column bay: joints right through          │
//!   round the rim: each block in its courses too     ▼
//!                     a static body per block, its courses as the triangles
//!                     of their skins (`crate::held`), on a footing of its own
//! ```
//!
//! One floor would be a body 28 m long over thousands of the terrain's
//! triangles, once loose. A block is let go of when the ground under its
//! middle goes, and falls alone, with what stood on it. One close to a blast
//! cracks in two (`cleave::BrittleSolid`), a slab still in the ground
//! standing on a footing of its own.

use std::sync::{Arc, LazyLock};

use nalgebra::{Isometry3, Point3, Vector2, Vector3};
use specs::{Builder, Entity, World, WorldExt};

use super::def::{marble_breaks, MARBLE_SLOT, PAVING_STONE, STONE};
use super::paving::Paver;
use crate::cleave::{BrittleSolid, CleaveRule};
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::fit::{Division, Tolerance, Wrapped};
use crate::footing::{Bed, Footing, TerrainAnchored, BEDDED};
use crate::fracture::{
    let_go, Bond, BreakFace, CarvedBlock, CarvedPieces, CompoundFracture, Cuttable, PartGraph,
};
use crate::held::{HeldTiles, Skin};
use crate::model::{Look, PartLooks};
use crate::physics::{ColliderDesc, ColliderHandle, RigidBodyDesc, RigidBodyHandle};
use crate::rendering::material::MaterialId;
use crate::rendering::substance::ColliderSubstance;
use crate::sculpture::{flats_merged, millimetres, MadeOnce, Part, Sculpture};
use crate::shape::{Stepped, SurfaceUvs, Tier};
use crate::systems::PhysicsResource;
use crate::terrain::TerrainWorld;
use crate::tiling::{CutPlan, CutTree, LookCutter, SurfaceCutter, TileBuilder};

/// How far below the ground it is laid from it reaches, m: what the ground
/// holds it by, and what closes the gap under it where the ground dips.
const SUNK: f32 = 0.35;
/// How far above a tread the course over it is cut off, m: cut at the tread
/// itself, the tread would go with the course above, whose hull would then
/// reach out over it.
const OVER_TREAD: f32 = 0.002;
/// Most corners of a course's hull. It is a box, but what it is wrapped round
/// has corners along its edges too, where the cuts met them: held to eight, a hull may
/// keep one of those and lose one of the box's.
const MOST_CORNERS: usize = 24;

/// How a course cracks: under a blast of this many N·s/m², a grenade's
/// within 2 m of its middle, in two, and never again. Every loose slab
/// touches all those round it, so more or smaller ones make a pile that is
/// slow to solve. Ones this large span the crater of a grenade or two: the
/// floor breaks up under a barrage, and no sooner.
const CRACKING: CleaveRule = CleaveRule {
    threshold: 1350.0,
    pieces: 2,
    tilt: 12.0,
    min_volume: 0.3,
};
/// How many times that a knock must be, in N·s, to crack one: a column
/// falling its own height does, and one that rocks on it does not.
const TOUGHENED: f32 = 20.0;
/// How far a bond between two courses of a block reaches, m.
const BED_REACH: f32 = 1.0;

/// What shapes a stylobate, in millimetres: the key it is kept by.
type Key = Vec<i32>;

/// Every stylobate laid out.
static LAID: LazyLock<MadeOnce<Key, Laid>> = LazyLock::new(MadeOnce::new);

/// A stepped stone floor, about the middle of the ground it is laid on.
#[derive(Debug, Clone)]
pub(super) struct Stylobate {
    /// Half the size of its top along x and z.
    pub half: Vector2<f32>,
    /// How many steps it rises in.
    pub steps: u32,
    /// How high each is.
    pub rise: f32,
    /// How far each stands out past the one above.
    pub tread: f32,
    /// Where its blocks part, along x and along z.
    pub joints: [Vec<f32>; 2],
}

/// A course of a block: a tile of the stylobate.
struct Course {
    /// How it looks, about the middle of its hull.
    look: Look,
    /// What it collides as while its block is held.
    skin: Skin,
    /// What it collides as once its block is loose, in the stylobate's frame.
    hull: Wrapped,
}

/// A stylobate laid out, drawn in its sculpture's slots.
pub(super) struct Laid {
    /// Each block's courses, from the ground up.
    blocks: Vec<Vec<Course>>,
    division: Arc<Division>,
}

impl Stylobate {
    fn key(&self) -> Key {
        let sizes = [self.half.x, self.half.y, self.rise, self.tread];
        let joints = self.joints.iter().flatten();
        let lengths = sizes.iter().chain(joints).map(|&m| millimetres(m));
        lengths.chain([self.steps as i32]).collect()
    }

    /// The heights its rim's courses part at, from the lowest: a hair over
    /// each tread, its top left out.
    fn beds(&self) -> Vec<f32> {
        (1..self.steps)
            .map(|step| step as f32 * self.rise + OVER_TREAD)
            .collect()
    }

    /// It as it is drawn: a part to each course of each block, in the order
    /// the plan parts them.
    pub fn sculpture(&self) -> Sculpture {
        self.pavers()
            .iter()
            .fold(Sculpture::new(), |floor, paver| floor.part(paver.part()))
    }

    /// The stone of each course of each block, in the order the plan parts
    /// them.
    fn pavers(&self) -> Vec<Paver> {
        let [x, z] = self.joints.each_ref().map(Vec::len);
        let mut pavers = Vec::new();
        for (i, j) in (0..=x).flat_map(|i| (0..=z).map(move |j| (i, j))) {
            let courses = self.courses_at(i, j);
            for course in 0..courses {
                let inside = courses == 1;
                let below = self.steps as usize - 1 - course;
                let out = if inside {
                    0.0
                } else {
                    below as f32 * self.tread
                };
                let ([west, east], [north, south]) =
                    (self.between(0, i, out), self.between(1, j, out));
                let foot = if course == 0 {
                    -SUNK
                } else {
                    course as f32 * self.rise
                };
                let top = if inside {
                    self.steps
                } else {
                    course as u32 + 1
                };
                pavers.push(Paver {
                    low: Vector3::new(west, foot, north),
                    high: Vector3::new(east, top as f32 * self.rise, south),
                    joined: [[i > 0, i < x], [j > 0, j < z]],
                    index: pavers.len(),
                    inlaid: inside,
                });
            }
        }
        pavers
    }

    /// Where the `index`th block along `axis` (x, then z) begins and ends, in
    /// a course that reaches `out` past the top all round.
    fn between(&self, axis: usize, index: usize, out: f32) -> [f32; 2] {
        let (joints, edge) = (&self.joints[axis], self.half[axis] + out);
        let begins = index.checked_sub(1).map_or(-edge, |before| joints[before]);
        [begins, joints.get(index).copied().unwrap_or(edge)]
    }

    /// What it fills: one stepped solid, which it is cut from and collides as.
    fn bulk(&self) -> Sculpture {
        let tiers = (0..self.steps)
            .map(|step| Tier {
                half: self
                    .half
                    .add_scalar((self.steps - 1 - step) as f32 * self.tread),
                top: (step + 1) as f32 * self.rise,
            })
            .collect();
        let solid = Stepped::new(-SUNK, tiers, SurfaceUvs::Fitted);
        Sculpture::new().part(Part::new().shape(solid, STONE))
    }

    /// How many courses each block is laid in, in the order the plan parts
    /// them: as many as there are steps round the rim, where the steps make
    /// it a stair, and one inside it.
    fn courses(&self) -> Vec<usize> {
        let [x, z] = self.joints.each_ref().map(Vec::len);
        (0..=x)
            .flat_map(|i| (0..=z).map(move |j| (i, j)))
            .map(|(i, j)| self.courses_at(i, j))
            .collect()
    }

    fn courses_at(&self, i: usize, j: usize) -> usize {
        let [x, z] = self.joints.each_ref().map(Vec::len);
        let on_the_rim = i == 0 || i == x || j == 0 || j == z;
        if on_the_rim {
            self.steps as usize
        } else {
            1
        }
    }

    /// Where it is cut: into blocks at its joints, and each block of the rim
    /// into courses over the treads.
    fn plan(&self) -> CutPlan {
        let beds = self.beds();
        let [x, z] = &self.joints;
        let cuts = CutTree::slabs(Vector3::x(), x, |i| {
            CutTree::slabs(Vector3::z(), z, |j| match self.courses_at(i, j) {
                1 => CutTree::Tile,
                _ => CutTree::slabs(Vector3::y(), &beds, |_| CutTree::Tile),
            })
        });
        CutPlan::new(cuts, Vec::new())
    }

    /// Itself laid out, once for its size.
    pub fn laid(&self) -> Arc<Laid> {
        LAID.get_or_make(self.key(), || self.lay())
    }

    fn lay(&self) -> Laid {
        // A sculpture's slots stand for the materials it will be drawn in.
        let slots = [STONE, MARBLE_SLOT].map(|slot| MaterialId(slot.0 as u32));
        let dressed = self.sculpture().sculpt().looks(&slots);
        let bulk = self.bulk().sculpt();
        let whole = bulk.looks(&slots).swap_remove(0);
        let surface = bulk.collision_surface(0, Tolerance::HELD);
        let plan = self.plan();

        let breaks = &marble_breaks(slots[MARBLE_SLOT.0]);
        let looks = plan
            .deal_at_once(LookCutter { breaks }, whole)
            .into_iter()
            .map(|look| look.as_ref().map(flats_merged))
            .collect();
        let tiles = TileBuilder::new(MOST_CORNERS).build(&plan, looks, &[]);
        let mut cutter =
            SurfaceCutter::new(Division::of(&surface).expect("a stepped solid is closed"));
        let ids = plan.deal(&mut cutter, Division::WHOLE);
        let division = cutter.divided().expect("a cut square across a box closes");

        let (loose, about): (Vec<(Look, Wrapped)>, Vec<_>) = tiles
            .into_iter()
            .zip(dressed)
            .zip(ids)
            .map(|((tile, look), id)| {
                let hull = tile
                    .and_then(|tile| tile.hull)
                    .expect("every course is a box of stone");
                let middle = hull.frame.translation.vector;
                let id = id.expect("the surface is cut as the look is");
                ((look.moved(-middle), hull), (id, Point3::from(middle)))
            })
            .unzip();
        let mut courses = loose
            .into_iter()
            .zip(Skin::all(&division, &about))
            .map(|((look, hull), skin)| Course { look, skin, hull });
        let blocks = self
            .courses()
            .into_iter()
            .map(|count| courses.by_ref().take(count).collect())
            .collect();
        Laid {
            blocks,
            division: Arc::new(division),
        }
    }

    /// Lays it on the ground at `at`, drawn in `materials`: an entity a
    /// block, each held where the ground holds it and let go of where there
    /// is none. In a world with no terrain the ground is level.
    pub fn spawn(
        &self,
        world: &mut World,
        at: Point3<f32>,
        materials: &[MaterialId],
    ) -> Vec<Entity> {
        let laid = self.laid();
        let blocks: Vec<(RigidBodyHandle, Vec<ColliderHandle>)> = {
            let mut physics = world.write_resource::<PhysicsResource>();
            laid.blocks
                .iter()
                .map(|courses| block_body(&mut physics, courses, at))
                .collect()
        };
        let handles = blocks.iter().flat_map(|(_, colliders)| colliders);
        let skins = laid.blocks.iter().flatten().map(|course| &course.skin);
        let held = HeldTiles::new(laid.division.clone(), skins.zip(handles.copied()));

        let breaks = marble_breaks(materials[MARBLE_SLOT.0]);
        laid.blocks
            .iter()
            .zip(blocks)
            .map(|(courses, (body, colliders))| {
                let block = Block {
                    body,
                    looks: courses
                        .iter()
                        .map(|course| {
                            Arc::new(course.look.in_materials(|slot| materials[slot.0 as usize]))
                        })
                        .collect(),
                    held: held.on_body_of(&colliders),
                    courses,
                    colliders,
                };
                block.spawn(world, at.y, breaks)
            })
            .collect()
    }
}

/// A static body of a block's `courses`, of a stylobate at `at`.
fn block_body(
    physics: &mut PhysicsResource,
    courses: &[Course],
    at: Point3<f32>,
) -> (RigidBodyHandle, Vec<ColliderHandle>) {
    let middle = centre_of_mass(courses);
    let body = physics.world.create_body(
        RigidBodyDesc::static_body()
            .position(at + middle)
            .ignores_static(true),
    );
    let attach = |course: &Course| {
        let hull = &course.hull;
        let collider = course
            .skin
            .collider(hull.hull.clone(), PAVING_STONE.physics.density)
            .offset_translation(hull.frame.translation.vector - middle)
            .offset_rotation(hull.frame.rotation)
            .of(&PAVING_STONE);
        physics
            .world
            .attach_collider(body, collider)
            .expect("a body just made takes colliders")
    };
    (body, courses.iter().map(attach).collect())
}

/// Where the centre of mass of a block's `courses` is, in the stylobate's
/// frame.
fn centre_of_mass(courses: &[Course]) -> Vector3<f32> {
    let weighed = courses.iter().map(|course| {
        let volume = course.hull.hull.compute_volume();
        (volume, volume * course.hull.frame.translation.vector)
    });
    let (volume, moment) = weighed.fold((0.0, Vector3::zeros()), |sum, course| {
        (sum.0 + course.0, sum.1 + course.1)
    });
    moment / volume
}

/// A block given its body, a collider and a look to each of its courses.
struct Block<'a> {
    courses: &'a [Course],
    body: RigidBodyHandle,
    colliders: Vec<ColliderHandle>,
    looks: Vec<Arc<Look>>,
    held: HeldTiles,
}

impl Block<'_> {
    /// Its courses as the parts of a compound, each bonded to the one it
    /// lies on.
    fn graph(&self) -> PartGraph {
        let mut graph = PartGraph::default();
        let middle = centre_of_mass(self.courses);
        let at = |course: &Course| course.hull.frame.translation.vector - middle;
        let parts: Vec<_> = self
            .colliders
            .iter()
            .map(|&c| graph.add_part([c]))
            .collect();
        for (pair, courses) in parts.windows(2).zip(self.courses.windows(2)) {
            graph.bond(Bond {
                a: pair[0],
                b: pair[1],
                anchor: Point3::from((at(&courses[0]) + at(&courses[1])) * 0.5),
                reach: BED_REACH,
                threshold: CRACKING.threshold,
                toughness: Some(CRACKING.threshold * TOUGHENED),
            });
        }
        graph
    }

    /// What cracks its courses, each piece drawn as its share of the course
    /// and showing `breaks` where it parted.
    fn brittle(&self, breaks: BreakFace) -> BrittleSolid {
        let middle = centre_of_mass(self.courses);
        let frames = self.courses.iter().map(|course| {
            let frame = course.hull.frame;
            Isometry3::from_parts((frame.translation.vector - middle).into(), frame.rotation)
        });
        let blocks: Vec<CarvedBlock> = self
            .courses
            .iter()
            .zip(frames)
            .zip(&self.looks)
            .map(|((course, frame), look)| CarvedBlock {
                hull: course.hull.hull.clone(),
                frame,
                look: look.clone(),
            })
            .collect();
        let centres: Vec<_> = blocks.iter().map(|b| b.frame.translation.vector).collect();
        let pieces = CarvedPieces::new(blocks, breaks, |hull| {
            ColliderDesc::convex_hull(hull).of(&PAVING_STONE)
        });
        let cuttable = self
            .colliders
            .iter()
            .zip(centres)
            .fold(Cuttable::new(Arc::new(pieces)), |cuttable, (&c, centre)| {
                cuttable.with(c, centre)
            });
        BrittleSolid::new(CRACKING, cuttable)
    }

    /// Its entity, on ground at height `level`: standing on a footing if it
    /// is in the ground there, and loose if not.
    fn spawn(self, world: &mut World, level: f32, breaks: BreakFace) -> Entity {
        let mut fracture = CompoundFracture::new(self.graph());
        fracture.toughened = TOUGHENED;
        let brittle = self.brittle(breaks);
        let Self {
            body,
            colliders,
            looks,
            held,
            ..
        } = self;
        let lowest = colliders[0];
        let mut looks = PartLooks::new(colliders.into_iter().zip(looks));

        let mut physics = world.write_resource::<PhysicsResource>();
        let footing = {
            let terrain = world.try_fetch::<TerrainWorld>();
            let ground = |x, z| match &terrain {
                Some(terrain) => terrain.mesh_surface_height_near(x, level, z),
                None => Some(level),
            };
            Bed::of_collider(&physics.world, body, lowest, ground, BEDDED)
                .and_then(|bed| Footing::weld(&mut physics.world, body, bed))
        };
        match (&footing, fracture.graph.part_of(lowest)) {
            (Some(footing), Some(part)) => {
                for weld in &footing.constraints {
                    fracture.graph.tie(*weld, part);
                }
            }
            _ => let_go(
                &mut physics.world,
                body,
                Some(&mut fracture),
                Some(&mut looks),
            ),
        }
        let position = physics
            .world
            .body(body)
            .expect("a block's body was just made")
            .position();
        let model = looks
            .drawn(&physics.world, body)
            .expect("a block has stone to draw");
        drop(physics);

        let entity = world
            .create_entity()
            .with(Position(position.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation::default())
            .with(RigidBodyComponent(body))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .with(looks)
            .with(fracture)
            .with(brittle);
        match footing {
            Some(footing) => entity
                .with(held)
                .with(TerrainAnchored::on(vec![footing]))
                .build(),
            None => entity.build(),
        }
    }
}

#[cfg(test)]
mod tests {
    use specs::Join;

    use super::*;
    use crate::app::breakage;
    use crate::app::spawnables::temple::TempleDef;
    use crate::app::spawnables::Spawnable;
    use crate::level::{resolve_placements, Level};
    use crate::level_check::build_terrain;
    use crate::terrain::BlastConfig;
    use crate::time::Time;

    const FRAME_DT: f32 = 1.0 / 60.0;

    /// Level ground at 0, half a metre a voxel, with `volumes` in it.
    fn ground(volumes: &str) -> TerrainWorld {
        let ron = format!(
            r#"
            Level(
                name: "Temple",
                segments: [(
                    name: "main",
                    terrain: Terrain(
                        voxel_size: 0.5,
                        bounds: (min: (-32.0, -16.0, -32.0), max: (32.0, 24.0, 32.0)),
                        base_height: 0.0,
                        features: [],
                        volumes: [{volumes}],
                    ),
                    objects: [],
                )],
                placements: [Root(segment: "main")],
                player_spawn: (0.0, 2.0, 0.0),
            )
            "#
        );
        let mut level: Level = ron::from_str(&ron).expect("the level parses");
        level.frames = resolve_placements(&level).expect("the placement resolves");
        build_terrain(&level)
    }

    /// A temple of the default size on `terrain`: its world, and its floor's
    /// blocks.
    fn temple(terrain: TerrainWorld) -> (World, Vec<Entity>) {
        let mut world = World::new();
        breakage::register(&mut world);
        world.insert(Time::fixed(FRAME_DT));
        world.insert(PhysicsResource::default());
        world.insert(terrain);
        let def = TempleDef {
            pos: (0.0, 0.0, 0.0),
            column_height: TempleDef::default_column_height(),
            front_columns: TempleDef::default_front_columns(),
            side_columns: TempleDef::default_side_columns(),
        };
        let materials: Vec<_> = (0..def.material_count() as u32).map(MaterialId).collect();
        def.spawn(&mut world, &materials);
        let anchored = world.read_storage::<TerrainAnchored>();
        let blocks = (&world.entities(), &anchored)
            .join()
            .map(|(entity, _)| entity)
            .collect();
        drop(anchored);
        (world, blocks)
    }

    fn blast(world: &mut World, at: Point3<f32>) {
        let mut terrain = world.write_resource::<TerrainWorld>();
        terrain.detonate(at, &BlastConfig::default());
        terrain.update();
    }

    /// Whether each of `blocks` stands, with where it is.
    fn standing(world: &World, blocks: &[Entity]) -> Vec<(bool, Point3<f32>)> {
        let bodies = world.read_storage::<RigidBodyComponent>();
        let physics = world.read_resource::<PhysicsResource>();
        blocks
            .iter()
            .map(|&block| {
                let body = physics.world.body(bodies.get(block).unwrap().0).unwrap();
                (body.is_static(), body.position())
            })
            .collect()
    }

    /// A floor is cut some ten times each way, and every cut splits the
    /// flat faces it crosses; its courses are drawn as the boxes they are.
    #[test]
    fn its_courses_are_drawn_in_few_triangles() {
        let joints = |half: i32| (-half..=half).map(|at| 1.5 * at as f32).collect();
        let floor = Stylobate {
            half: Vector2::new(8.4, 13.0),
            steps: 3,
            rise: 0.33,
            tread: 0.4,
            joints: [joints(4), joints(7)],
        };
        let laid = floor.laid();
        let courses: Vec<&Course> = laid.blocks.iter().flatten().collect();
        let triangles: usize = courses
            .iter()
            .flat_map(|course| course.look.primitives())
            .map(|primitive| primitive.mesh.indices.len() / 3)
            .sum();
        let each = triangles / courses.len();
        assert!((60..130).contains(&each), "{each} triangles a course");
        // From afar, square-edged boxes with their bands.
        for course in courses {
            let (far, strays) = course.look.at_level(1);
            let drawn: usize = far.iter().map(|p| p.mesh.indices.len() / 3).sum();
            assert!(drawn <= 60, "{drawn} triangles from afar");
            assert!((0.005..0.03).contains(&strays), "{strays} m off");
        }
    }

    /// Each course is drawn as the stone dressed for it: it reaches as far as
    /// the hull it collides as, less its cut-back edges, every way.
    #[test]
    fn its_courses_are_drawn_where_they_collide() {
        let floor = Stylobate {
            half: Vector2::new(3.0, 4.0),
            steps: 3,
            rise: 0.3,
            tread: 0.4,
            joints: [vec![-1.0, 1.0], vec![-2.0, 0.0, 2.0]],
        };
        for course in floor.laid().blocks.iter().flatten() {
            let drawn: Vec<Vector3<f32>> = course
                .look
                .primitives()
                .iter()
                .flat_map(|primitive| primitive.mesh.vertices.iter().map(|v| v.pos))
                .collect();
            let turn = course.hull.frame.rotation;
            for way in [Vector3::x(), Vector3::y(), Vector3::z()] {
                for way in [way, -way] {
                    let look = drawn.iter().map(|at| at.dot(&way)).fold(f32::MIN, f32::max);
                    let hull = course.hull.hull.vertices.iter();
                    let hull = hull
                        .map(|at| (turn * *at).dot(&way))
                        .fold(f32::MIN, f32::max);
                    assert!((look - hull).abs() < 0.01, "{look} against {hull}");
                }
            }
        }
    }

    #[test]
    fn its_blocks_fill_it() {
        let floor = Stylobate {
            half: Vector2::new(3.0, 4.0),
            steps: 3,
            rise: 0.3,
            tread: 0.4,
            joints: [vec![-1.0, 1.0], vec![-2.0, 0.0, 2.0]],
        };
        let laid = floor.laid();
        assert_eq!(laid.blocks.len(), 12);
        let inside = laid.blocks.iter().filter(|courses| courses.len() == 1);
        assert_eq!(inside.count(), 2, "one course within the rim");
        let stone: f32 = laid
            .blocks
            .iter()
            .flatten()
            .map(|course| course.hull.hull.compute_volume())
            .sum();
        let steps = 7.6 * 9.6 * (0.3 + SUNK) + 6.8 * 8.8 * 0.3 + 6.0 * 8.0 * 0.3;
        assert!(
            (stone - steps).abs() < 0.006 * steps,
            "{stone} of {steps} m³"
        );
    }

    /// The ground going from under the middle of a block takes the blocks over
    /// it and no other, though there is a roof of ground over them all:
    /// what is asked after is the ground a footing stands in.
    #[test]
    fn a_blast_under_it_lets_go_of_the_blocks_over_it_alone() {
        let roof =
            "Island(center: (0.0, 20.0, 0.0), half_extents: (20.0, 2.0, 20.0), edge_noise: 0.0)";
        let (mut world, blocks) = temple(ground(roof));
        assert_eq!(blocks.len(), 6 * 9);
        assert!(standing(&world, &blocks).iter().all(|(stands, _)| *stands));

        let under = standing(&world, &blocks)
            .iter()
            .map(|(_, at)| Point3::new(at.x, -0.5, at.z))
            .min_by(|a, b| a.x.hypot(a.z).total_cmp(&b.x.hypot(b.z)))
            .unwrap();
        blast(&mut world, under);
        breakage::run(&mut world);

        let after = standing(&world, &blocks);
        let near = |at: &Point3<f32>| (at.x - under.x).hypot(at.z - under.z);
        let loose: Vec<f32> = after.iter().filter(|b| !b.0).map(|b| near(&b.1)).collect();
        assert!(!loose.is_empty(), "no block was let go of");
        assert!(loose.iter().all(|&away| away < 6.0), "{loose:?}");
        let held = world.read_storage::<HeldTiles>();
        for (&block, (stands, _)) in blocks.iter().zip(&after) {
            assert_eq!(held.contains(block), *stands);
        }
    }

    #[cfg(feature = "physics_scenarios")]
    mod scenarios {
        use rayon::prelude::*;

        use super::*;
        use crate::debug::DebugLines;
        use crate::explosion::Explosion;
        use crate::physics::{PhysicsImpulseQueue, SequentialStepper, Stepper};

        /// Steps the temple on its terrain.
        fn step(world: &mut World, seconds: f32) {
            let mut stepper = SequentialStepper::new(1.0 / 240.0, 12);
            let mut lines = DebugLines::default();
            for _ in 0..(seconds / FRAME_DT) as usize {
                let shoves: Vec<_> = world
                    .write_resource::<PhysicsImpulseQueue>()
                    .drain()
                    .collect();
                {
                    let terrain = world.read_resource::<TerrainWorld>();
                    let mut physics = world.write_resource::<PhysicsResource>();
                    stepper.step(
                        &mut physics.world,
                        FRAME_DT,
                        &*terrain,
                        &shoves,
                        &[],
                        &mut lines,
                    );
                }
                lines.clear();
                breakage::run(world);
            }
        }

        /// A grenade going off at `at`, as the game plays it: the blocks its
        /// crater frees are loose by the time it shoves.
        fn grenade(world: &mut World, at: Point3<f32>) {
            blast(world, at);
            breakage::run(world);
            let shove = Explosion::new(at).physics_impulse();
            world.write_resource::<PhysicsImpulseQueue>().push(shove);
        }

        /// How far each piece of marble has moved from where `was` has it.
        fn moved(world: &World, was: &[(Entity, Point3<f32>)]) -> Vec<f32> {
            let bodies = world.read_storage::<RigidBodyComponent>();
            let physics = world.read_resource::<PhysicsResource>();
            let at = |entity: Entity| physics.world.body(bodies.get(entity)?.0);
            was.iter()
                .map(|&(entity, was)| {
                    at(entity).map_or(f32::MAX, |body| (body.position() - was).norm())
                })
                .collect()
        }

        fn marble(world: &World, blocks: &[Entity]) -> Vec<(Entity, Point3<f32>)> {
            let bodies = world.read_storage::<RigidBodyComponent>();
            let physics = world.read_resource::<PhysicsResource>();
            (&world.entities(), &bodies)
                .join()
                .filter(|(entity, _)| !blocks.contains(entity))
                .map(|(entity, body)| (entity, physics.world.body(body.0).unwrap().position()))
                .collect()
        }

        #[test]
        fn it_stands_still_on_its_blocks() {
            let (mut world, blocks) = temple(ground(""));
            let pieces = marble(&world, &blocks);
            step(&mut world, 2.0);
            let most = moved(&world, &pieces).into_iter().fold(0.0, f32::max);
            assert!(most < 0.02, "the temple moved {most} m on its floor");
        }

        /// Grenades on one spot of the floor crack the blocks round it into a
        /// few slabs, however many go off. None falls through the ground, and
        /// the blocks further off are where they were.
        #[test]
        fn grenades_on_its_floor_leave_a_few_slabs() {
            const TRIES: usize = 9;
            const GRENADES: usize = 3;
            /// Four blocks meet at a corner, and each cracks in two.
            const MOST: usize = 8;
            (0..TRIES).into_par_iter().for_each(|k| {
                let (x, z) = ((k % 3) as f32 * 0.5 - 0.4, (k / 3) as f32 * 1.4 - 1.3);
                let (mut world, blocks) = temple(ground(""));
                let marble: Vec<Entity> = marble(&world, &blocks).iter().map(|m| m.0).collect();
                step(&mut world, 0.2);
                let before = standing(&world, &blocks);

                for _ in 0..GRENADES {
                    grenade(&mut world, Point3::new(x, 1.2, z));
                    step(&mut world, 1.5);
                }

                for ((_, was), (stands, is)) in before.iter().zip(standing(&world, &blocks)) {
                    if (was.x - x).hypot(was.z - z) > 6.0 {
                        assert!(stands && *was == is, "{was} is at {is}");
                    }
                }
                let slabs = slabs(&world, &marble);
                let count = slabs.len();
                assert!((1..=MOST).contains(&count), "{count} slabs at {x}, {z}");
                let lowest = slabs.iter().map(|at| at.y).fold(f32::MAX, f32::min);
                assert!(lowest > -4.0, "a slab fell through the ground to {lowest}");
            });
        }

        /// Where the loose stone of the floor is: every piece in motion or
        /// free to be that is none of `marble`.
        fn slabs(world: &World, marble: &[Entity]) -> Vec<Point3<f32>> {
            let bodies = world.read_storage::<RigidBodyComponent>();
            let physics = world.read_resource::<PhysicsResource>();
            (&world.entities(), &bodies)
                .join()
                .filter(|(entity, _)| !marble.contains(entity))
                .map(|(_, body)| physics.world.body(body.0).unwrap())
                .filter(|body| !body.is_static())
                .map(|body| body.position())
                .collect()
        }
    }
}
