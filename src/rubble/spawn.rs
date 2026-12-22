//! Handing fragments from the blast that cut them to what they become.
//!
//! ```text
//!   ExplosionSystem ──TerrainWorld::detonate──▶ fragments, what the crater
//!                                               dug out, the blast's shove
//!                                                   ▼
//!   RubbleWorks (`works.rs`), off the frame, while the crater is meshed:
//!     Ejector::eject(excavation): chunks of the dug-out solid ──▶ Flinders
//!     RubblePlanner::plan(cut): its pieces shaped and meshed in parallel,
//!     then launched in order from the blast's own seeded stream
//!       GradeRules::grade(Measure::of(fragment))
//!       ├── Dust    ──▶ a crumble emitter at its centroid
//!       ├── Scree   ──▶ a Flinder + TerrainMeshInstance, thrown by the
//!       │               blast's shove; it breaks into Shatter's shards
//!       │               where it lands, or crumbles if too small to
//!       └── Boulder ──▶ CellShaper ──▶ HullWrapper ──▶ HullParter ──▶ a body
//!                       in the physics world
//!                       + TerrainMeshInstance + ResidentBoulder; the shove queued
//!                       for the next physics step throws it. One too
//!                       intricate for one body is Fragment::split into
//!                       parts, each graded and planned in turn. Past
//!                       `max_boulders` in one blast, the smallest fall as
//!                       scree. The parts of one fragment start turning as the
//!                       one solid they were.
//!                                                   │ AftermathSystem, once the
//!                                                   ▼ crater shows: RubbleQueue
//!   RubbleSpawnSystem: puts each piece into the world
//! ```

use std::f32::consts::PI;
use std::sync::Arc;

use nalgebra::{Point3, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rayon::prelude::*;
use rustc_hash::FxHashMap;
use specs::{Builder, Entities, LazyUpdate, Read, System, Write};

use super::boulder::Boulder;
use super::budget::ResidentBoulder;
use super::cells::{CellShaper, Forbidden, Shape};
use super::clearance::BrokenFrom;
use super::dust::{Crumble, CrumbleSize};
use super::grade::{Grade, GradeRules, Measure};
use super::hulls::{BoulderHulls, HullWrapper};
use super::parting::HullParter;
use super::shatter::Shatter;
use super::works::RubbleInMaking;
use crate::components::{Orientation, Position, RigidBodyComponent, TerrainMeshInstance, Velocity};
use crate::flinders::{surface_area, Flight, Flinder};
use crate::model::{Mesh, MeshPrimitive, Model, ModelPart};
use crate::physics::PhysicsImpulse;
use crate::rendering::material::MaterialId;
use crate::systems::PhysicsResource;
use crate::terrain::{Blasted, Excavation, Fragment, FragmentMesh, VoxelMaterial};

/// What one blast cut loose.
pub struct Cut {
    /// The shove the blast gave everything around it.
    pub shove: PhysicsImpulse,
    pub fragments: Vec<Fragment>,
    /// The solid its crater dug out.
    pub excavation: Excavation,
}

impl Cut {
    /// What a blast that did `blasted` to the terrain, and shoved its
    /// surroundings with `shove`, cut loose and dug out.
    pub fn new(shove: PhysicsImpulse, blasted: Blasted) -> Self {
        Self {
            shove,
            fragments: blasted.fragments,
            excavation: blasted.excavation,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.fragments.is_empty() && self.excavation.is_empty()
    }
}

/// The rubble of blasts whose craters showed this frame, waiting to be put
/// into the world.
#[derive(Default)]
pub struct RubbleQueue {
    pending: Vec<RubbleInMaking>,
}

impl RubbleQueue {
    pub fn push(&mut self, rubble: RubbleInMaking) {
        self.pending.push(rubble);
    }

    pub fn drain(&mut self) -> std::vec::Drain<'_, RubbleInMaking> {
        self.pending.drain(..)
    }
}

/// How a fragment is set flying.
#[derive(Debug, Clone, Copy)]
pub struct Launch {
    /// Bounds on how fast a piece spins as it breaks away, rad/s. A random
    /// tumble, so that a shelf does not fall as a flat card.
    pub min_spin: f32,
    pub max_spin: f32,
    /// The fastest a piece's furthest point turns as it breaks away, m/s,
    /// which slows the spin of a long one. A slab tumbling at a pebble's
    /// rate reads as weightless, and a boulder's end would swing through
    /// the gap it starts with from the ground in its first frame.
    pub max_edge_speed: f32,
    /// The fastest a piece leaves the blast, m/s. A sliver weighs little, and
    /// the shove that sends a barrel a few metres would send it off the map.
    pub max_speed: f32,
}

impl Default for Launch {
    fn default() -> Self {
        Self {
            min_spin: 0.5,
            max_spin: 3.0,
            max_edge_speed: 1.5,
            max_speed: 12.0,
        }
    }
}

impl Launch {
    /// How fast a piece of `mass` kg and `volume` m³ with its centroid at
    /// `origin` leaves the blast. The blast strikes a lump by about the
    /// silhouette of a ball of its volume.
    fn velocity(
        &self,
        shove: &PhysicsImpulse,
        (mass, volume): (f32, f32),
        origin: Point3<f32>,
    ) -> Vector3<f32> {
        let radius = (3.0 * volume / (4.0 * PI)).cbrt();
        shove
            .impulse_on(origin, |_| PI * radius * radius)
            .map_or(Vector3::zeros(), |impulse| {
                shove.borne_by(impulse, mass, origin) / mass.max(f32::EPSILON)
            })
            .cap_magnitude(self.max_speed)
    }

    /// A random tumble for a solid whose furthest point is `reach` metres
    /// from its middle.
    fn spin(&self, reach: f32, rng: &mut impl Rng) -> Vector3<f32> {
        let axis = Vector3::new(
            rng.gen_range(-1.0..1.0),
            rng.gen_range(-1.0..1.0),
            rng.gen_range(-1.0..1.0),
        )
        .try_normalize(1e-3)
        .unwrap_or(Vector3::y());
        let spin = rng
            .gen_range(self.min_spin..self.max_spin)
            .min(self.max_edge_speed / reach.max(f32::EPSILON));
        axis * spin
    }
}

/// Seed for the spin of everything cut loose: a blast replays the same.
const SPIN_SEED: u64 = 0x5c4ee;

/// A piece of rubble: a fragment, or a part of one, and what it becomes.
pub struct Piece {
    pub fragment: Fragment,
    /// Which of the cut's fragments it is, or is a part of.
    pub source: usize,
    pub plan: Plan,
}

/// What one piece becomes.
pub enum Plan {
    /// A crumble of `size` at `at`.
    Dust { at: Point3<f32>, size: CrumbleSize },
    /// Scree on `flight`, drawn with `mesh`.
    Scree {
        flight: Flight,
        mesh: FragmentMesh,
        size: CrumbleSize,
    },
    /// A body.
    Boulder(Boulder),
}

/// Decides what each fragment becomes and how it leaves the blast. Shared by
/// the game's spawn system and the offline harness, so both see the same
/// rubble.
pub struct RubblePlanner {
    pub grades: GradeRules,
    pub launch: Launch,
    pub cells: CellShaper,
    pub wrapper: HullWrapper,
    pub parter: HullParter,
    /// Most boulders one blast makes. A blast through a honeycomb can cut
    /// dozens of pieces loose, and each body costs the solver every frame it
    /// moves; the smallest past the cap fall as scree.
    pub max_boulders: usize,
    rng: StdRng,
}

impl Default for RubblePlanner {
    fn default() -> Self {
        Self::for_blast(0)
    }
}

impl RubblePlanner {
    /// The planner of a level's `nth` blast, whose stream is its own.
    pub fn for_blast(nth: u64) -> Self {
        Self {
            grades: GradeRules::default(),
            launch: Launch::default(),
            cells: CellShaper::default(),
            wrapper: HullWrapper::default(),
            parter: HullParter::default(),
            max_boulders: 8,
            rng: StdRng::seed_from_u64(SPIN_SEED.wrapping_add(nth)),
        }
    }

    /// What `cut`'s fragments become: one piece each, or several for a
    /// boulder too intricate for one body, cut where its convex pieces meet.
    pub fn plan(&mut self, cut: Cut) -> Vec<Piece> {
        let mut grades: Vec<Grade> = cut
            .fragments
            .iter()
            .map(|f| self.grades.grade(Measure::of(f)))
            .collect();
        let mut boulders: Vec<usize> = (0..grades.len())
            .filter(|&i| grades[i] == Grade::Boulder)
            .collect();
        boulders.sort_by(|&a, &b| {
            cut.fragments[b]
                .volume()
                .total_cmp(&cut.fragments[a].volume())
        });
        for &i in boulders.iter().skip(self.max_boulders) {
            grades[i] = Grade::Scree;
        }
        // Shaping and meshing are each piece's own, and run in parallel; the
        // launches draw on one random stream, in order.
        let mut shaped: Vec<Shaped> = cut
            .fragments
            .into_par_iter()
            .zip(grades)
            .enumerate()
            .flat_map_iter(|(source, (fragment, grade))| self.shape(fragment, source, grade))
            .collect();
        // Each hull was made knowing the ground and not the other pieces.
        let mut hulls: Vec<&mut BoulderHulls> = shaped
            .iter_mut()
            .filter_map(|piece| match &mut piece.form {
                Form::Drawn { hulls, .. } => hulls.as_mut(),
                Form::Dust => None,
            })
            .collect();
        self.parter.part(&mut hulls);
        // Cut back, they are no longer centred where they were made.
        hulls.iter_mut().for_each(|hulls| hulls.centre());

        let turning = self.turning(&shaped);
        shaped
            .into_iter()
            .map(|piece| {
                let turning = turning.get(&piece.source);
                self.launch(piece, turning, &cut.shove)
            })
            .collect()
    }

    /// How each fragment the `shaped` pieces are of starts turning, whole. Were
    /// each piece to turn its own way, those that meet along a crack would
    /// strike one another on their first frame.
    fn turning(&mut self, shaped: &[Shaped]) -> FxHashMap<usize, Turning> {
        let mut wholes: Vec<(usize, Whole)> = Vec::new();
        for piece in shaped {
            let Form::Drawn { mesh, .. } = &piece.form else {
                continue;
            };
            match wholes.last_mut() {
                Some((source, whole)) if *source == piece.source => whole.add(piece, mesh),
                _ => {
                    let mut whole = Whole::default();
                    whole.add(piece, mesh);
                    wholes.push((piece.source, whole));
                }
            }
        }
        wholes
            .into_iter()
            .map(|(source, whole)| {
                let middle = whole.middle();
                let spin = self.launch.spin(whole.reach(middle), &mut self.rng);
                (source, Turning { middle, spin })
            })
            .collect()
    }

    /// `fragment`, graded `grade`, shaped and meshed: one piece, or a piece
    /// for each part of a boulder too intricate for one body.
    fn shape(&self, fragment: Fragment, source: usize, grade: Grade) -> Vec<Shaped> {
        match grade {
            Grade::Dust => vec![Shaped::dust(fragment, source)],
            Grade::Scree => {
                let mesh = fragment.mesh();
                vec![Shaped::drawn(fragment, source, mesh, None)]
            }
            Grade::Boulder => {
                let broken_from = BrokenFrom::new(fragment.occupancy());
                let forbidden = broken_from.forbidden();
                self.boulder(fragment, source, forbidden, &broken_from)
            }
        }
    }

    /// [`Self::shape`] of a boulder, whose hulls may hold nothing `forbidden`:
    /// all or part of a fragment that was `broken_from` the ground. It is
    /// shaped before it is meshed: one too intricate for one body is cut into
    /// parts, each meshed on its own.
    fn boulder(
        &self,
        fragment: Fragment,
        source: usize,
        forbidden: &Forbidden,
        broken_from: &BrokenFrom,
    ) -> Vec<Shaped> {
        let occupancy = fragment.occupancy();
        match self.cells.shape(&occupancy, forbidden, fragment.surface()) {
            Shape::Whole(cells) => {
                let mesh = fragment.mesh();
                let hulls = self.wrapper.wrap(cells, &mesh, &occupancy, broken_from);
                vec![Shaped::drawn(fragment, source, mesh, hulls)]
            }
            Shape::Parts(parts) => {
                let split = fragment.split(&parts);
                let crumbs = split.crumbs.map(|crumbs| Shaped::dust(crumbs, source));
                split
                    .parts
                    .into_par_iter()
                    .flat_map_iter(|part| match self.grades.grade(Measure::of(&part)) {
                        Grade::Boulder => {
                            let forbidden = Forbidden::of(&part.occupancy());
                            self.boulder(part, source, &forbidden, broken_from)
                        }
                        grade => self.shape(part, source, grade),
                    })
                    .collect::<Vec<_>>()
                    .into_iter()
                    .chain(crumbs)
                    .collect()
            }
        }
    }

    /// What a shaped piece, part of a fragment that starts `turning`, becomes,
    /// and how it leaves the blast that gave everything around it `shove`.
    fn launch(
        &mut self,
        piece: Shaped,
        turning: Option<&Turning>,
        shove: &PhysicsImpulse,
    ) -> Piece {
        let Shaped {
            fragment,
            source,
            size,
            form,
        } = piece;
        let (mesh, hulls) = match form {
            Form::Dust => {
                return Piece {
                    plan: Plan::Dust {
                        at: fragment.world_centroid(),
                        size,
                    },
                    fragment,
                    source,
                };
            }
            Form::Drawn { mesh, hulls } => (mesh, hulls),
        };
        let volume = fragment.volume();
        let mass = volume * fragment.material().mass_density();
        let drift = turning.map_or(Vector3::zeros(), |t| t.drift(mesh.origin));
        let plan = match hulls {
            Some(hulls) => Plan::Boulder(Boulder {
                hulls,
                mesh,
                mass,
                spin: turning.map_or(Vector3::zeros(), |t| t.spin),
                drift,
                material: fragment.material(),
                volume: fragment.volume(),
                size,
            }),
            None => Plan::Scree {
                flight: Flight::new(
                    mesh.origin,
                    self.launch.velocity(shove, (mass, volume), mesh.origin) + drift,
                    self.launch.spin(mesh.reach(), &mut self.rng),
                    mesh.vertices.iter().map(|v| v.pos),
                )
                .with_drag(
                    surface_area(
                        &mesh.vertices.iter().map(|v| v.pos).collect::<Vec<_>>(),
                        &mesh.indices,
                    ),
                    mass,
                ),
                mesh,
                size,
            },
        };
        Piece {
            fragment,
            source,
            plan,
        }
    }
}

/// A piece shaped and meshed, not yet launched.
struct Shaped {
    fragment: Fragment,
    /// Which of the cut's fragments it is, or is a part of.
    source: usize,
    size: CrumbleSize,
    form: Form,
}

impl Shaped {
    fn dust(fragment: Fragment, source: usize) -> Self {
        Self {
            size: CrumbleSize::of(&fragment),
            fragment,
            source,
            form: Form::Dust,
        }
    }

    /// `fragment` drawn with `mesh`, or, with nothing to draw, dust.
    fn drawn(
        fragment: Fragment,
        source: usize,
        mesh: FragmentMesh,
        hulls: Option<BoulderHulls>,
    ) -> Self {
        if mesh.indices.is_empty() {
            return Self::dust(fragment, source);
        }
        Self {
            size: CrumbleSize::of(&fragment),
            fragment,
            source,
            form: Form::Drawn { mesh, hulls },
        }
    }
}

/// What shaping made of a piece.
enum Form {
    /// Nothing to draw: it crumbles.
    Dust,
    /// Drawn with `mesh`; a body of `hulls` if it is a boulder that has any.
    Drawn {
        mesh: FragmentMesh,
        hulls: Option<BoulderHulls>,
    },
}

/// The drawn pieces of one fragment, put together again.
#[derive(Default)]
struct Whole {
    /// Each piece's middle, its furthest point from it and its volume.
    pieces: Vec<(Point3<f32>, f32, f32)>,
}

impl Whole {
    fn add(&mut self, piece: &Shaped, mesh: &FragmentMesh) {
        self.pieces
            .push((mesh.origin, mesh.reach(), piece.fragment.volume()));
    }

    /// Its centre of mass.
    fn middle(&self) -> Point3<f32> {
        let volume: f32 = self.pieces.iter().map(|p| p.2).sum();
        let sum: Vector3<f32> = self.pieces.iter().map(|p| p.0.coords * p.2).sum();
        Point3::from(sum / volume.max(f32::EPSILON))
    }

    /// No less than how far from `middle` any of it is, m.
    fn reach(&self, middle: Point3<f32>) -> f32 {
        self.pieces
            .iter()
            .map(|(at, reach, _)| (at - middle).norm() + reach)
            .fold(0.0, f32::max)
    }
}

/// How a whole fragment starts turning.
struct Turning {
    middle: Point3<f32>,
    /// About its middle, rad/s.
    spin: Vector3<f32>,
}

impl Turning {
    /// How fast `at` moves with it, m/s.
    fn drift(&self, at: Point3<f32>) -> Vector3<f32> {
        self.spin.cross(&(at - self.middle))
    }
}

/// Seed of the shards rubble breaks into: a blast replays the same.
const SHATTER_SEED: u64 = 0x54a77e;

/// Puts the rubble of each blast into the world.
pub struct RubbleSpawnSystem {
    crumble: Crumble,
    shatter: Shatter,
    rng: StdRng,
}

impl Default for RubbleSpawnSystem {
    fn default() -> Self {
        Self {
            crumble: Crumble::default(),
            shatter: Shatter::default(),
            rng: StdRng::seed_from_u64(SHATTER_SEED),
        }
    }
}

impl<'a> System<'a> for RubbleSpawnSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, LazyUpdate>,
        Write<'a, RubbleQueue>,
        Write<'a, PhysicsResource>,
    );

    fn run(&mut self, (entities, lazy, mut queue, mut physics): Self::SystemData) {
        for rubble in queue.drain().map(RubbleInMaking::finish) {
            for chunk in rubble.ejecta {
                let material = chunk.material;
                self.fly(
                    &entities,
                    &lazy,
                    chunk.flight,
                    chunk.mesh,
                    (material, chunk.size),
                );
            }
            for piece in rubble.pieces {
                match piece.plan {
                    Plan::Dust { at, size } => {
                        lazy.create_entity(&entities)
                            .with(Position(at.coords))
                            .with(self.crumble.emitter(size))
                            .build();
                    }
                    Plan::Scree { flight, mesh, size } => {
                        let material = piece.fragment.material().broken_out();
                        self.fly(&entities, &lazy, flight, mesh, (material, size));
                    }
                    Plan::Boulder(boulder) => {
                        let resident = ResidentBoulder::new(boulder.volume, boulder.size);
                        let placed = boulder.place(&mut physics.world);
                        lazy.create_entity(&entities)
                            .with(Position(placed.centre.coords))
                            .with(Velocity(Vector3::zeros()))
                            .with(Orientation::default())
                            .with(RigidBodyComponent(placed.body))
                            .with(TerrainMeshInstance {
                                anchor: placed.centre.coords,
                                model: model_of(placed.mesh),
                            })
                            .with(resident)
                            .build();
                    }
                }
            }
        }
    }
}

impl RubbleSpawnSystem {
    /// A flinder on `flight`, drawn with `mesh` as the ground it came from,
    /// which breaks into shards of its `material` where it lands, or, too
    /// small to, crumbles there as dust of `size`.
    fn fly(
        &mut self,
        entities: &Entities,
        lazy: &LazyUpdate,
        flight: Flight,
        mesh: FragmentMesh,
        (material, size): (VoxelMaterial, CrumbleSize),
    ) {
        let reach = mesh.reach();
        let flinder = match self.shatter.shards(material, reach, &mut self.rng) {
            Some(shards) => Flinder::new(flight, None).breaking_into(shards),
            None => Flinder::new(flight, Some(self.crumble.emitter(size))),
        };
        lazy.create_entity(entities)
            .with(Position(mesh.origin.coords))
            .with(Orientation::default())
            .with(TerrainMeshInstance {
                anchor: mesh.origin.coords,
                model: model_of(mesh),
            })
            .with(flinder)
            .build();
    }
}

/// A fragment's mesh as a one-primitive model.
pub(crate) fn model_of(mesh: FragmentMesh) -> Arc<Model> {
    // The material is not read: a terrain mesh is drawn with the terrain's
    // surface.
    Arc::new(Model::single_level(vec![ModelPart::new(vec![
        MeshPrimitive::new(Mesh::new(mesh.vertices, mesh.indices), MaterialId(0)),
    ])]))
}
