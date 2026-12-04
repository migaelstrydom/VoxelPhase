//! Handing fragments from the blast that cut them to what they become.
//!
//! ```text
//!   ExplosionSystem ──TerrainWorld::detonate──▶ fragments, what the crater
//!                                               dug out, the blast's shove
//!                                                   │ RubbleQueue
//!   RubbleSpawnSystem ◀─────────────────────────────┘
//!     Ejector::eject(excavation): chunks of the dug-out solid ──▶ Flinders
//!     RubblePlanner::plan(cut), one blast at a time: its pieces shaped and
//!     meshed in parallel, then launched in order from one seeded stream
//!       GradeRules::grade(Measure::of(fragment))
//!       ├── Dust    ──▶ a crumble emitter at its centroid
//!       ├── Scree   ──▶ a Flinder + TerrainMeshInstance, thrown by the
//!       │               blast's shove; it breaks into Shatter's shards
//!       │               where it lands, or crumbles if too small to
//!       └── Boulder ──▶ BrickShaper ──▶ a body in the physics world
//!                       + TerrainMeshInstance + ResidentBoulder; the shove queued
//!                       for the next physics step throws it. One too
//!                       intricate for one body is Fragment::split into
//!                       parts, each graded and planned in turn. Past
//!                       `max_boulders` in one blast, the smallest fall as
//!                       scree.
//! ```

use std::f32::consts::PI;
use std::sync::Arc;

use nalgebra::{Point3, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rayon::prelude::*;
use specs::{Builder, Entities, LazyUpdate, Read, System, Write};

use super::boulder::Boulder;
use super::brick_shaper::{BrickShaper, Bricks, Shape};
use super::budget::ResidentBoulder;
use super::dust::{Crumble, CrumbleSize};
use super::ejecta::Ejector;
use super::grade::{Grade, GradeRules, Measure};
use super::shatter::Shatter;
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

/// Blasts this frame, waiting for what they cut loose to become rubble.
#[derive(Default)]
pub struct RubbleQueue {
    pending: Vec<Cut>,
}

impl RubbleQueue {
    /// Queue what one blast, which shoved its surroundings with `shove`, cut
    /// loose and dug out.
    pub fn push_blast(&mut self, shove: PhysicsImpulse, blasted: Blasted) {
        if !blasted.fragments.is_empty() || !blasted.excavation.is_empty() {
            self.pending.push(Cut {
                shove,
                fragments: blasted.fragments,
                excavation: blasted.excavation,
            });
        }
    }

    pub fn drain(&mut self) -> std::vec::Drain<'_, Cut> {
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
    /// How a piece of `mass` kg and `volume` m³ with its centroid at
    /// `origin` and its furthest point `reach` metres from it leaves the
    /// blast: its velocity and its spin. The blast strikes a lump by about
    /// the silhouette of a ball of its volume.
    fn of(
        &self,
        shove: &PhysicsImpulse,
        (mass, volume): (f32, f32),
        origin: Point3<f32>,
        reach: f32,
        rng: &mut impl Rng,
    ) -> (Vector3<f32>, Vector3<f32>) {
        let radius = (3.0 * volume / (4.0 * PI)).cbrt();
        let velocity = shove
            .impulse_on(origin, |_| PI * radius * radius)
            .map_or(Vector3::zeros(), |impulse| {
                shove.borne_by(impulse, mass, origin) / mass.max(f32::EPSILON)
            })
            .cap_magnitude(self.max_speed);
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
        (velocity, axis * spin)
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
    pub bricks: BrickShaper,
    /// Most boulders one blast makes. A blast through a honeycomb can cut
    /// dozens of pieces loose, and each body costs the solver every frame it
    /// moves; the smallest past the cap fall as scree.
    pub max_boulders: usize,
    rng: StdRng,
}

impl Default for RubblePlanner {
    fn default() -> Self {
        Self {
            grades: GradeRules::default(),
            launch: Launch::default(),
            bricks: BrickShaper::default(),
            max_boulders: 8,
            rng: StdRng::seed_from_u64(SPIN_SEED),
        }
    }
}

impl RubblePlanner {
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
        let shaped: Vec<Shaped> = cut
            .fragments
            .into_par_iter()
            .zip(grades)
            .enumerate()
            .flat_map_iter(|(source, (fragment, grade))| self.shape(fragment, source, grade))
            .collect();
        shaped
            .into_iter()
            .map(|piece| self.launch(piece, &cut.shove))
            .collect()
    }

    /// `fragment`, graded `grade`, shaped and meshed: one piece, or a piece
    /// for each part of a boulder too intricate for one body.
    fn shape(&self, fragment: Fragment, source: usize, grade: Grade) -> Vec<Shaped> {
        let size = CrumbleSize::of(&fragment);
        let dust = |fragment| {
            vec![Shaped {
                fragment,
                source,
                size,
                form: Form::Dust,
            }]
        };
        if grade == Grade::Dust {
            return dust(fragment);
        }
        // A boulder is shaped before it is meshed: one too intricate for one
        // body is cut into parts, each meshed on its own.
        let bricks = if grade == Grade::Boulder {
            match self.bricks.shape(&fragment.occupancy(), fragment.surface()) {
                Shape::Whole(bricks) => Some(bricks),
                Shape::Parts(parts) => {
                    let split = fragment.split(&parts);
                    let crumbs = split
                        .crumbs
                        .map(|crumbs| self.shape(crumbs, source, Grade::Dust));
                    return split
                        .parts
                        .into_par_iter()
                        .flat_map_iter(|part| {
                            let grade = self.grades.grade(Measure::of(&part));
                            self.shape(part, source, grade)
                        })
                        .collect::<Vec<_>>()
                        .into_iter()
                        .chain(crumbs.into_iter().flatten())
                        .collect();
                }
            }
        } else {
            None
        };
        let mesh = fragment.mesh();
        if mesh.indices.is_empty() {
            return dust(fragment);
        }
        vec![Shaped {
            fragment,
            source,
            size,
            form: Form::Drawn { mesh, bricks },
        }]
    }

    /// What a shaped piece becomes, and how it leaves the blast that gave
    /// everything around it `shove`.
    fn launch(&mut self, piece: Shaped, shove: &PhysicsImpulse) -> Piece {
        let Shaped {
            fragment,
            source,
            size,
            form,
        } = piece;
        let (mesh, bricks) = match form {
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
            Form::Drawn { mesh, bricks } => (mesh, bricks),
        };
        let volume = fragment.volume();
        let mass = volume * fragment.material().mass_density();
        let reach = mesh
            .vertices
            .iter()
            .map(|v| v.pos.norm())
            .fold(0.0, f32::max);
        let (velocity, spin) =
            self.launch
                .of(shove, (mass, volume), mesh.origin, reach, &mut self.rng);
        let plan = match bricks {
            Some(bricks) => Plan::Boulder(Boulder {
                bricks,
                mesh,
                mass,
                spin,
                material: fragment.material(),
                volume: fragment.volume(),
                size,
            }),
            None => Plan::Scree {
                flight: Flight::new(
                    mesh.origin,
                    velocity,
                    spin,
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

/// What shaping made of a piece.
enum Form {
    /// Nothing to draw: it crumbles.
    Dust,
    /// Drawn with `mesh`; a body of `bricks` if it is a boulder.
    Drawn {
        mesh: FragmentMesh,
        bricks: Option<Bricks>,
    },
}

/// Seed of the shards rubble breaks into: a blast replays the same.
const SHATTER_SEED: u64 = 0x54a77e;

/// Turns each queued fragment into rubble.
pub struct RubbleSpawnSystem {
    planner: RubblePlanner,
    ejector: Ejector,
    crumble: Crumble,
    shatter: Shatter,
    rng: StdRng,
}

impl Default for RubbleSpawnSystem {
    fn default() -> Self {
        Self {
            planner: RubblePlanner::default(),
            ejector: Ejector::default(),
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
        for cut in queue.drain() {
            for chunk in self.ejector.eject(&cut.excavation) {
                let material = chunk.material;
                self.fly(
                    &entities,
                    &lazy,
                    chunk.flight,
                    chunk.mesh,
                    (material, chunk.size),
                );
            }
            for piece in self.planner.plan(cut) {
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
        let reach = mesh
            .vertices
            .iter()
            .map(|v| v.pos.norm())
            .fold(0.0, f32::max);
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
fn model_of(mesh: FragmentMesh) -> Arc<Model> {
    // The material is not read: a terrain mesh is drawn with the terrain's
    // surface.
    Arc::new(Model::single_level(vec![ModelPart::new(vec![
        MeshPrimitive::new(Mesh::new(mesh.vertices, mesh.indices), MaterialId(0)),
    ])]))
}
