//! A yard of real ground with one rock in it, for scenario tests to dig, blast
//! and step.

use nalgebra::{Isometry3, Point3, Vector3};
use specs::{Entity, Join, World, WorldExt};

use super::super::{Bed, TerrainAnchored, BEDDED};
use crate::app::breakage;
use crate::components::RigidBodyComponent;
use crate::debug::DebugLines;
use crate::explosion::Explosion;
use crate::fracture::{Bond, CompoundFracture};
use crate::glass::GlassBubbles;
use crate::level::{resolve_placements, Level};
use crate::level_check::build_terrain;
use crate::physics::{
    ColliderHandle, PhysicsImpulse, PhysicsImpulseQueue, RigidBody, RigidBodyHandle,
    SequentialStepper, Stepper,
};
use crate::rendering::material::MaterialId;
use crate::systems::PhysicsResource;
use crate::terrain::{BlastConfig, TerrainWorld};
use crate::time::Time;

const FRAME_DT: f32 = 1.0 / 60.0;

/// A limb of the rock: what would come off it if its neck gave way.
#[derive(Debug)]
pub struct Limb {
    /// The middle of what bonds it to the rest.
    pub neck: Point3<f32>,
    pub colliders: Vec<ColliderHandle>,
    pub mass: f32,
}

/// One rock standing on level ground at height 0, stepped by hand.
pub struct Yard {
    pub world: World,
    /// The rock's own entity: what is left of it once pieces have gone.
    pub rock: Entity,
    stepper: SequentialStepper,
}

impl Yard {
    /// `rock`, as a level file places it.
    pub fn with(rock: &str) -> Self {
        let ron = format!(
            r#"
            Level(
                name: "Yard",
                segments: [(
                    name: "main",
                    terrain: Terrain(
                        voxel_size: 0.25,
                        bounds: (min: (-10.0, -6.0, -10.0), max: (10.0, 4.0, 10.0)),
                        base_height: 0.0,
                        material_layers: [(depth: 999.0, material: Dirt)],
                        features: [],
                    ),
                    objects: [{rock}],
                )],
                placements: [Root(segment: "main")],
                player_spawn: (8.0, 2.0, 8.0),
            )
            "#
        );
        let mut level: Level = ron::from_str(&ron).expect("the level parses");
        level.frames = resolve_placements(&level).expect("its placement resolves");
        let mut world = World::new();
        breakage::register(&mut world);
        world.insert(Time::fixed(FRAME_DT));
        world.insert(PhysicsResource::default());
        world.insert(build_terrain(&level));
        let (_, object) = level.objects().next().expect("one object");
        let spawnable = object.to_spawnable();
        let materials = vec![MaterialId(0); spawnable.material_count()];
        let rock = spawnable.spawn(&mut world, &materials)[0];
        Self {
            world,
            rock,
            stepper: SequentialStepper::new(1.0 / 240.0, 12),
        }
    }

    pub fn dome() -> Self {
        Self::with("Outcrop(pos: (0.0, 0.0), form: Dome(holes: 3, notches: 1), seed: Some(7))")
    }

    /// One frame, in the dispatcher's order: the step, what breaks, and the
    /// ground as it was dug since the last.
    pub fn frame(&mut self) {
        {
            let mut physics = self.world.write_resource::<PhysicsResource>();
            let terrain = self.world.read_resource::<TerrainWorld>();
            let mut queue = self.world.write_resource::<PhysicsImpulseQueue>();
            let shoves: Vec<PhysicsImpulse> = queue.drain().collect();
            self.stepper.step(
                &mut physics.world,
                FRAME_DT,
                &*terrain,
                &shoves,
                &[],
                &mut DebugLines::default(),
            );
        }
        self.world.write_resource::<TerrainWorld>().update();
        breakage::run(&mut self.world);
    }

    pub fn run(&mut self, seconds: f32) {
        for _ in 0..(seconds / FRAME_DT).round() as usize {
            self.frame();
        }
    }

    /// Takes the ground from under the footings whose point `under` names,
    /// and returns how many those are.
    pub fn dig(&mut self, under: impl Fn(&Point3<f32>) -> bool) -> usize {
        let mut points = self.footing_points();
        points.retain(|point| under(point));
        let mut terrain = self.world.write_resource::<TerrainWorld>();
        for point in &points {
            let spade = BlastConfig {
                charge_yield: 100.0,
                max_radius: 1.2,
                ..BlastConfig::default()
            };
            terrain.detonate(*point, &spade);
        }
        points.len()
    }

    /// A grenade going off at `at`, and the frame it does in: the ground
    /// carved and the rock shoved.
    pub fn blast(&mut self, at: Point3<f32>) {
        let explosion = Explosion::new(at);
        self.world
            .write_resource::<TerrainWorld>()
            .detonate(at, &explosion.blast);
        self.world
            .write_resource::<PhysicsImpulseQueue>()
            .push(explosion.physics_impulse());
        self.frame();
    }

    /// Takes every weld holding the rock away, its ground left whole.
    pub fn let_go(&mut self) {
        let anchor = self
            .world
            .write_storage::<TerrainAnchored>()
            .remove(self.rock)
            .expect("it is held");
        let body = self.body();
        let mut physics = self.world.write_resource::<PhysicsResource>();
        for weld in anchor.constraints() {
            physics.world.remove_constraint(weld);
        }
        physics.world.set_ignores_static(body, false);
    }

    /// The points its footings need ground at; none once it is let go of.
    pub fn footing_points(&self) -> Vec<Point3<f32>> {
        let anchored = self.world.read_storage::<TerrainAnchored>();
        let footings = anchored.get(self.rock).map_or(&[][..], |a| a.footings());
        footings.iter().flat_map(|f| f.points.clone()).collect()
    }

    /// How many footings the rock has left.
    pub fn footings(&self) -> usize {
        let anchored = self.world.read_storage::<TerrainAnchored>();
        anchored.get(self.rock).map_or(0, |a| a.footings().len())
    }

    pub fn body(&self) -> RigidBodyHandle {
        let bodies = self.world.read_storage::<RigidBodyComponent>();
        bodies.get(self.rock).expect("the rock has a body").0
    }

    /// What `read` says of `body`.
    pub fn read<T>(&self, body: RigidBodyHandle, read: impl Fn(&RigidBody) -> T) -> T {
        let physics = self.world.read_resource::<PhysicsResource>();
        read(physics.world.body(body).expect("the body is there"))
    }

    /// Where the centre of each static body is, and how many of them have no
    /// footing.
    pub fn held_bodies(&self) -> (Vec<Point3<f32>>, usize) {
        let entities = self.world.entities();
        let physics = self.world.read_resource::<PhysicsResource>();
        let bodies = self.world.read_storage::<RigidBodyComponent>();
        let anchored = self.world.read_storage::<TerrainAnchored>();
        let mut hanging = 0;
        let mut centres = Vec::new();
        for (entity, body) in (&entities, &bodies).join() {
            let rigid = physics.world.body(body.0).expect("the body is there");
            if !rigid.is_static() {
                continue;
            }
            let centre = physics.world.mass_centre_of(body.0, rigid.colliders());
            centres.push(centre.expect("it weighs something").1);
            let anchor = anchored.get(entity);
            hanging += usize::from(anchor.is_none_or(|a| a.footings().is_empty()));
        }
        (centres, hanging)
    }

    pub fn stands(&self) -> bool {
        self.read(self.body(), RigidBody::is_static)
    }

    /// Where the rock's own body has its origin.
    pub fn body_at(&self) -> Point3<f32> {
        self.read(self.body(), RigidBody::position)
    }

    /// Whether the rock is about to fall.
    pub fn is_creaking(&self) -> bool {
        let anchored = self.world.read_storage::<TerrainAnchored>();
        anchored
            .get(self.rock)
            .is_some_and(|a| a.creaking.is_some())
    }

    /// Where the rock's centre of mass is.
    pub fn centre(&self) -> Point3<f32> {
        let body = self.body();
        let colliders = self.read(body, |rigid| rigid.colliders().to_vec());
        let physics = self.world.read_resource::<PhysicsResource>();
        physics.world.mass_centre_of(body, &colliders).unwrap().1
    }

    /// How many parts of any rock that is held are in the ground, and how
    /// many of those a footing of their own holds.
    pub fn in_ground(&self) -> (usize, usize) {
        let physics = self.world.read_resource::<PhysicsResource>();
        let terrain = self.world.read_resource::<TerrainWorld>();
        let fractures = self.world.read_storage::<CompoundFracture>();
        let bodies = self.world.read_storage::<RigidBodyComponent>();
        let glass = self.world.read_storage::<GlassBubbles>();
        let is_glass = |collider| {
            let mut bubbles = glass.join().flat_map(|glass| &glass.bubbles);
            bubbles.any(|bubble| bubble.collider == collider)
        };
        let (mut there, mut held) = (0, 0);
        for (fracture, body) in (&fractures, &bodies).join() {
            if !physics.world.body(body.0).unwrap().is_static() {
                continue;
            }
            for part in fracture.graph.parts() {
                let ground = |x, z| terrain.mesh_surface_height_at(x, z);
                let collider = part.colliders[0];
                if !is_glass(collider)
                    && Bed::of_collider(&physics.world, body.0, collider, ground, BEDDED).is_some()
                {
                    there += 1;
                    held += usize::from(!fracture.graph.ties_of(&[part.id]).is_empty());
                }
            }
        }
        (there, held)
    }

    /// Where each collider of any body is.
    pub fn places(&self) -> Vec<(ColliderHandle, Point3<f32>)> {
        let physics = self.world.read_resource::<PhysicsResource>();
        let bodies = self.world.read_storage::<RigidBodyComponent>();
        let rigids = bodies.join().filter_map(|body| physics.world.body(body.0));
        rigids
            .flat_map(|rigid| rigid.colliders().iter().map(move |c| (rigid, *c)))
            .map(|(rigid, handle)| {
                let collider = physics.world.collider(handle).unwrap();
                let at = collider.world_transform(rigid.position(), rigid.rotation());
                (handle, Point3::from(at.translation.vector))
            })
            .collect()
    }

    /// Every body there is.
    pub fn bodies(&self) -> Vec<RigidBodyHandle> {
        let bodies = self.world.read_storage::<RigidBodyComponent>();
        bodies.join().map(|body| body.0).collect()
    }

    /// What `body` weighs and where its centre of mass is.
    pub fn mass_centre(&self, body: RigidBodyHandle) -> (f32, Point3<f32>) {
        let colliders = self.read(body, |rigid| rigid.colliders().to_vec());
        let physics = self.world.read_resource::<PhysicsResource>();
        let centre = physics.world.mass_centre_of(body, &colliders);
        centre.expect("it weighs something")
    }

    /// The mass still standing, kg.
    pub fn standing(&self) -> f32 {
        let bodies = self.bodies().into_iter();
        let held = bodies.filter(|body| self.read(*body, RigidBody::is_static));
        held.map(|body| self.mass_centre(body).0).sum()
    }

    /// Its limbs, the heaviest first: the groups of parts no footing holds
    /// once the weakest bonds, those at its necks, are cut.
    pub fn limbs(&self) -> Vec<Limb> {
        let fractures = self.world.read_storage::<CompoundFracture>();
        let mut graph = fractures.get(self.rock).expect("it breaks").graph.clone();
        let weakest = graph.bonds().iter().map(|bond| bond.threshold);
        let weakest = weakest.fold(f32::MAX, f32::min);
        let necks: Vec<Bond> = {
            let bonds = graph.bonds().iter().copied();
            bonds.filter(|bond| bond.threshold == weakest).collect()
        };
        graph.break_bonds(|bond| bond.threshold == weakest);
        let body = self.body();
        let pose = self.read(body, |rigid| {
            Isometry3::from_parts(rigid.position().coords.into(), rigid.rotation())
        });
        let physics = self.world.read_resource::<PhysicsResource>();
        let mut limbs: Vec<Limb> = graph
            .groups()
            .iter()
            .filter(|group| graph.ties_of(group).is_empty())
            .filter_map(|group| {
                let held_by = |bond: &&Bond| group.contains(&bond.a) || group.contains(&bond.b);
                let anchors = necks.iter().filter(held_by).map(|bond| pose * bond.anchor);
                let anchors: Vec<Point3<f32>> = anchors.collect();
                let colliders = graph.colliders_of(group);
                let (mass, _) = physics.world.mass_centre_of(body, &colliders)?;
                Some(Limb {
                    neck: center(&anchors)?,
                    colliders,
                    mass,
                })
            })
            .collect();
        limbs.sort_by(|a, b| b.mass.total_cmp(&a.mass));
        limbs
    }
}

/// The middle of `points`; `None` of none.
fn center(points: &[Point3<f32>]) -> Option<Point3<f32>> {
    let sum: Vector3<f32> = points.iter().map(|point| point.coords).sum();
    (!points.is_empty()).then(|| Point3::from(sum / points.len() as f32))
}
