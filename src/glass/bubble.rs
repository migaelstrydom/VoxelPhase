//! Glass bubbles: balls of glass set in the openings of a compound (a
//! window in a stone), which burst into shards on a light blow and leave
//! their openings open.
//!
//! ```text
//!   a blast's loading at a bubble's middle, or a blow on its collider
//!        │ over what the glass takes
//!        ▼  BubbleBurstSystem, before the fracture judges the compound
//!   its look dealt out into shards ──▶ each a flinder, flung out from its
//!                                      middle, glittering where it lands
//!   its collider detached, its part dropped from the compound, its look
//!   dropped, the body re-centred ──▶ the opening is open
//! ```
//!
//! A bubble is a part of the compound like any other, bonded to what holds
//! it, so the stone stays whole while it stands; it is far weaker than
//! those bonds, so a blast that would break them bursts it first. A bubble
//! carried off on a loose piece of stone before it burst stays whole on it,
//! and one on a piece that still stands held bursts as before; one a break
//! leaves with no stone holding it bursts where it is (`BubbleShareSystem`,
//! after the fracture): it is set into the stone and the ground round it, and
//! would be thrown out of them as a ball of its own.

use std::sync::Arc;

use nalgebra::{Point3, Vector3};
use rand::Rng;
use specs::{
    Builder, Component, DenseVecStorage, Entities, Entity, Join, LazyUpdate, LendJoin, Read,
    ReadStorage, System, Write, WriteStorage,
};

use crate::components::{ModelInstance, Orientation, Position, Renderable, RigidBodyComponent};
use crate::flinders::{surface_area, Flight, Flinder};
use crate::fracture::{contact_blows, glitter_emitter, CompoundFracture, PieceSplits};
use crate::model::{shattered, Model, ModelPart, PartLooks};
use crate::physics::{
    ColliderHandle, PhysicsImpulseQueue, PhysicsWorld, RigidBody, RigidBodyHandle,
};
use crate::systems::PhysicsResource;

/// Shards one bubble bursts into.
const SHARDS: usize = 9;
/// How fast its shards fly out of its middle, m/s: slowest and fastest.
const SHARD_SPEED: (f32, f32) = (2.0, 5.0);
/// How much of a blast's way its shards take, against their own way out.
const BLAST_BIAS: f32 = 1.5;
/// How fast a shard tumbles at most, rad/s about each axis.
const SHARD_SPIN: f32 = 18.0;
/// Glass's density, kg/m³, and the thickness of a bubble's wall, m: what
/// weighs a bubble and its shards.
pub const GLASS_DENSITY: f32 = 2500.0;
pub const WALL_THICKNESS: f32 = 0.006;
/// Flecks of glitter where a shard lands, and where the bubble burst.
const LANDING_GLITTER: u32 = 3;
const BURST_GLITTER: u32 = 14;

/// One bubble of glass in a compound.
#[derive(Clone, Copy, Debug)]
pub struct Bubble {
    /// What it collides as, on the compound's body; its look is keyed by
    /// it in the body's `PartLooks`.
    pub collider: ColliderHandle,
}

/// The glass bubbles set in a compound, and what bursts them.
#[derive(Component, Clone, Debug)]
#[storage(DenseVecStorage)]
pub struct GlassBubbles {
    pub bubbles: Vec<Bubble>,
    /// The blast loading at a bubble's middle that bursts it, N·s/m².
    pub strength: f32,
    /// The blow on a bubble that bursts it, N·s.
    pub toughness: f32,
}

impl GlassBubbles {
    /// The same bubbles as they are on a piece that has come loose: whole, and
    /// burst by no blast or blow, only by the loss of the stone they are in.
    fn carried_off(&self) -> Self {
        Self {
            bubbles: self.bubbles.clone(),
            strength: f32::INFINITY,
            toughness: f32::INFINITY,
        }
    }
}

/// Bursts the bubbles a blast or a blow was too much for.
pub struct BubbleBurstSystem;

impl<'a> System<'a> for BubbleBurstSystem {
    type SystemData = (
        Entities<'a>,
        WriteStorage<'a, GlassBubbles>,
        ReadStorage<'a, RigidBodyComponent>,
        WriteStorage<'a, PartLooks>,
        WriteStorage<'a, CompoundFracture>,
        Write<'a, PhysicsResource>,
        Read<'a, PhysicsImpulseQueue>,
        Read<'a, LazyUpdate>,
    );

    fn run(
        &mut self,
        (entities, mut bubbles, bodies, mut looks, mut fractures, mut physics, impulses, lazy): Self::SystemData,
    ) {
        let blasts = impulses.last_impulses();
        let mut rng = rand::thread_rng();
        for (glass, body, looks, fracture) in
            (&mut bubbles, &bodies, &mut looks, (&mut fractures).maybe()).join()
        {
            let world = &mut physics.world;
            let Some(rigid) = world.body(body.0) else {
                continue;
            };
            let on_body = rigid.colliders().to_vec();
            glass
                .bubbles
                .retain(|bubble| on_body.contains(&bubble.collider));
            if glass.bubbles.is_empty() {
                continue;
            }
            let handles: Vec<ColliderHandle> = glass.bubbles.iter().map(|b| b.collider).collect();
            let blows = contact_blows(world, body.0, &handles);
            let (position, rotation) = (rigid.position(), rigid.rotation());
            let mut burst = Vec::new();
            for (bubble, blow) in glass.bubbles.iter().zip(&blows) {
                let Some(collider) = world.collider(bubble.collider) else {
                    continue;
                };
                let centre = Point3::from(
                    collider
                        .world_transform(position, rotation)
                        .translation
                        .vector,
                );
                let blast = blasts
                    .iter()
                    .filter_map(|blast| blast.loading_at(centre))
                    .max_by(|a, b| a.per_area.magnitude().total_cmp(&b.per_area.magnitude()));
                let blasted = blast
                    .as_ref()
                    .is_some_and(|loading| loading.per_area.magnitude() > glass.strength);
                if blasted || blow.magnitude > glass.toughness {
                    let push = blast.map_or(blow.push, |loading| loading.per_area.normalize());
                    burst.push((bubble.collider, push));
                }
            }
            if burst.is_empty() {
                continue;
            }
            for (collider, push) in &burst {
                if let Some(look) = looks.get(*collider).cloned() {
                    fling_shards(
                        world, body.0, *collider, &look, *push, &entities, &lazy, &mut rng,
                    );
                }
                world.detach_collider(body.0, *collider);
                looks.remove(*collider);
            }
            glass
                .bubbles
                .retain(|bubble| burst.iter().all(|(gone, _)| *gone != bubble.collider));
            let kept = world
                .body(body.0)
                .map_or_else(Vec::new, |b| b.colliders().to_vec());
            let moved = world.recenter_on_colliders(body.0);
            if let Some(fracture) = fracture {
                fracture.retain(&kept);
                fracture.graph.follow_origin(moved);
            }
            world.wake_body(body.0);
            looks.mark_changed();
        }
    }
}

/// Sees to the bubbles of a compound that has just come apart. Those on a
/// piece with stone are the piece's, and burst on as light a blow as before
/// if the piece is held where it stands, on none if it is loose; those left
/// with no stone burst.
pub struct BubbleShareSystem;

impl<'a> System<'a> for BubbleShareSystem {
    type SystemData = (
        Entities<'a>,
        Read<'a, PieceSplits>,
        WriteStorage<'a, GlassBubbles>,
        ReadStorage<'a, RigidBodyComponent>,
        ReadStorage<'a, PartLooks>,
        Write<'a, PhysicsResource>,
        Read<'a, LazyUpdate>,
    );

    fn run(
        &mut self,
        (entities, splits, mut bubbles, bodies, looks, mut physics, lazy): Self::SystemData,
    ) {
        let mut came_apart: Vec<Entity> = Vec::new();
        for split in splits.iter() {
            let is_held = bodies
                .get(split.piece)
                .and_then(|body| physics.world.body(body.0))
                .is_some_and(RigidBody::is_static);
            let share = bubbles.get(split.from).map(|glass| {
                if is_held {
                    glass.clone()
                } else {
                    glass.carried_off()
                }
            });
            if let Some(share) = share {
                let _ = bubbles.insert(split.piece, share);
                came_apart.extend([split.piece, split.from]);
            }
        }
        came_apart.sort_unstable();
        came_apart.dedup();

        let mut rng = rand::thread_rng();
        for entity in came_apart {
            let (Some(glass), Some(body)) = (bubbles.get_mut(entity), bodies.get(entity)) else {
                continue;
            };
            let Some(rigid) = physics.world.body(body.0) else {
                continue;
            };
            glass
                .bubbles
                .retain(|bubble| rigid.colliders().contains(&bubble.collider));
            if glass.bubbles.is_empty() {
                bubbles.remove(entity);
                continue;
            }
            if glass.bubbles.len() < rigid.colliders().len() {
                continue;
            }
            for bubble in &glass.bubbles {
                if let Some(look) = looks
                    .get(entity)
                    .and_then(|looks| looks.get(bubble.collider))
                {
                    fling_shards(
                        &physics.world,
                        body.0,
                        bubble.collider,
                        look,
                        Vector3::zeros(),
                        &entities,
                        &lazy,
                        &mut rng,
                    );
                }
            }
            physics.world.remove_body(body.0);
            let _ = entities.delete(entity);
        }
    }
}

/// The bubble `collider` on `body`, drawn as `look`, burst: a glitter where
/// it was, and its shards flung out of its middle as flinders, the way a
/// blast pushed it (`push`) more than any other.
#[allow(clippy::too_many_arguments)]
fn fling_shards(
    world: &PhysicsWorld,
    body: RigidBodyHandle,
    collider: ColliderHandle,
    look: &crate::model::Look,
    push: Vector3<f32>,
    entities: &Entities,
    lazy: &LazyUpdate,
    rng: &mut impl Rng,
) {
    let (Some(rigid), Some(shape)) = (world.body(body), world.collider(collider)) else {
        return;
    };
    let frame = shape.world_transform(rigid.position(), rigid.rotation());
    let middle = Point3::from(frame.translation.vector);
    lazy.create_entity(entities)
        .with(Position(middle.coords))
        .with(glitter_emitter(BURST_GLITTER))
        .build();
    for mut primitives in shattered(look.primitives(), SHARDS) {
        let vertices: Vec<Vector3<f32>> = primitives
            .iter()
            .flat_map(|mesh| mesh.vertices.iter().map(|v| v.pos))
            .collect();
        let centre = vertices.iter().sum::<Vector3<f32>>() / vertices.len().max(1) as f32;
        for vertex in primitives.iter_mut().flat_map(|mesh| &mut mesh.vertices) {
            vertex.pos -= centre;
        }
        let area: f32 = primitives
            .iter()
            .map(|mesh| {
                let points: Vec<Vector3<f32>> = mesh.vertices.iter().map(|v| v.pos).collect();
                surface_area(&points, &mesh.indices)
            })
            .sum();
        let at = frame * Point3::from(centre);
        let out = (frame.rotation * centre)
            .try_normalize(1e-6)
            .unwrap_or_else(Vector3::y);
        let way = (out + push * BLAST_BIAS).try_normalize(1e-6).unwrap_or(out);
        let spin = Vector3::new(rng.gen(), rng.gen(), rng.gen())
            .map(|c: f32| (c - 0.5) * 2.0 * SHARD_SPIN);
        let velocity = rigid.velocity_at(at) + way * rng.gen_range(SHARD_SPEED.0..SHARD_SPEED.1);
        let mut flight = Flight::new(
            at,
            velocity,
            spin,
            primitives
                .iter()
                .flat_map(|mesh| mesh.vertices.iter().map(|v| v.pos)),
        )
        .with_drag(area, (area * WALL_THICKNESS * GLASS_DENSITY).max(1e-4));
        flight.orientation = frame.rotation;
        let model = Arc::new(Model::single_level(vec![ModelPart::new(primitives)]));
        lazy.create_entity(entities)
            .with(Position(at.coords))
            .with(Orientation(flight.orientation))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .with(Flinder::new(flight, Some(glitter_emitter(LANDING_GLITTER))).off([body]))
            .build();
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::UnitQuaternion;
    use specs::{RunNow, World, WorldExt};

    use super::*;
    use crate::app::breakage;
    use crate::explosion::Explosion;
    use crate::fracture::{Bond, PartGraph};
    use crate::physics::{ColliderDesc, ConstraintKind, RigidBodyDesc};
    use crate::time::Time;

    /// A loose body's origin goes to its new centre of mass when a bubble of
    /// it bursts, and what bonds the rest is still where it was.
    #[test]
    fn the_bonds_of_a_loose_piece_stay_put_when_its_bubble_bursts() {
        let mut world = World::new();
        breakage::register(&mut world);
        let mut physics = PhysicsResource::default();
        let body = physics.world.create_body(RigidBodyDesc::dynamic());
        let mut attach = |x: f32| {
            let ball = ColliderDesc::sphere(0.4)
                .density(1000.0)
                .offset_translation(Vector3::x() * x);
            physics.world.attach_collider(body, ball).unwrap()
        };
        let (glass, near, far) = (attach(0.0), attach(1.0), attach(2.0));
        let mut graph = PartGraph::default();
        let parts = [glass, near, far].map(|collider| graph.add_part([collider]));
        let joint = Vector3::x() * 1.5;
        graph.bond(Bond {
            a: parts[1],
            b: parts[2],
            anchor: Point3::from(joint),
            reach: 0.4,
            threshold: f32::MAX,
            toughness: None,
        });
        let entity = world
            .create_entity()
            .with(RigidBodyComponent(body))
            .with(PartLooks::default())
            .with(CompoundFracture::new(graph))
            .with(GlassBubbles {
                bubbles: vec![Bubble { collider: glass }],
                strength: 1.0,
                toughness: 1.0,
            })
            .build();
        let start = physics.world.body(body).unwrap().position();
        world.insert(physics);
        {
            let mut queue = world.write_resource::<PhysicsImpulseQueue>();
            queue.push(Explosion::new(Point3::new(-1.0, 0.0, 0.0)).physics_impulse());
            queue.drain().for_each(drop);
        }

        BubbleBurstSystem.run_now(&world);

        let physics = world.read_resource::<PhysicsResource>();
        let rigid = physics.world.body(body).unwrap();
        assert!(!rigid.colliders().contains(&glass), "the bubble held");
        let moved = rigid.position() - start;
        assert!(moved.x > 0.3, "its origin stayed at {moved:?}");
        let fractures = world.read_storage::<CompoundFracture>();
        let bond = fractures.get(entity).unwrap().graph.bonds()[0];
        let off = (bond.anchor.coords + moved - joint).norm();
        assert!(off < 1.0e-4, "the bond moved {off} m");
    }

    /// Two bubbles, each between stones that hold it: `loose` with both of its
    /// own cut off, and `carried` with the one that still holds it. Neither is
    /// left a ball of its own; the one on its stone stays whole on it, until
    /// that goes too.
    #[test]
    fn a_bubble_goes_with_its_stone_and_bursts_without_any() {
        let mut world = World::new();
        breakage::register(&mut world);
        world.insert(Time::default());
        let mut physics = PhysicsResource::default();
        let body = physics.world.create_body(RigidBodyDesc::dynamic());
        let colliders = [0.0, 1.0, 2.0, 3.0, 9.0].map(|x| {
            let half = if x == 9.0 { 2.0 } else { 0.4 };
            let block = ColliderDesc::box_shape(Vector3::repeat(half)).density(1000.0);
            let block = block.offset_translation(Vector3::x() * x);
            physics.world.attach_collider(body, block).unwrap()
        });
        let [carried, stone, loose, _, _] = colliders;
        let mut graph = PartGraph::default();
        let parts = colliders.map(|collider| graph.add_part([collider]));
        for (a, b) in [(0, 1), (1, 4), (2, 3), (3, 4)] {
            graph.bond(Bond {
                a: parts[a],
                b: parts[b],
                anchor: Point3::origin(),
                reach: 0.4,
                threshold: f32::MAX,
                toughness: None,
            });
        }
        let glass = [carried, loose].map(|collider| Bubble { collider });
        let entity = world
            .create_entity()
            .with(RigidBodyComponent(body))
            .with(PartLooks::default())
            .with(CompoundFracture::new(graph))
            .with(GlassBubbles {
                bubbles: glass.to_vec(),
                strength: 1.0,
                toughness: 1.0,
            })
            .build();
        world.insert(physics);

        // The stone between `loose` and the rest goes, and with it every bond
        // of the glass; the one by `carried` comes away with it.
        {
            let mut fractures = world.write_storage::<CompoundFracture>();
            let fracture = fractures.get_mut(entity).unwrap();
            fracture.sever(parts[3], Vector3::zeros());
            fracture.graph.break_bonds(|bond| bond.holds(parts[4]));
        }
        breakage::run(&mut world);
        let piece = piece_of(&world, carried).expect("the bubble burst on its stone");
        assert_eq!(piece, piece_of(&world, stone).unwrap());
        assert!(
            piece_of(&world, loose).is_none(),
            "a ball of glass is loose"
        );

        let entity = {
            let bodies = world.read_storage::<RigidBodyComponent>();
            let entities = world.entities();
            let of_piece = (&entities, &bodies).join().find(|(_, b)| b.0 == piece);
            of_piece.unwrap().0
        };
        {
            let mut fractures = world.write_storage::<CompoundFracture>();
            let fracture = fractures.get_mut(entity).unwrap();
            fracture.sever(parts[1], Vector3::zeros());
        }
        breakage::run(&mut world);
        assert!(piece_of(&world, stone).is_some());
        assert!(
            piece_of(&world, carried).is_none(),
            "a ball of glass is loose"
        );
    }

    /// A block with a bubble on each half, held by a weld at either end and cut
    /// in two: a blast bursts the glass on a half that stands held, and none
    /// on one that came off.
    #[test]
    fn a_blast_bursts_the_glass_of_a_held_half_and_not_of_a_loose_one() {
        for piece_is_held in [true, false] {
            let mut world = World::new();
            breakage::register(&mut world);
            let mut physics = PhysicsResource::default();
            let body = physics.world.create_body(RigidBodyDesc::static_body());
            let colliders = [0.0, 1.0, 4.0, 5.0].map(|x| {
                let block = ColliderDesc::box_shape(Vector3::repeat(0.4)).density(1000.0);
                let block = block.offset_translation(Vector3::x() * x);
                physics.world.attach_collider(body, block).unwrap()
            });
            let mut graph = PartGraph::default();
            let parts = colliders.map(|collider| graph.add_part([collider]));
            for (a, b) in [(0, 1), (2, 3)] {
                graph.bond(Bond {
                    a: parts[a],
                    b: parts[b],
                    anchor: Point3::origin(),
                    reach: 0.4,
                    threshold: f32::MAX,
                    toughness: None,
                });
            }
            // The half the ties do not favour is the one that splits off.
            let ties: &[usize] = if piece_is_held { &[1, 2] } else { &[1] };
            for &tied in ties {
                let weld = physics.world.create_constraint(ConstraintKind::world_fixed(
                    body,
                    Point3::origin(),
                    Vector3::zeros(),
                    &UnitQuaternion::identity(),
                    0.0,
                    f32::MAX,
                ));
                graph.tie(weld, parts[tied]);
            }
            let mut fracture = CompoundFracture::new(graph);
            fracture.split_pending = true;
            world
                .create_entity()
                .with(RigidBodyComponent(body))
                .with(PartLooks::default())
                .with(fracture)
                .with(GlassBubbles {
                    bubbles: [0, 3]
                        .map(|i| Bubble {
                            collider: colliders[i],
                        })
                        .to_vec(),
                    strength: 1.0,
                    toughness: 1.0,
                })
                .build();
            world.insert(physics);
            breakage::run(&mut world);
            let halves = [0, 3].map(|i| piece_of(&world, colliders[i]).expect("it is whole"));
            let split_off = halves.iter().position(|half| *half != body).unwrap();
            assert_ne!(halves[0], halves[1]);
            {
                let physics = world.read_resource::<PhysicsResource>();
                let piece = physics.world.body(halves[split_off]).unwrap();
                assert_eq!(piece.is_static(), piece_is_held);
            }
            {
                let mut queue = world.write_resource::<PhysicsImpulseQueue>();
                queue.push(Explosion::new(Point3::new(2.5, 0.0, 0.0)).physics_impulse());
                queue.drain().for_each(drop);
            }

            BubbleBurstSystem.run_now(&world);

            let glass = colliders[[0, 3][split_off]];
            assert_eq!(
                piece_of(&world, glass).is_none(),
                piece_is_held,
                "held: {piece_is_held}"
            );
        }
    }

    /// The body `collider` is on, if it is still on one.
    fn piece_of(world: &World, collider: ColliderHandle) -> Option<RigidBodyHandle> {
        let physics = world.read_resource::<PhysicsResource>();
        let bodies = world.read_storage::<RigidBodyComponent>();
        let mut bodies = bodies.join().map(|body| body.0);
        bodies.find(|body| {
            let rigid = physics.world.body(*body);
            rigid.is_some_and(|rigid| rigid.colliders().contains(&collider))
        })
    }
}
