//! Fracture ECS system.

use std::sync::Arc;

use nalgebra::{Isometry3, Vector3};
use specs::{Entities, Entity, Join, Read, System, Write, WriteStorage};

use super::blast_motion::BlastMotion;
use super::components::CompoundFracture;
use super::contact_blow::contact_blows;
use super::debris::{glitter_emitter, Debris, DebrisBudget};
use super::let_go::let_go;
use super::load::{may_break, BondLoads};
use super::parts::PartId;
use super::piece_split::{PieceSplit, PieceSplits};
use super::torn_side::TornSides;
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::flinders::{surface_area, Flight, Flinder};
use crate::model::{Model, PartLooks};
use crate::physics::{
    ColliderHandle, PhysicsImpulse, PhysicsImpulseQueue, PhysicsWorld, RigidBodyHandle,
};
use crate::systems::PhysicsResource;

/// Breaks the bonds of compound bodies whose load exceeds what they can
/// hold, then splits every group of parts still bonded but the one that
/// stays off onto a body of its own.
///
/// Each bond is judged by what it would tear off ([`TornSides`]: the side
/// not held by the world through a tie, else the lighter), or where it
/// holds if it is in a cycle and tears nothing off on its own. Two loads:
///
/// - **Blast.** `PhysicsImpulseQueue::last_impulses()`' loading per area at
///   the torn-off side's centre of mass, so a blast beside one branch takes
///   that branch and not its neighbour at the same fork.
/// - **Impact.** The hardest blow the torn-off side's colliders took
///   ([`contact_blows`]: the impulse of a hit), felt at the anchor over the
///   bond's reach.
///
/// A frame with no blast and no blow past the least toughness among the
/// bonds cannot break any, and its bonds are not judged.
///
/// The group that stays is the tied one, else the heaviest. Every other
/// group goes whole through `PhysicsWorld::split_off`, taking its ties, its
/// share of the compound and of the looks, its kick part by part, and a
/// [`PieceSplit`] for the owners to add their own share.
///
/// Of a static compound, what keeps a tie stays static, be it the group that
/// stays or a piece, and what keeps none is dynamic ([`let_go`]).
pub struct FractureSystem;

impl<'a> System<'a> for FractureSystem {
    #[allow(clippy::type_complexity)]
    type SystemData = (
        Entities<'a>,
        Write<'a, PhysicsResource>,
        WriteStorage<'a, CompoundFracture>,
        WriteStorage<'a, RigidBodyComponent>,
        WriteStorage<'a, PartLooks>,
        WriteStorage<'a, Position>,
        WriteStorage<'a, Velocity>,
        WriteStorage<'a, Orientation>,
        WriteStorage<'a, Renderable>,
        WriteStorage<'a, Debris>,
        Write<'a, PieceSplits>,
        Read<'a, PhysicsImpulseQueue>,
        Read<'a, DebrisBudget>,
        WriteStorage<'a, ModelInstance>,
        WriteStorage<'a, Flinder>,
    );

    fn run(&mut self, data: Self::SystemData) {
        let (
            entities,
            mut physics,
            mut fractures,
            mut bodies,
            mut looks,
            mut positions,
            mut velocities,
            mut orientations,
            mut renderables,
            mut debris,
            mut splits,
            impulse_queue,
            budget,
            mut models,
            mut flinders,
        ) = data;
        splits.clear();
        let blasts = impulse_queue.last_impulses();

        let mut breaking: Vec<(Entity, RigidBodyHandle)> = Vec::new();
        for (entity, fracture, body) in (&entities, &mut fractures, &bodies).join() {
            if judge(&physics, fracture, body.0, blasts) {
                breaking.push((entity, body.0));
            }
        }

        for (entity, body) in breaking {
            let Some(fracture) = fractures.get_mut(entity) else {
                continue;
            };
            let pieces = split(&mut physics, fracture, body, looks.get_mut(entity), blasts);
            if pieces.is_empty() {
                continue;
            }
            let kept: Vec<ColliderHandle> = physics
                .world
                .body(body)
                .map_or_else(Vec::new, |b| b.colliders().to_vec());
            let shares: Vec<(CompoundFracture, Option<Debris>)> = pieces
                .iter()
                .map(|piece| {
                    let share = fracture.share(&piece.parts);
                    let debris = fracture.sheds_debris.then(|| {
                        let size = piece_volume(&physics, &piece.colliders);
                        Debris::new(entity, size)
                    });
                    (share, debris)
                })
                .collect();
            fracture.retain(&kept);

            for (piece, (share, piece_debris)) in pieces.iter().zip(shares) {
                let piece_looks = looks
                    .get(entity)
                    .map(|l| l.share(&piece.colliders))
                    .unwrap_or_default();
                // A tiny piece flies off as a flinder, unless something holds
                // it where it is.
                let tiny = piece_debris.is_some_and(|d| d.size < budget.flinder_volume);
                if tiny && !physics.world.is_held_by_world(piece.body) {
                    if let Some((flinder, model)) =
                        flinder_of(&mut physics.world, piece.body, &piece_looks, budget.glitter)
                    {
                        let new_entity = entities.create();
                        let flight = &flinder.flight;
                        let _ = positions.insert(new_entity, Position(flight.position.coords));
                        let _ = orientations.insert(new_entity, Orientation(flight.orientation));
                        let _ = models.insert(new_entity, ModelInstance::new(model));
                        let _ = renderables.insert(new_entity, Renderable);
                        let _ = flinders.insert(new_entity, flinder.off([body]));
                        continue;
                    }
                }
                let Some(new_body) = physics.world.body(piece.body) else {
                    continue;
                };
                let new_entity = entities.create();
                let _ = positions.insert(new_entity, Position(new_body.position().coords));
                let _ = velocities.insert(new_entity, Velocity(new_body.linear_velocity()));
                let _ = orientations.insert(new_entity, Orientation(new_body.rotation()));
                let _ = bodies.insert(new_entity, RigidBodyComponent(piece.body));
                let _ = renderables.insert(new_entity, Renderable);
                let _ = looks.insert(new_entity, piece_looks);
                let _ = fractures.insert(new_entity, share);
                if let Some(piece_debris) = piece_debris {
                    let _ = debris.insert(new_entity, piece_debris);
                }
                splits.push(PieceSplit {
                    from: entity,
                    piece: new_entity,
                });
            }

            // The kept body re-centred on what it holds, so its looks are
            // drawn again about its new origin as well as without the
            // pieces that left.
            if let Some(looks) = looks.get_mut(entity) {
                looks.retain(&kept);
                looks.mark_changed();
            }
        }
    }
}

/// `body`, a piece too small to be a body, taken out of `world` as a
/// flinder: flying on as the body moved, drawn as `looks` show it, and
/// glittering with `glitter` flecks where it strikes something. `None`,
/// with the body left as it is, for a piece with nothing to draw.
fn flinder_of(
    world: &mut PhysicsWorld,
    body: RigidBodyHandle,
    looks: &PartLooks,
    glitter: u32,
) -> Option<(Flinder, Arc<Model>)> {
    let model = looks.drawn(world, body)?;
    let rigid = world.body(body)?;
    let meshes = model.parts().iter().flat_map(|part| &part.primitives);
    let surface: f32 = meshes
        .clone()
        .map(|mesh| {
            let vertices: Vec<Vector3<f32>> = mesh.vertices.iter().map(|v| v.pos).collect();
            surface_area(&vertices, &mesh.indices)
        })
        .sum();
    let mut flight = Flight::new(
        rigid.position(),
        rigid.linear_velocity(),
        rigid.angular_velocity(),
        meshes.flat_map(|mesh| mesh.vertices.iter().map(|v| v.pos)),
    )
    .with_drag(surface, rigid.mass());
    flight.orientation = rigid.rotation();
    world.remove_body(body);
    let ending = (glitter > 0).then(|| glitter_emitter(glitter));
    Some((Flinder::new(flight, ending), model))
}

/// Judge a compound's loads for the frame and break the bonds that cannot
/// hold. Whether it must split.
fn judge(
    physics: &PhysicsResource,
    fracture: &mut CompoundFracture,
    body: RigidBodyHandle,
    blasts: &[PhysicsImpulse],
) -> bool {
    let Some(rigid) = physics.world.body(body) else {
        return false;
    };
    let colliders = rigid.colliders().to_vec();
    let pose = Isometry3::from_parts(rigid.position().coords.into(), rigid.rotation());

    let mut spikes = contact_blows(&physics.world, body, &colliders);
    for spike in &mut spikes {
        spike.magnitude /= fracture.toughened;
    }
    // One part has no bonds to judge, but it may have been severed from what
    // held it up.
    if fracture.graph.parts().len() <= 1 && !fracture.released {
        return fracture.split_pending;
    }
    let blasted = !blasts.is_empty();
    if !may_break(
        &fracture.graph,
        &spikes,
        blasted,
        fracture.default_toughness,
    ) {
        return fracture.split_pending;
    }

    let sides = TornSides::on_body(&physics.world, body, &fracture.graph);
    let loads = BondLoads::new(
        &fracture.graph,
        colliders.into_iter().zip(spikes),
        blasts,
        pose,
        sides,
        fracture.default_toughness,
    );
    let breaks: Vec<bool> = fracture
        .graph
        .bonds()
        .iter()
        .map(|bond| loads.breaks(&fracture.graph, bond))
        .collect();
    let mut verdicts = breaks.into_iter();
    let broke = fracture
        .graph
        .break_bonds(|_| verdicts.next().unwrap_or(false));
    broke > 0 || fracture.split_pending
}

/// One group split off onto a body of its own.
struct Piece {
    parts: Vec<PartId>,
    colliders: Vec<ColliderHandle>,
    body: RigidBodyHandle,
}

/// Split every group but the one that stays off `body`, each through
/// `split_off` with its ties, kicked part by part. The compound's graph
/// still holds every part when this returns, its anchors in the kept body's
/// frame; each piece's share is taken from it.
fn split(
    physics: &mut PhysicsResource,
    fracture: &mut CompoundFracture,
    body: RigidBodyHandle,
    looks: Option<&mut PartLooks>,
    blasts: &[PhysicsImpulse],
) -> Vec<Piece> {
    fracture.split_pending = false;
    for constraint in fracture.untied.drain(..) {
        physics.world.remove_constraint(constraint);
    }
    if std::mem::take(&mut fracture.released) {
        for constraint in fracture.graph.release() {
            physics.world.remove_constraint(constraint);
        }
    }

    let groups = fracture.graph.groups();
    let weight = |part: PartId| -> f32 {
        fracture
            .graph
            .colliders_of(&[part])
            .iter()
            .filter_map(|c| physics.world.collider(*c))
            .map(|c| c.mass())
            .sum()
    };
    let Some(kept) = fracture.graph.kept_group(&groups, weight) else {
        return Vec::new();
    };
    let inherited = BlastMotion::of(&physics.world, body);

    let mut pieces = Vec::new();
    for (index, group) in groups.iter().enumerate() {
        if index == kept {
            continue;
        }
        let colliders = fracture.graph.colliders_of(group);
        let ties = fracture.graph.ties_of(group);
        let Some(source) = physics.world.body(body) else {
            continue;
        };
        let traits = fracture.pieces.body(source, !ties.is_empty());
        let Some(made) = physics.world.split_off(body, &colliders, &ties, traits) else {
            continue;
        };
        // The piece's bonds are re-expressed in its own frame when its share
        // is taken; everything left follows the kept body's origin.
        let rest: Vec<PartId> = fracture
            .graph
            .parts()
            .iter()
            .map(|part| part.id)
            .filter(|id| !group.contains(id))
            .collect();
        let kept_moved = -made.kept_moved;
        fracture
            .graph
            .transform_anchors(group, &made.new_frame.inverse());
        fracture.graph.transform_anchors(
            &rest,
            &Isometry3::translation(kept_moved.x, kept_moved.y, kept_moved.z),
        );
        for part in group {
            kick(physics, fracture, made.body, *part, blasts, &inherited);
        }
        pieces.push(Piece {
            parts: group.clone(),
            colliders,
            body: made.body,
        });
    }

    let is_untied = fracture.graph.ties_of(&groups[kept]).is_empty();
    let is_static = physics.world.body(body).is_some_and(|b| b.is_static());
    if is_static && is_untied {
        let_go(&mut physics.world, body, Some(fracture), looks);
    }

    // What severed a part that stayed pushes it, and its own share of the
    // blast less what the whole was given, as for every piece.
    for part in &groups[kept] {
        kick(physics, fracture, body, *part, blasts, &inherited);
    }
    fracture.kicks.clear();
    pieces
}

/// Push `part`, now on `body`, at its own centre of mass: its share of
/// `blasts`, by the area its colliders show them, less what it already
/// carries of the blast that moved the whole (`inherited`), and whatever
/// severed it. A group struck off-centre spins.
fn kick(
    physics: &mut PhysicsResource,
    fracture: &CompoundFracture,
    body: RigidBodyHandle,
    part: PartId,
    blasts: &[PhysicsImpulse],
    inherited: &BlastMotion,
) {
    let colliders = fracture.graph.colliders_of(&[part]);
    let Some((mass, centre)) = physics.world.mass_centre_of(body, &colliders) else {
        return;
    };
    let own: Vector3<f32> = blasts
        .iter()
        .filter_map(|blast| physics.world.impulse_on_colliders(body, &colliders, blast))
        .map(|(impulse, _)| impulse)
        .sum();
    let blast = own - mass * inherited.at(centre);
    let impulse = blast + fracture.kick_of(part);
    if impulse != Vector3::zeros() {
        physics.world.apply_impulse_at_point(body, impulse, centre);
    }
}

/// The volume of a piece's colliders together, m³: the size the debris
/// budget ranks it by. A triangle surface counts as its solid.
fn piece_volume(physics: &PhysicsResource, colliders: &[ColliderHandle]) -> f32 {
    colliders
        .iter()
        .filter_map(|c| physics.world.collider(*c))
        .map(|c| c.shape().solid().volume())
        .sum()
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use nalgebra::{Point3, Vector3};
    use specs::{Builder, Join, RunNow, World, WorldExt};

    use super::*;
    use crate::collision::convex_hull::cube_hull;
    use crate::collision::{SurfaceId, TriangleSurface};
    use crate::components::ModelInstance;
    use crate::debug::DebugLines;
    use crate::flinders::Flinder;
    use crate::fracture::{Bond, PartGraph};
    use crate::geometry::{generate_cube_indices, generate_cube_vertices};
    use crate::model::Look;
    use crate::model::Mesh;
    use crate::model::MeshPrimitive;
    use crate::physics::bench_harness::geometry::FlatQuadGeometry;
    use crate::physics::stepping::{SequentialStepper, Stepper};
    use crate::physics::{
        BodyType, ColliderDesc, ConstraintKind, PhysicsConfig, PhysicsImpulse, PhysicsWorld,
        RigidBodyDesc,
    };
    use crate::rendering::colour::Colour;
    use crate::rendering::material::MaterialId;
    use crate::systems::PartDrawSystem;
    use crate::time::Time;

    const FRAME_DT: f32 = 1.0 / 60.0;
    const HALF: Vector3<f32> = Vector3::new(0.5, 0.5, 0.5);

    /// A four-block slab, the shape of one course of an igloo wall, heavy
    /// enough that its own weight is the interesting quantity.
    fn compound_slab(
        world: &mut PhysicsWorld,
        height: f32,
        velocity: Vector3<f32>,
    ) -> (RigidBodyHandle, Vec<ColliderHandle>) {
        let body = world.create_body(
            RigidBodyDesc::dynamic()
                .position(Point3::new(0.0, height, 0.0))
                .linear_velocity(velocity),
        );
        let handles = (0..4)
            .map(|i| {
                world
                    .attach_collider(
                        body,
                        ColliderDesc::box_shape(HALF)
                            .offset_translation(Vector3::new(i as f32 - 1.5, 0.0, 0.0))
                            .density(900.0)
                            .restitution(0.0),
                    )
                    .expect("collider attaches to a live body")
            })
            .collect();
        (body, handles)
    }

    /// Run the world and report the largest blow any collider took over the
    /// frames in `window`, exactly as `FractureSystem` would read it.
    ///
    /// `drive`, when given, is forced onto the body's linear velocity every
    /// frame — a stand-in for something that keeps pushing.
    fn peak_blow(
        world: &mut PhysicsWorld,
        body: RigidBodyHandle,
        colliders: &[ColliderHandle],
        frames: usize,
        window: std::ops::Range<usize>,
        drive: Option<Vector3<f32>>,
    ) -> f32 {
        let geometry = FlatQuadGeometry::new(50.0);
        let mut stepper = SequentialStepper::new(FRAME_DT, 4);
        let mut debug = DebugLines::default();
        let mut peak = 0.0f32;

        for frame in 0..frames {
            if let (Some(velocity), Some(body_mut)) = (drive, world.body_mut(body)) {
                body_mut.set_linear_velocity(velocity);
            }
            stepper.step(world, FRAME_DT, &geometry, &[], &[], &mut debug);
            if window.contains(&frame) {
                peak = peak.max(strongest(world, body, colliders));
            }
        }
        peak
    }

    /// The hardest blow any of `colliders` took in the last step.
    fn strongest(world: &PhysicsWorld, body: RigidBodyHandle, colliders: &[ColliderHandle]) -> f32 {
        contact_blows(world, body, colliders)
            .into_iter()
            .fold(0.0f32, |m, blow| m.max(blow.magnitude))
    }

    /// A compound's own weight, and something pushing it along, deal its
    /// colliders no blow; a landing deals them one.
    #[test]
    fn a_landing_is_a_blow_and_a_compound_sitting_still_is_none() {
        let mut awake = PhysicsConfig::default();
        awake.sleep.enabled = false;

        let mut resting_world = PhysicsWorld::new(awake.clone());
        let (resting, resting_colliders) = compound_slab(&mut resting_world, 0.5, Vector3::zeros());
        let resting_peak = peak_blow(
            &mut resting_world,
            resting,
            &resting_colliders,
            240,
            60..240,
            None,
        );

        let mut pushed_world = PhysicsWorld::new(awake);
        let (pushed, pushed_colliders) = compound_slab(&mut pushed_world, 0.5, Vector3::zeros());
        let pushed_peak = peak_blow(
            &mut pushed_world,
            pushed,
            &pushed_colliders,
            240,
            60..240,
            Some(Vector3::new(3.0, 0.0, 0.0)),
        );

        let mut dropped_world = PhysicsWorld::new(PhysicsConfig::default());
        let (dropped, dropped_colliders) =
            compound_slab(&mut dropped_world, 4.0, Vector3::new(0.0, -12.0, 0.0));
        let landing_peak = peak_blow(
            &mut dropped_world,
            dropped,
            &dropped_colliders,
            240,
            0..240,
            None,
        );

        assert_eq!(resting_peak, 0.0, "resting");
        assert_eq!(pushed_peak, 0.0, "pushed");
        let mass = dropped_world.body(dropped).unwrap().mass();
        assert!(
            landing_peak > 0.5 * mass * 12.0,
            "landing {landing_peak} N·s of {mass} kg at 12 m/s"
        );
    }

    /// A landing on one block of a compound is that block's blow alone:
    /// asked after another of its blocks, it is none of that one's.
    #[test]
    fn a_blow_on_one_collider_is_not_another_s() {
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let (body, colliders) = compound_slab(&mut world, 4.0, Vector3::new(0.0, -12.0, 0.0));
        let (struck, spared) = (&colliders[..2], &colliders[2..]);
        // Tilted onto one end, so only that end's blocks land.
        world
            .body_mut(body)
            .unwrap()
            .set_rotation(nalgebra::UnitQuaternion::from_axis_angle(
                &Vector3::z_axis(),
                0.3,
            ));
        let geometry = FlatQuadGeometry::new(50.0);
        let mut stepper = SequentialStepper::new(FRAME_DT, 4);
        let mut debug = DebugLines::default();
        let (mut on_struck, mut on_spared) = (0.0f32, 0.0f32);
        for _ in 0..20 {
            stepper.step(&mut world, FRAME_DT, &geometry, &[], &[], &mut debug);
            let blows = contact_blows(&world, body, &colliders);
            if blows.iter().any(|blow| blow.magnitude > 0.0) {
                on_struck = strongest(&world, body, struck);
                on_spared = strongest(&world, body, spared);
                break;
            }
        }
        assert!(on_struck > 0.0, "the landing dealt no blow");
        assert_eq!(on_spared, 0.0, "the raised end took the landing's blow");
    }

    /// Waking up is not an impact: a slab that slept and is set sliding
    /// deals its colliders no blow.
    #[test]
    fn waking_up_is_no_blow() {
        let geometry = FlatQuadGeometry::new(50.0);
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let (body, colliders) = compound_slab(&mut world, 0.5, Vector3::zeros());
        let mut stepper = SequentialStepper::new(FRAME_DT, 4);
        let mut debug = DebugLines::default();

        let mut slept = false;
        for _ in 0..600 {
            stepper.step(&mut world, FRAME_DT, &geometry, &[], &[], &mut debug);
            if world.is_sleeping(body) {
                slept = true;
                break;
            }
        }
        assert!(slept, "the slab never settled; the test cannot run");

        world
            .body_mut(body)
            .unwrap()
            .set_linear_velocity(Vector3::new(0.4, 0.0, 0.0));
        world.wake_body(body);

        let mut peak = 0.0f32;
        for _ in 0..30 {
            stepper.step(&mut world, FRAME_DT, &geometry, &[], &[], &mut debug);
            peak = peak.max(strongest(&world, body, &colliders));
        }
        assert_eq!(peak, 0.0, "waking read as a blow");
    }

    /// A world with the fracture and drawing systems' storages and a row of
    /// `count` boxes at `origin`, a part each, bonded to the next at the face
    /// they share, each drawn as a cube.
    fn row_world(count: usize, origin: Point3<f32>) -> (World, specs::Entity, RigidBodyHandle) {
        let mut world = World::new();
        crate::app::breakage::register(&mut world);
        world.insert(Time::fixed(FRAME_DT));

        let mut physics_world = PhysicsWorld::new(PhysicsConfig::default());
        let body = physics_world.create_body(RigidBodyDesc::dynamic().position(origin));
        let centre = (count as f32 - 1.0) * 0.5;
        let children: Vec<ColliderHandle> = (0..count)
            .map(|i| {
                physics_world
                    .attach_collider(
                        body,
                        ColliderDesc::box_shape(HALF)
                            .offset_translation(Vector3::new(i as f32 - centre, 0.0, 0.0))
                            .density(500.0),
                    )
                    .expect("collider attaches to a live body")
            })
            .collect();
        let mut graph = PartGraph::default();
        let parts: Vec<PartId> = children.iter().map(|c| graph.add_part([*c])).collect();
        for (i, pair) in parts.windows(2).enumerate() {
            graph.bond(Bond {
                a: pair[0],
                b: pair[1],
                anchor: Point3::new(i as f32 + 0.5 - centre, 0.0, 0.0),
                reach: 2.0,
                threshold: 10.0,
                toughness: Some(10.0),
            });
        }
        let look = Arc::new(Look::single_level(vec![MeshPrimitive::new(
            Mesh::new(
                generate_cube_vertices(HALF, Colour::WHITE),
                generate_cube_indices(),
            ),
            MaterialId(0),
        )]));
        let looks = PartLooks::new(children.iter().map(|c| (*c, look.clone())));
        world.insert(PhysicsResource::new(
            physics_world,
            Box::new(SequentialStepper::new(FRAME_DT, 4)),
        ));
        let entity = world
            .create_entity()
            .with(Position(origin.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation(nalgebra::UnitQuaternion::identity()))
            .with(RigidBodyComponent(body))
            .with(Renderable)
            .with(looks)
            .with(CompoundFracture::new(graph))
            .build();
        (world, entity, body)
    }

    /// A blast this frame, as the physics step leaves it for the systems after.
    fn blast_at(world: &mut World, at: Point3<f32>, radius: f32) {
        let mut queue = PhysicsImpulseQueue::default();
        queue.push(PhysicsImpulse::radial(at, radius, 5_000.0));
        let _ = queue.drain().count();
        world.insert(queue);
    }

    /// Step the physics world one frame with a blast at `at`, then leave
    /// the blast for the systems after, as the game does.
    fn blast_stepped(world: &mut World, at: Point3<f32>, radius: f32) {
        {
            let mut physics = world.write_resource::<PhysicsResource>();
            let mut stepper = SequentialStepper::new(FRAME_DT, 4);
            stepper.step(
                &mut physics.world,
                FRAME_DT,
                &FlatQuadGeometry::new(50.0),
                &[PhysicsImpulse::radial(at, radius, 5_000.0)],
                &[],
                &mut DebugLines::default(),
            );
        }
        blast_at(world, at, radius);
    }

    fn split_and_draw(world: &mut World) {
        FractureSystem.run_now(world);
        PartDrawSystem.run_now(world);
        world.maintain();
    }

    /// Every entity with a body: its body and how many colliders it holds.
    fn pieces(world: &World) -> Vec<(specs::Entity, RigidBodyHandle, usize)> {
        let physics = world.read_resource::<PhysicsResource>();
        let bodies = world.read_storage::<RigidBodyComponent>();
        (&world.entities(), &bodies)
            .join()
            .map(|(e, b)| {
                let count = physics.world.body(b.0).map_or(0, |b| b.colliders().len());
                (e, b.0, count)
            })
            .collect()
    }

    /// The flicker this guards: a structure jumped sideways for one frame at
    /// the moment it broke. Splitting moves the compound's origin onto what is
    /// left, and the drawing system, running after, must draw it there.
    #[test]
    fn a_broken_compound_is_drawn_where_its_body_actually_is() {
        let origin = Point3::new(0.0, 10.0, 0.0);
        let (mut world, entity, body) = row_world(4, origin);
        blast_at(&mut world, origin + Vector3::new(-1.5, 0.0, 0.0), 0.9);

        split_and_draw(&mut world);

        let recentred = {
            let physics = world.read_resource::<PhysicsResource>();
            let body = physics.world.body(body).expect("the remnant survives");
            assert!(
                body.colliders().len() < 4,
                "nothing broke off, so there is no recentring to check"
            );
            body.position()
        };
        assert!(
            (recentred - origin).magnitude() > 0.1,
            "the remnant's origin did not move, so this test proves nothing"
        );
        let positions = world.read_storage::<Position>();
        let drawn = positions.get(entity).expect("the remnant keeps a position");
        assert!(
            (drawn.0 - recentred.coords).magnitude() < 1e-5,
            "drawn at {:?} but the body is at {:?}",
            drawn.0,
            recentred.coords
        );
    }

    /// Every piece must be drawable on the very frame it breaks off, at the
    /// place it broke off from. It leaves the compound's model that frame,
    /// so any gap or displacement here is a piece that visibly blinks.
    #[test]
    fn a_split_piece_is_drawable_where_it_broke_off() {
        let origin = Point3::new(0.0, 10.0, 0.0);
        let (mut world, _, _) = row_world(4, origin);
        let broken_off = origin + Vector3::new(-1.5, 0.0, 0.0);
        blast_at(&mut world, origin + Vector3::new(-1.5, 0.0, 0.0), 0.9);

        split_and_draw(&mut world);

        let models = world.read_storage::<ModelInstance>();
        let positions = world.read_storage::<Position>();
        let drawn: Vec<Vector3<f32>> = (&models, &positions).join().map(|(_, p)| p.0).collect();
        assert_eq!(drawn.len(), 2, "the compound and its piece are drawn");
        assert!(
            drawn
                .iter()
                .any(|p| (p - broken_off.coords).magnitude() < 1e-4),
            "no drawn entity sits where the piece broke off: {drawn:?}"
        );
    }

    /// The rebuilt remnant model must still span the pieces it is made of,
    /// each look at its own collider, not stacked at the body's origin.
    #[test]
    fn a_rebuilt_remnant_still_spans_its_surviving_pieces() {
        let origin = Point3::new(0.0, 10.0, 0.0);
        let (mut world, entity, body) = row_world(4, origin);
        blast_at(&mut world, origin + Vector3::new(-1.5, 0.0, 0.0), 0.9);

        split_and_draw(&mut world);

        let models = world.read_storage::<ModelInstance>();
        let model = &models.get(entity).expect("the remnant keeps a model").model;
        let (mut model_min, mut model_max) = (
            Vector3::repeat(f32::INFINITY),
            Vector3::repeat(f32::NEG_INFINITY),
        );
        let mut vertex_count = 0;
        for vertex in model
            .parts()
            .iter()
            .flat_map(|part| &part.primitives)
            .flat_map(|primitive| &primitive.vertices)
        {
            model_min = model_min.inf(&vertex.pos);
            model_max = model_max.sup(&vertex.pos);
            vertex_count += 1;
        }

        let physics = world.read_resource::<PhysicsResource>();
        let remnant = physics.world.body(body).expect("the remnant survives");
        let (mut solid_min, mut solid_max) = (
            Vector3::repeat(f32::INFINITY),
            Vector3::repeat(f32::NEG_INFINITY),
        );
        for handle in remnant.colliders() {
            let centre = physics
                .world
                .collider(*handle)
                .unwrap()
                .offset()
                .translation
                .vector;
            solid_min = solid_min.inf(&(centre - HALF));
            solid_max = solid_max.sup(&(centre + HALF));
        }

        assert_eq!(vertex_count, 24 * remnant.colliders().len());
        assert!(
            (model_min - solid_min).magnitude() < 1e-4
                && (model_max - solid_max).magnitude() < 1e-4,
            "model spans {model_min:?}..{model_max:?} but the colliders span \
             {solid_min:?}..{solid_max:?}"
        );
        assert!(
            model_max.x - model_min.x > 2.0,
            "the remnant's boxes collapsed"
        );
    }

    /// Two planks still bonded to each other fly as one body, as the bond
    /// says, rather than as a plank each.
    #[test]
    fn a_still_joined_pair_flies_as_one_body() {
        let origin = Point3::new(0.0, 10.0, 0.0);
        let (mut world, entity, body) = row_world(4, origin);
        // Break the middle bond alone: two pairs.
        {
            let mut fractures = world.write_storage::<CompoundFracture>();
            let fracture = fractures.get_mut(entity).unwrap();
            fracture.graph.break_bonds(|bond| bond.anchor.x.abs() < 0.1);
            fracture.split_pending = true;
        }

        split_and_draw(&mut world);

        let all = pieces(&world);
        assert_eq!(all.len(), 2, "the row came apart as {all:?}");
        assert!(all.iter().all(|(_, _, count)| *count == 2), "{all:?}");
        let splits = world.read_resource::<PieceSplits>();
        let split = *splits.iter().next().expect("the split was told");
        assert_eq!(split.from, entity);
        let (piece, piece_body, _) = *all.iter().find(|p| p.0 != entity).unwrap();
        assert_eq!(split.piece, piece);
        assert_ne!(piece_body, body);

        // The piece's share is its own parts, bond and looks.
        let fractures = world.read_storage::<CompoundFracture>();
        let share = fractures.get(piece).expect("the piece can break again");
        assert_eq!(share.graph.parts().len(), 2);
        assert_eq!(share.graph.bonds().len(), 1);
        let looks = world.read_storage::<PartLooks>();
        assert_eq!(looks.get(piece).unwrap().len(), 2);
        assert_eq!(looks.get(entity).unwrap().len(), 2);
        assert_eq!(fractures.get(entity).unwrap().graph.parts().len(), 2);

        // Its bond is held where the two planks meet, in its own frame.
        let physics = world.read_resource::<PhysicsResource>();
        let bond = share.graph.bonds()[0];
        let rigid = physics.world.body(piece_body).unwrap();
        let world_anchor = rigid.position() + rigid.rotation() * bond.anchor.coords;
        let meet = share
            .graph
            .colliders_of(&[bond.a, bond.b])
            .iter()
            .map(|c| {
                let offset = physics
                    .world
                    .collider(*c)
                    .unwrap()
                    .offset()
                    .translation
                    .vector;
                rigid.position() + rigid.rotation() * offset
            })
            .fold(Vector3::zeros(), |sum, p| sum + p.coords)
            * 0.5;
        assert!(
            (world_anchor.coords - meet).norm() < 1e-4,
            "the piece's bond moved: {world_anchor:?} against {meet:?}"
        );
    }

    /// Without ties the heaviest group stays on the compound's body, however
    /// few parts it has; with one, the tied group stays.
    #[test]
    fn the_heaviest_group_stays_unless_another_is_tied() {
        let origin = Point3::new(0.0, 10.0, 0.0);
        let (world, entity, body) = row_world(3, origin);
        let colliders = {
            let physics = world.read_resource::<PhysicsResource>();
            physics.world.body(body).unwrap().colliders().to_vec()
        };
        // Make the last box heavy, then cut it loose: it stays, the pair goes.
        {
            let mut physics = world.write_resource::<PhysicsResource>();
            physics.world.detach_collider(body, colliders[2]);
        }
        let heavy = world
            .write_resource::<PhysicsResource>()
            .world
            .attach_collider(
                body,
                ColliderDesc::box_shape(HALF)
                    .offset_translation(Vector3::new(1.0, 0.0, 0.0))
                    .density(50_000.0),
            )
            .unwrap();
        {
            let mut fractures = world.write_storage::<CompoundFracture>();
            let fracture = fractures.get_mut(entity).unwrap();
            let mut graph = PartGraph::default();
            let a = graph.add_part([colliders[0]]);
            let b = graph.add_part([colliders[1]]);
            graph.add_part([heavy]);
            graph.bond(Bond {
                a,
                b,
                anchor: Point3::new(-0.5, 0.0, 0.0),
                reach: 2.0,
                threshold: 10.0,
                toughness: Some(10.0),
            });
            fracture.graph = graph;
            fracture.split_pending = true;
        }
        FractureSystem.run_now(&world);
        {
            let physics = world.read_resource::<PhysicsResource>();
            assert_eq!(physics.world.body(body).unwrap().colliders(), &[heavy]);
        }

        // Tie the light end of a fresh row: it stays.
        let (mut world, entity, body) = row_world(3, origin);
        let light = {
            let physics = world.read_resource::<PhysicsResource>();
            physics.world.body(body).unwrap().colliders()[0]
        };
        {
            let mut physics = world.write_resource::<PhysicsResource>();
            let weld = physics.world.create_constraint(ConstraintKind::world_fixed(
                body,
                origin + Vector3::new(-1.0, 0.0, 0.0),
                Vector3::new(-1.0, 0.0, 0.0),
                &nalgebra::UnitQuaternion::identity(),
                0.0,
                f32::INFINITY,
            ));
            let mut fractures = world.write_storage::<CompoundFracture>();
            let fracture = fractures.get_mut(entity).unwrap();
            let part = fracture.graph.part_of(light).unwrap();
            fracture.graph.tie(weld, part);
            fracture.graph.break_bonds(|bond| bond.holds(part));
            fracture.split_pending = true;
        }
        split_and_draw(&mut world);
        let physics = world.read_resource::<PhysicsResource>();
        assert_eq!(physics.world.body(body).unwrap().colliders(), &[light]);
        assert!(physics.world.is_held_by_world(body));
        drop(physics);
        assert_eq!(pieces(&world).len(), 2);
    }

    /// Release gives up every tie and bond: each part becomes a piece, the
    /// heaviest keeps the body, and no body is left empty or held.
    #[test]
    fn release_lets_every_part_go_and_leaves_no_body_empty() {
        let origin = Point3::new(0.0, 10.0, 0.0);
        let (mut world, entity, body) = row_world(4, origin);
        {
            let mut physics = world.write_resource::<PhysicsResource>();
            let weld = physics.world.create_constraint(ConstraintKind::world_fixed(
                body,
                origin,
                Vector3::zeros(),
                &nalgebra::UnitQuaternion::identity(),
                0.0,
                f32::INFINITY,
            ));
            let mut fractures = world.write_storage::<CompoundFracture>();
            let fracture = fractures.get_mut(entity).unwrap();
            let first = fracture.graph.parts()[0].id;
            fracture.graph.tie(weld, first);
            fracture.release();
        }

        split_and_draw(&mut world);

        let all = pieces(&world);
        assert_eq!(all.len(), 4, "{all:?}");
        let physics = world.read_resource::<PhysicsResource>();
        for (_, piece_body, count) in &all {
            assert_eq!(*count, 1);
            assert!(!physics.world.is_held_by_world(*piece_body));
        }
        assert!(world.read_storage::<Renderable>().contains(entity));
    }

    /// Two blocks blown apart leave with what the blast gives each alone:
    /// each carries off its share of what the whole was given, and is not
    /// kicked by that again.
    #[test]
    fn a_blasted_compound_is_kicked_once() {
        let origin = Point3::new(0.0, 10.0, 0.0);
        let (mut world, _, body) = row_world(2, origin);
        let at = origin + Vector3::new(0.0, 0.0, -1.0);
        blast_stepped(&mut world, at, 3.0);
        let (thrown, given) = {
            let physics = world.read_resource::<PhysicsResource>();
            let whole = physics.world.body(body).unwrap();
            let shove: Vector3<f32> = physics.world.shoves_on(body).map(|s| s.impulse).sum();
            (whole.linear_velocity(), shove / whole.mass())
        };
        assert!(given.z > 1.0, "the blast barely moved the pair: {given:?}");

        split_and_draw(&mut world);

        let physics = world.read_resource::<PhysicsResource>();
        let all = pieces(&world);
        assert_eq!(all.len(), 2, "the pair did not break apart");
        let blast = PhysicsImpulse::radial(at, 3.0, 5_000.0);
        for (_, piece, _) in all {
            let block = physics.world.body(piece).unwrap();
            let own = physics.world.impulse_on(piece, &blast).unwrap() / block.mass();
            let expected = thrown - given + own;
            let velocity = block.linear_velocity();
            assert!(
                (velocity - expected).norm() < 1e-3 * expected.norm(),
                "a block left at {velocity:?}, not {expected:?}: the pair was thrown at \
                 {thrown:?} and the block alone is given {own:?}"
            );
        }
    }

    /// A piece of a compound that sheds debris, smaller than the budget's
    /// flinder volume, leaves the physics world and flies off as a flinder,
    /// drawn where it broke off and moving as the blast sent it; one larger
    /// stays a body.
    #[test]
    fn a_tiny_piece_flies_off_as_a_flinder() {
        let origin = Point3::new(0.0, 10.0, 0.0);
        let shed = |flinder_volume: f32| {
            let (mut world, entity, _) = row_world(4, origin);
            world
                .write_storage::<CompoundFracture>()
                .get_mut(entity)
                .unwrap()
                .sheds_debris = true;
            world.insert(DebrisBudget {
                flinder_volume,
                ..DebrisBudget::default()
            });
            blast_stepped(&mut world, origin + Vector3::new(-1.5, 0.0, 0.0), 0.9);
            split_and_draw(&mut world);
            world
        };

        let world = shed(2.0);
        let flinders = world.read_storage::<Flinder>();
        let flown: Vec<&Flinder> = flinders.join().collect();
        assert_eq!(flown.len(), 1, "the end block did not fly off");
        let flinder = flown[0];
        assert!(
            (flinder.flight.position - (origin + Vector3::new(-1.5, 0.0, 0.0))).norm() < 0.05,
            "it flies from {:?}",
            flinder.flight.position
        );
        assert!(
            flinder.flight.velocity.norm() > 1.0,
            "the blast did not send it"
        );
        let models = world.read_storage::<ModelInstance>();
        let bodies = world.read_storage::<RigidBodyComponent>();
        for (entity, _) in (&world.entities(), &flinders).join() {
            assert!(models.contains(entity), "it is not drawn");
            assert!(!bodies.contains(entity), "it kept a body");
        }
        assert_eq!(pieces(&world).len(), 1, "a body was left for it");

        let world = shed(DebrisBudget::default().flinder_volume);
        assert_eq!(world.read_storage::<Flinder>().join().count(), 0);
        assert_eq!(pieces(&world).len(), 2, "a block-sized piece is a body");
    }

    /// A group struck off its centre spins: its kick lands at each part's
    /// own centre of mass, not at the body's.
    #[test]
    fn a_kick_off_a_pieces_centre_spins_it() {
        let origin = Point3::new(0.0, 10.0, 0.0);
        let (mut world, entity, _) = row_world(3, origin);
        {
            let mut fractures = world.write_storage::<CompoundFracture>();
            let fracture = fractures.get_mut(entity).unwrap();
            // The first two stay bonded and come away; only the end one is
            // pushed.
            let parts: Vec<PartId> = fracture.graph.parts().iter().map(|p| p.id).collect();
            fracture
                .graph
                .break_bonds(|bond| bond.holds(parts[1]) && bond.holds(parts[2]));
            fracture.split_pending = true;
            // Make the pair the lighter group by giving the kept one more.
            fracture
                .kicks
                .insert(parts[0], Vector3::new(0.0, 100.0, 0.0));
        }
        // Weigh the end box down so the pair is the piece that leaves.
        let pair_body = {
            FractureSystem.run_now(&world);
            world.maintain();
            let physics = world.read_resource::<PhysicsResource>();
            let all = pieces(&world);
            let (_, pair, _) = *all.iter().find(|p| p.2 == 2).expect("a pair split off");
            let spin = physics.world.body(pair).unwrap().angular_velocity();
            assert!(
                spin.norm() > 1e-3,
                "a kick at one end did not turn the pair"
            );
            pair
        };
        let _ = pair_body;
    }

    /// [`row_world`] on a static body, welded to the world by the parts `tied`
    /// numbers, with the bond after part `cut` gone.
    fn held_row(
        count: usize,
        origin: Point3<f32>,
        tied: &[usize],
        cut: usize,
    ) -> (World, specs::Entity, RigidBodyHandle) {
        let (world, entity, body) = row_world(count, origin);
        {
            let mut physics = world.write_resource::<PhysicsResource>();
            physics.world.set_body_type(body, BodyType::Static);
            let mut fractures = world.write_storage::<CompoundFracture>();
            let fracture = fractures.get_mut(entity).unwrap();
            let parts: Vec<PartId> = fracture.graph.parts().iter().map(|p| p.id).collect();
            for &part in tied {
                let local = Vector3::new(part as f32 - (count as f32 - 1.0) * 0.5, 0.0, 0.0);
                let weld = physics.world.create_constraint(ConstraintKind::world_fixed(
                    body,
                    origin + local,
                    local,
                    &nalgebra::UnitQuaternion::identity(),
                    0.0,
                    f32::INFINITY,
                ));
                fracture.graph.tie(weld, parts[part]);
            }
            let (a, b) = (parts[cut], parts[cut + 1]);
            fracture
                .graph
                .break_bonds(|bond| bond.holds(a) && bond.holds(b));
            fracture.split_pending = true;
        }
        (world, entity, body)
    }

    /// Where `entity`'s bonds are in the world, along x.
    fn bonds_at(world: &World, entity: specs::Entity) -> Vec<f32> {
        let physics = world.read_resource::<PhysicsResource>();
        let body = world
            .read_storage::<RigidBodyComponent>()
            .get(entity)
            .unwrap()
            .0;
        let at = physics.world.body(body).unwrap().position();
        let fractures = world.read_storage::<CompoundFracture>();
        let bonds = fractures.get(entity).unwrap().graph.bonds();
        bonds.iter().map(|bond| at.x + bond.anchor.x).collect()
    }

    fn assert_near(found: &[f32], expected: &[f32]) {
        assert_eq!(found.len(), expected.len(), "{found:?}");
        for (a, b) in found.iter().zip(expected) {
            assert!((a - b).abs() < 1e-4, "{found:?}, not {expected:?}");
        }
    }

    #[test]
    fn of_a_static_compound_what_keeps_a_tie_stays_static_and_what_keeps_none_moves() {
        let origin = Point3::new(10.0, 5.0, 0.0);
        for (tied, piece_is_static) in [(&[0, 4][..], true), (&[0][..], false)] {
            let (mut world, entity, body) = held_row(5, origin, tied, 2);
            split_and_draw(&mut world);

            let found = pieces(&world);
            assert_eq!(found.len(), 2);
            let (piece, piece_body, count) = *found.iter().find(|p| p.0 != entity).unwrap();
            assert_eq!(count, 2);
            let physics = world.read_resource::<PhysicsResource>();
            let kept = physics.world.body(body).unwrap();
            assert!(kept.is_static(), "the tied end stays held");
            assert_eq!(kept.position(), origin);
            let piece_body = physics.world.body(piece_body).unwrap();
            assert_eq!(piece_body.is_static(), piece_is_static);
            assert_eq!(piece_body.linear_velocity(), Vector3::zeros());
            drop(physics);
            assert_near(&bonds_at(&world, entity), &[8.5, 9.5]);
            assert_near(&bonds_at(&world, piece), &[11.5]);
        }
    }

    /// Nothing ties either half: the one that keeps the body is let go as the
    /// other is, about a new origin its bonds and its looks follow.
    #[test]
    fn a_static_compound_with_no_tie_left_is_let_go_and_what_it_keeps_follows() {
        let origin = Point3::new(10.0, 5.0, 0.0);
        let (mut world, entity, body) = held_row(5, origin, &[], 2);
        split_and_draw(&mut world);
        let at = {
            let physics = world.read_resource::<PhysicsResource>();
            let kept = physics.world.body(body).unwrap();
            assert!(kept.is_dynamic());
            kept.position()
        };
        assert!((at - Point3::new(9.0, 5.0, 0.0)).norm() < 1e-4, "{at}");
        assert_near(&bonds_at(&world, entity), &[8.5, 9.5]);
        assert_near(&[drawn_from(&world, entity)], &[7.5]);
    }

    /// Where the model of `entity` begins in the world, along x, its body being
    /// where it is.
    fn drawn_from(world: &World, entity: specs::Entity) -> f32 {
        let models = world.read_storage::<ModelInstance>();
        let model = &models.get(entity).expect("it is drawn").model;
        let corners = model
            .parts()
            .iter()
            .flat_map(|part| &part.primitives)
            .flat_map(|mesh| mesh.vertices.iter().map(|v| v.pos.x));
        let body = world
            .read_storage::<RigidBodyComponent>()
            .get(entity)
            .unwrap()
            .0;
        let physics = world.read_resource::<PhysicsResource>();
        let at = physics.world.body(body).unwrap().position().x;
        at + corners.fold(f32::INFINITY, f32::min)
    }

    /// The static body had lost an end before, so its origin was off its
    /// centre of mass.
    #[test]
    fn a_compound_let_go_whole_keeps_its_bonds_and_looks_where_they_were() {
        let origin = Point3::new(10.0, 5.0, 0.0);
        let (mut world, entity, body) = held_row(5, origin, &[0], 2);
        split_and_draw(&mut world);
        {
            let mut physics = world.write_resource::<PhysicsResource>();
            let mut fractures = world.write_storage::<CompoundFracture>();
            let mut looks = world.write_storage::<PartLooks>();
            let_go(
                &mut physics.world,
                body,
                fractures.get_mut(entity),
                looks.get_mut(entity),
            );
            let moved = physics.world.body(body).unwrap().position();
            assert!((moved.x - 9.0).abs() < 1e-4, "re-centred, to {moved}");
        }
        PartDrawSystem.run_now(&world);
        assert_near(&bonds_at(&world, entity), &[8.5, 9.5]);
        assert_near(&[drawn_from(&world, entity)], &[7.5]);
    }

    /// A row dropped on its side comes apart where it lands, and one that
    /// takes a thousand times the blow it was built to does not.
    #[test]
    fn a_toughened_compound_lands_whole() {
        let pieces = |toughened: f32| {
            let (mut world, entity, body) = row_world(3, Point3::new(0.0, 3.0, 0.0));
            world
                .write_resource::<PhysicsResource>()
                .world
                .wake_body(body);
            world
                .write_storage::<CompoundFracture>()
                .get_mut(entity)
                .unwrap()
                .toughened = toughened;
            let mut stepper = SequentialStepper::new(FRAME_DT, 4);
            for _ in 0..90 {
                {
                    let mut physics = world.write_resource::<PhysicsResource>();
                    stepper.step(
                        &mut physics.world,
                        FRAME_DT,
                        &FlatQuadGeometry::new(50.0),
                        &[],
                        &[],
                        &mut DebugLines::default(),
                    );
                }
                FractureSystem.run_now(&world);
                world.maintain();
            }
            let count = world.read_storage::<RigidBodyComponent>().join().count();
            count
        };
        assert!(pieces(1.0) > 1, "the landing is too soft to tell");
        assert_eq!(pieces(1000.0), 1);
    }

    /// A struck collider may be a triangle surface, which has no volume of
    /// its own: the debris budget ranks its piece by the solid beside it.
    #[test]
    fn a_piece_colliding_as_a_triangle_surface_is_as_big_as_its_solid() {
        let triangle = [
            Point3::origin(),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 0.0, 1.0),
        ];
        let skin = TriangleSurface::new(&triangle, &[[0, 1, 2]], SurfaceId::UNSPECIFIED);
        let mut world = PhysicsWorld::new(PhysicsConfig::default());
        let body = world.create_body(RigidBodyDesc::static_body());
        let surface = world
            .attach_collider(
                body,
                ColliderDesc::surface(Arc::new(skin), Arc::new(cube_hull(HALF)), 900.0),
            )
            .expect("collider attaches to a live body");
        let physics = PhysicsResource::new(world, Box::new(SequentialStepper::new(FRAME_DT, 4)));
        let volume = piece_volume(&physics, &[surface]);
        assert!((volume - 1.0).abs() < 1e-5, "{volume}");
    }
}
