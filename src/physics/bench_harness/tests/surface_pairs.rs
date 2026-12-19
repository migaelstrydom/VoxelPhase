//! A convex body meeting a static body whose collider is a triangle surface.
//!
//! The same triangles served as terrain are the reference: the pair is met
//! through the routines terrain's patches go to, so a body should come to
//! rest on the surface where it comes to rest on the terrain.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Vector3};

use super::super::triangle_twin::{bumpy_blob, placed, Mesh};
use super::surface_scene::{Scene, Served, FRAME_DT};
use crate::collision::convex_hull::dodecahedron_hull;
use crate::physics::bench_harness::geometry::FlatQuadGeometry;
use crate::physics::{ColliderDesc, RigidBodyDesc, RigidBodyHandle};

/// The contact margin: how far the engine leaves a body resting off what
/// holds it up, or lets it sink in.
const ENGINE_FLOOR: f32 = 0.02;

/// How a dropped body came to rest.
#[derive(Debug)]
struct Rest {
    /// Where it was when it fell asleep, or at the end.
    position: Point3<f32>,
    /// When it fell asleep, s.
    asleep_at: Option<f32>,
    /// The deepest any of its contacts went over its last awake second, m.
    deepest: f32,
    /// Whether, on its last awake frame, it touched terrain and a body.
    touching: (bool, bool),
}

fn settle(scene: &mut Scene, body: RigidBodyHandle, seconds: f32) -> Rest {
    let frames = (seconds / FRAME_DT) as usize;
    let mut depths = std::collections::VecDeque::new();
    let mut touching = (false, false);
    let mut asleep_at = None;
    for frame in 0..frames {
        scene.step();
        if scene.world.is_sleeping(body) {
            asleep_at = Some(frame as f32 * FRAME_DT);
            break;
        }
        let (deepest, terrain, other) = scene.contacts_on(body);
        depths.push_back(deepest);
        if depths.len() > 60 {
            depths.pop_front();
        }
        touching = (terrain, other);
    }
    Rest {
        position: scene.world.body(body).expect("the body").position(),
        asleep_at,
        deepest: depths.iter().copied().fold(0.0, f32::max),
        touching,
    }
}

/// A dropped body of each convex shape, and its name.
fn shapes() -> [(&'static str, ColliderDesc); 4] {
    [
        ("sphere", ColliderDesc::sphere(0.25)),
        ("box", ColliderDesc::box_shape(Vector3::new(0.3, 0.2, 0.25))),
        ("capsule", ColliderDesc::capsule(0.25, 0.15)),
        (
            "hull",
            ColliderDesc::convex_hull(Arc::new(dodecahedron_hull(0.25))),
        ),
    ]
}

/// Each shape dropped at `at` (in the mesh's frame) onto `mesh` served both
/// ways: it falls asleep on the surface within the engine floor of where it
/// falls asleep on the same triangles as terrain.
fn rests_as_on_terrain(mesh: &Mesh, at: Point3<f32>) {
    let pose = placed();
    for (name, collider) in shapes() {
        let rests = [Served::Body, Served::Terrain].map(|served| {
            let mut scene = Scene::new(mesh, pose, served, None, |_| {});
            let body = scene.drop(collider.clone(), pose * at);
            settle(&mut scene, body, 8.0)
        });
        let [on_body, on_terrain] = &rests;
        eprintln!("{name}: body {on_body:?}\n{name}: terrain {on_terrain:?}");
        for rest in &rests {
            assert!(
                rest.asleep_at.is_some(),
                "{name} never fell asleep: {rest:?}"
            );
            assert!(
                rest.deepest <= ENGINE_FLOOR,
                "{name} sank {} m in: {rest:?}",
                rest.deepest
            );
        }
        assert!(on_body.touching.1, "{name} rests on the surface's body");
        let apart = (on_body.position - on_terrain.position).norm();
        assert!(
            apart <= ENGINE_FLOOR,
            "{name} rests {apart} m from where it rests on the same triangles as terrain"
        );
    }
}

#[test]
fn convex_shapes_rest_in_a_bowl_as_on_the_same_triangles_as_terrain() {
    rests_as_on_terrain(&Mesh::bowl(2.0), Point3::new(0.0, 1.0, 0.0));
}

#[test]
fn convex_shapes_rest_on_a_bumpy_closed_surface_as_on_the_same_triangles_as_terrain() {
    rests_as_on_terrain(&bumpy_blob(), Point3::new(0.0, 1.4, 0.0));
}

/// A box slid across a sheet of 24 × 24 cells, every edge it crosses a seam
/// between coplanar triangles: no seam lifts or tips it, it slides within a
/// few centimetres of how it slides on a sheet of one cell, and exactly as on
/// the seamed sheet as terrain.
///
/// It is not held to the one cell's heading: the contacts the seam filter
/// makes on a seamed sheet yaw a sliding box a little, terrain's as much.
#[test]
fn a_box_slides_across_seams_without_catching() {
    let slides = [(24, Served::Body), (1, Served::Body), (24, Served::Terrain)]
        .map(|(cells, served)| slide_a_box(&Mesh::sheet(6.0, cells), served));
    eprintln!("slides: {slides:?}");
    let [seamed, whole, on_terrain] = slides;
    assert!(
        seamed.rise < 0.05,
        "the box was thrown up {} m/s by a seam",
        seamed.rise
    );
    assert!(
        seamed.tip < 0.05,
        "the box was tipped at {} rad/s by a seam",
        seamed.tip
    );
    assert!(
        (seamed.travel - whole.travel).norm() < 0.03,
        "it slid {:?} across seams, {:?} with none",
        seamed.travel,
        whole.travel
    );
    assert!(
        (seamed.travel - on_terrain.travel).norm() < 0.001,
        "it slid {:?} on the surface, {:?} on terrain",
        seamed.travel,
        on_terrain.travel
    );
}

/// How a box slid.
#[derive(Debug)]
struct Slide {
    /// How far it went, m.
    travel: Vector3<f32>,
    /// The fastest it moved up or down, m/s.
    rise: f32,
    /// The fastest it turned about a level axis, rad/s.
    tip: f32,
    /// The fastest it turned about the upright, rad/s.
    yaw: f32,
}

/// A box set sliding across `sheet` for three seconds.
fn slide_a_box(sheet: &Mesh, served: Served) -> Slide {
    let start = Point3::new(-4.0, 0.7, -1.5);
    let pose = Isometry3::translation(0.0, 0.5, 0.0);
    let mut scene = Scene::new(sheet, pose, served, None, |_| {});
    let body = scene
        .world
        .create_body(RigidBodyDesc::dynamic().position(start));
    scene.world.attach_collider(
        body,
        ColliderDesc::box_shape(Vector3::new(0.3, 0.2, 0.3)).friction(0.6),
    );
    scene.world.wake_body(body);
    scene
        .world
        .set_body_velocity(body, Vector3::new(5.0, 0.0, 2.0), Vector3::zeros());
    let mut slide = Slide {
        travel: Vector3::zeros(),
        rise: 0.0,
        tip: 0.0,
        yaw: 0.0,
    };
    for _ in 0..(3.0 / FRAME_DT) as usize {
        scene.step();
        let b = scene.world.body(body).expect("the box");
        let spin = b.angular_velocity();
        slide.rise = slide.rise.max(b.linear_velocity().y.abs());
        slide.tip = slide.tip.max(spin.x.hypot(spin.z));
        slide.yaw = slide.yaw.max(spin.y.abs());
    }
    slide.travel = scene.world.body(body).expect("the box").position() - start;
    slide
}

/// A plank dropped where a ball pokes up through flat ground leans on both
/// and comes to rest, its contacts from terrain and from the ball's body.
#[test]
fn a_plank_leans_from_a_surface_onto_the_terrain_it_passes_through() {
    let ball = Mesh::globe(32, 64, |_| 1.5);
    let pose = Isometry3::translation(0.0, -0.6, 0.0);
    let mut scene = Scene::new(
        &ball,
        pose,
        Served::Body,
        Some(FlatQuadGeometry::new(20.0)),
        |_| {},
    );
    let plank = scene.drop(
        ColliderDesc::box_shape(Vector3::new(0.8, 0.05, 0.2)).friction(0.9),
        Point3::new(1.5, 1.2, 0.0),
    );
    let rest = settle(&mut scene, plank, 8.0);
    eprintln!("plank: {rest:?}");
    assert!(
        rest.asleep_at.is_some(),
        "the plank never came to rest: {rest:?}"
    );
    assert_eq!(
        rest.touching,
        (true, true),
        "it rests on the ground and on the ball"
    );
    assert!(rest.deepest <= ENGINE_FLOOR, "it sank in: {rest:?}");
}

/// A ball dropped into the bowl strikes it: the hit names the bowl's body
/// and its surface collider, at the speed it fell at.
#[test]
fn a_blow_on_a_surface_is_a_hit_on_its_body() {
    let mut scene = Scene::new(&Mesh::bowl(2.0), placed(), Served::Body, None, |_| {});
    let (holder, surface) = scene.holder.expect("served as a body");
    let fall = 2.0;
    let ball = scene.drop(
        ColliderDesc::sphere(0.25).restitution(0.0),
        placed() * Point3::new(0.0, 0.25 + fall, 0.0),
    );
    let hit = (0..120)
        .find_map(|_| {
            scene.step();
            scene.world.hits_on(ball).next().copied()
        })
        .expect("the ball strikes the bowl");
    let (side, collider) = if hit.body_b == holder {
        (Some(hit.body_b), hit.collider_b)
    } else {
        (hit.body_a, hit.collider_a)
    };
    assert_eq!(side, Some(holder), "the hit names the bowl's body: {hit:?}");
    assert_eq!(collider, Some(surface), "and its surface: {hit:?}");
    let arrival = (2.0 * 9.81 * fall).sqrt();
    assert!(
        (hit.approach - arrival).abs() < 0.1 * arrival,
        "it closed at {} m/s, falling {fall} m gives {arrival}",
        hit.approach
    );
}

/// A box held awake in the bowl keeps its contacts from frame to frame: they
/// match the cache's and warm-start, as they do on terrain.
#[test]
fn contacts_with_a_surface_warm_start_from_frame_to_frame() {
    for served in [Served::Body, Served::Terrain] {
        let mut scene = Scene::new(&Mesh::bowl(2.0), placed(), served, None, |config| {
            config.sleep.enabled = false
        });
        let body = scene.drop(
            ColliderDesc::box_shape(Vector3::new(0.3, 0.2, 0.25)),
            placed() * Point3::new(0.0, 0.5, 0.0),
        );
        for _ in 0..(3.0 / FRAME_DT) as usize {
            scene.step();
        }
        let (mut churn, mut matches) = (0, 0);
        for _ in 0..30 {
            scene.step();
            let stats = scene.world.manifold_frame_stats();
            churn += stats.point_adds + stats.point_replacements + stats.point_pruned;
            matches += stats.point_matches;
        }
        let (_, _, on_body) = scene.contacts_on(body);
        eprintln!("{served:?}: churn {churn} matches {matches}");
        assert_eq!(on_body, served == Served::Body);
        assert!(matches >= 30 * 3, "{served:?}: {matches} contacts matched");
        assert_eq!(churn, 0, "{served:?}: contacts came and went");
    }
}
