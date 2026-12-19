//! A convex body meeting a static body whose collider is a triangle surface.
//!
//! The same triangles served as terrain are the reference: the pair is met
//! through the routines terrain's patches go to, so a body should come to
//! rest on the surface where it comes to rest on the terrain.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};

use crate::collision::convex_hull::{cube_hull, dodecahedron_hull};
use crate::collision::{MeshPatch, SurfaceId, TriangleSurface, AABB};
use crate::debug::DebugLines;
use crate::physics::bench_harness::geometry::{EmptyGeometry, FlatQuadGeometry};
use crate::physics::{
    ColliderDesc, ColliderHandle, PhysicsConfig, PhysicsWorld, RigidBodyDesc, RigidBodyHandle,
    SequentialStepper, StaticGeometry, Stepper,
};

const FRAME_DT: f32 = 1.0 / 60.0;

/// The contact margin: how far the engine leaves a body resting off what
/// holds it up, or lets it sink in.
const ENGINE_FLOOR: f32 = 0.02;

/// Vertices and outward-wound index triples.
struct Mesh {
    vertices: Vec<Point3<f32>>,
    indices: Vec<[u32; 3]>,
}

impl Mesh {
    /// A globe of `rings` × `segments` quads about the origin, wound
    /// outward, its radius along each direction `radius_at` that direction.
    fn globe(rings: u32, segments: u32, radius_at: impl Fn(Vector3<f32>) -> f32) -> Self {
        Self::globe_band(rings, segments, 0.0, std::f32::consts::PI, true, radius_at)
    }

    /// The band of a globe between polar angles `from` and `to` (0 at the
    /// top), wound outward, or inward when `outward` is false.
    fn globe_band(
        rings: u32,
        segments: u32,
        from: f32,
        to: f32,
        outward: bool,
        radius_at: impl Fn(Vector3<f32>) -> f32,
    ) -> Self {
        let mut vertices = Vec::new();
        for i in 0..=rings {
            let theta = from + (to - from) * i as f32 / rings as f32;
            for j in 0..=segments {
                let phi = std::f32::consts::TAU * j as f32 / segments as f32;
                let direction = Vector3::new(
                    theta.sin() * phi.cos(),
                    theta.cos(),
                    theta.sin() * phi.sin(),
                );
                vertices.push(Point3::from(direction * radius_at(direction)));
            }
        }
        let at = |i: u32, j: u32| i * (segments + 1) + j;
        let mut indices = Vec::new();
        for i in 0..rings {
            for j in 0..segments {
                let (a, b) = (at(i, j), at(i + 1, j));
                let (c, d) = (at(i + 1, j + 1), at(i, j + 1));
                if outward {
                    indices.extend([[a, d, c], [a, c, b]]);
                } else {
                    indices.extend([[a, b, c], [a, c, d]]);
                }
            }
        }
        Self { vertices, indices }
    }

    /// A bowl: the lower half of a sphere of `radius`, wound inward, its
    /// bottom at the origin.
    fn bowl(radius: f32) -> Self {
        let mut bowl = Self::globe_band(
            24,
            48,
            std::f32::consts::FRAC_PI_2,
            std::f32::consts::PI,
            false,
            |_| radius,
        );
        for v in &mut bowl.vertices {
            v.y += radius;
        }
        bowl
    }

    /// A flat square sheet `half` either side of the origin at y = 0, of
    /// `cells` × `cells` squares cut in two along a diagonal, facing up.
    fn sheet(half: f32, cells: u32) -> Self {
        let step = 2.0 * half / cells as f32;
        let mut vertices = Vec::new();
        for k in 0..=cells {
            for i in 0..=cells {
                vertices.push(Point3::new(
                    -half + step * i as f32,
                    0.0,
                    -half + step * k as f32,
                ));
            }
        }
        let at = |i: u32, k: u32| k * (cells + 1) + i;
        let mut indices = Vec::new();
        for k in 0..cells {
            for i in 0..cells {
                let (a, b) = (at(i, k), at(i + 1, k));
                let (c, d) = (at(i + 1, k + 1), at(i, k + 1));
                indices.extend([[a, c, b], [a, d, c]]);
            }
        }
        Self { vertices, indices }
    }

    fn surface(&self) -> TriangleSurface {
        TriangleSurface::new(&self.vertices, &self.indices, SurfaceId::UNSPECIFIED)
    }
}

/// A flattened, bumpy, closed blob: 4 m across and 1 m high either side of
/// its middle, with 3 cm bumps and a hollow 30 cm deep on top, its middle
/// flat.
fn bumpy_blob() -> Mesh {
    Mesh::globe(48, 96, |d| {
        let flat = Vector3::new(d.x / 4.0, d.y, d.z / 4.0).norm().recip();
        let out = flat * (d.x * d.x + d.z * d.z).sqrt();
        let hollow = 0.3 * d.y.max(0.0) * (-out * out / 2.0).exp();
        flat * (1.0 + 0.03 * (5.0 * d.x).sin() * (5.0 * d.z).sin()) - hollow
    })
}

/// Where the surface's body stands: off the origin and turned, so the
/// pose's carrying of its triangles into the world is in every test.
fn placed() -> Isometry3<f32> {
    Isometry3::from_parts(
        Translation3::new(5.0, 0.5, -3.0),
        UnitQuaternion::from_euler_angles(0.0, 0.7, 0.0),
    )
}

/// The same triangles served as terrain: the reference. Terrain with no
/// material of its own leaves a collider its own, which the surface's matches
/// (friction 0.6, the default restitution) so the two meet bodies alike.
struct AsTerrain {
    surface: TriangleSurface,
    pose: Isometry3<f32>,
}

impl StaticGeometry for AsTerrain {
    fn query_region(&self, aabb: &AABB) -> MeshPatch {
        self.surface.patch(aabb, &self.pose)
    }
}

/// Two terrains served as one.
struct Together(Box<dyn StaticGeometry>, Box<dyn StaticGeometry>);

impl StaticGeometry for Together {
    fn query_region(&self, aabb: &AABB) -> MeshPatch {
        let mut patch = self.0.query_region(aabb);
        let base = patch.triangles.len() as u32;
        patch.triangles.extend(
            self.1
                .query_region(aabb)
                .triangles
                .into_iter()
                .map(|mut t| {
                    t.neighbors = t.neighbors.map(|n| n.map(|n| n + base));
                    t
                }),
        );
        patch
    }
}

/// How the triangles are met: as a static body's surface, or as terrain.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Served {
    Body,
    Terrain,
}

/// A world with a mesh served one way or the other, over `ground`.
struct Scene {
    world: PhysicsWorld,
    stepper: SequentialStepper,
    terrain: Box<dyn StaticGeometry>,
    debug: DebugLines,
    /// The static body carrying the surface, when it is served as one.
    holder: Option<(RigidBodyHandle, ColliderHandle)>,
}

impl Scene {
    fn new(
        mesh: &Mesh,
        pose: Isometry3<f32>,
        served: Served,
        ground: Option<FlatQuadGeometry>,
        configure: impl FnOnce(&mut PhysicsConfig),
    ) -> Self {
        let mut config = PhysicsConfig::default();
        configure(&mut config);
        let mut world = PhysicsWorld::new(config);
        let (terrain, holder): (Box<dyn StaticGeometry>, _) = match served {
            Served::Body => {
                let surface = mesh.surface();
                let bounds = *surface.bounds();
                // A sheet has no thickness; its hull is given some.
                let half = bounds.half_extents().map(|h| h.max(0.1));
                let hull = cube_hull(half).translated(bounds.center().coords);
                let body = world.create_body(
                    RigidBodyDesc::static_body()
                        .position(Point3::from(pose.translation.vector))
                        .rotation(pose.rotation),
                );
                let collider = world
                    .attach_collider(
                        body,
                        ColliderDesc::surface(Arc::new(surface), Arc::new(hull), 2500.0)
                            .friction(0.6),
                    )
                    .expect("the holder exists");
                let terrain: Box<dyn StaticGeometry> = match ground {
                    Some(ground) => Box::new(ground),
                    None => Box::new(EmptyGeometry),
                };
                (terrain, Some((body, collider)))
            }
            Served::Terrain => {
                let mesh = AsTerrain {
                    surface: mesh.surface(),
                    pose,
                };
                let terrain: Box<dyn StaticGeometry> = match ground {
                    Some(ground) => Box::new(Together(Box::new(ground), Box::new(mesh))),
                    None => Box::new(mesh),
                };
                (terrain, None)
            }
        };
        Self {
            world,
            stepper: SequentialStepper::new(1.0 / 240.0, 12),
            terrain,
            debug: DebugLines::default(),
            holder,
        }
    }

    fn drop(&mut self, collider: ColliderDesc, at: Point3<f32>) -> RigidBodyHandle {
        let body = self.world.create_body(
            RigidBodyDesc::dynamic()
                .position(at)
                .rotation(UnitQuaternion::from_euler_angles(0.05, 0.3, -0.04)),
        );
        self.world.attach_collider(body, collider.friction(0.6));
        self.world.wake_body(body);
        body
    }

    fn step(&mut self) {
        self.stepper.step(
            &mut self.world,
            FRAME_DT,
            self.terrain.as_ref(),
            &[],
            &[],
            &mut self.debug,
        );
    }

    /// This frame's deepest contact on `body`, and whether it has one from
    /// terrain and one from another body.
    fn contacts_on(&self, body: RigidBodyHandle) -> (f32, bool, bool) {
        self.world
            .contact_events()
            .iter()
            .filter(|c| c.body_b == body || c.body_a == Some(body))
            .fold((0.0f32, false, false), |(deepest, terrain, other), c| {
                (
                    deepest.max(c.depth),
                    terrain || c.body_a.is_none(),
                    other || c.body_a.is_some(),
                )
            })
    }
}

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
