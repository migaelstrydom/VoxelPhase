//! Stains laid on real terrain: every kind, impacts at several angles and
//! speeds, a trail, a stain drying and one washing away.
//!
//! ```bash
//! cargo run --profile quick --bin visual_bench -- stains --out /tmp/stains.png --columns 3
//! ```
//!
//! The plot is a lawn at the voxel size levels ship with, and a crater cut
//! through its turf, so stains lie on grass, on dirt and down a slope.

use nalgebra::{Point3, Unit, Vector3};

use crate::core::error::EngineResult;
use crate::level::{Extent, MaterialLayer, Terrain, VoxelMaterialId};
use crate::rendering::colour::Colour;
use crate::rendering::vertex::Vertex;
use crate::rendering::visual_bench::scene::{
    SceneCamera, SceneContext, SceneEnvironment, SceneMesh, SceneShot, VisualScene,
};
use crate::stains::{StainKind, Stains, Stroke};
use crate::terrain::{generate_terrain, surface, BlastConfig, ChunkGrid, Segment, SegmentFrame};

const SUN_ELEVATION: f32 = 40.0;
const SUN_AZIMUTH: f32 = -150.0;

pub struct StainsScene;

impl VisualScene for StainsScene {
    fn name(&self) -> &str {
        "stains"
    }

    fn description(&self) -> &str {
        "Stains on terrain: kinds, impacts, a trail, drying, washing. Use --columns 3."
    }

    fn shots(&self, ctx: &SceneContext) -> EngineResult<Vec<SceneShot>> {
        let plot = plot();
        let texture = surface::create_surface_texture(ctx.textures)?;
        let ground = Ground(&plot);

        let shot = |label: &str, (eye, target): (Point3<f32>, Point3<f32>), stains: Stains| {
            let mut shot = SceneShot::new(label, SceneCamera::looking_at(eye, target))
                .with_environment(environment())
                .with_mesh(
                    SceneMesh::new(plot.0.clone(), plot.1.clone())
                        .with_surface(surface::surface_params())
                        .with_texture(texture.clone()),
                );
            shot.stains = stains;
            shot
        };
        let lawn = |x: f32, z: f32| ground.at(ORIGIN.x + x, ORIGIN.z + z);
        let view = |x: f32, z: f32, height: f32, back: f32| {
            let (target, _) = lawn(x, z);
            (target + Vector3::new(0.0, height, -back), target)
        };
        let add = |stains: &mut Stains, stroke: Stroke| {
            stains.add(stroke);
        };

        // Every kind, burst from the same drop.
        let mut kinds = Stains::default();
        for (i, kind) in StainKind::ALL.into_iter().enumerate() {
            let (at, n) = lawn(-12.0 + 3.0 * i as f32, -8.0);
            add(
                &mut kinds,
                burst(at, n, Vector3::new(0.0, -9.0, 0.0), kind, i as f32 * 0.37),
            );
        }

        // One cherry dropped faster and faster, and thrown in slanting.
        let mut impacts = Stains::default();
        let throws = [
            Vector3::new(0.0, -4.0, 0.0),
            Vector3::new(0.0, -14.0, 0.0),
            Vector3::new(6.0, -6.0, 0.0),
            Vector3::new(12.0, -3.0, 0.0),
        ];
        for (i, velocity) in throws.into_iter().enumerate() {
            let (at, n) = lawn(-14.0 + 4.0 * i as f32, 0.0);
            add(
                &mut impacts,
                burst(at, n, velocity, StainKind::Cherry, 0.11 + i as f32 * 0.29),
            );
        }

        // A split cherry rolled in a curve, leaking less as it went.
        let mut trail = Stains::default();
        let steps = 18;
        let path = |t: f32| lawn(-14.0 + 10.0 * t, 8.0 + 1.5 * (t * 3.0).sin());
        for i in 0..steps {
            let (t0, t1) = (i as f32 / steps as f32, (i + 1) as f32 / steps as f32);
            let (a, n) = path(t0);
            let (b, _) = path(t1);
            let mut stroke = Stroke::dab(
                a,
                n,
                0.16 * (1.0 - 0.7 * t0),
                StainKind::Cherry,
                0.5 + i as f32 * 0.13,
            );
            stroke.end = b;
            stroke.end_radius = 0.16 * (1.0 - 0.7 * t1);
            stroke.strength = 1.0 - 0.5 * t0;
            add(&mut trail, stroke);
        }

        // Splats in the crater: on its dirt floor and down its wall.
        let mut crater = Stains::default();
        let (floor, n) = lawn(CRATER.x, CRATER.z);
        add(
            &mut crater,
            burst(
                floor,
                n,
                Vector3::new(0.0, -8.0, 0.0),
                StainKind::Cherry,
                0.7,
            ),
        );
        let (wall, n) = lawn(CRATER.x + 2.4, CRATER.z + 0.5);
        add(
            &mut crater,
            burst(
                wall,
                n,
                Vector3::new(3.0, -7.0, 0.0),
                StainKind::Blackberry,
                0.2,
            ),
        );
        let (lip, n) = lawn(CRATER.x - 1.5, CRATER.z - 3.2);
        add(
            &mut crater,
            burst(lip, n, Vector3::new(0.0, -6.0, 3.0), StainKind::Peach, 0.4),
        );

        // The same burst wet, half a minute later, and dry.
        let mut drying = Stains::default();
        for (i, age) in [0.0, 30.0, 300.0].into_iter().enumerate() {
            let (at, n) = lawn(-12.0 + 3.5 * i as f32, 16.0);
            let mut stroke = burst(at, n, Vector3::new(0.0, -9.0, 0.0), StainKind::Cherry, 0.3);
            stroke.age = age;
            stroke.drying = age;
            add(&mut drying, stroke);
        }

        // The same burst, washed part away and nearly gone.
        let mut washing = Stains::default();
        for (i, strength) in [1.0, 0.55, 0.2].into_iter().enumerate() {
            let (at, n) = lawn(2.0 + 3.5 * i as f32, 16.0);
            let mut stroke = burst(at, n, Vector3::new(0.0, -9.0, 0.0), StainKind::Cherry, 0.3);
            stroke.strength = strength;
            add(&mut washing, stroke);
        }

        let mut close = Stains::default();
        let (at, n) = lawn(10.0, -8.0);
        add(
            &mut close,
            burst(at, n, Vector3::new(3.0, -9.0, 0.0), StainKind::Cherry, 0.0),
        );

        let wide = |x: f32, z: f32| view(x, z, 7.0, 6.0);
        Ok(vec![
            shot("kinds", wide(-9.0, -8.0), kinds),
            shot("impacts", view(-8.0, 0.0, 12.0, 9.0), impacts),
            shot("trail", wide(-9.0, 8.5), trail),
            shot("crater", view(CRATER.x, CRATER.z, 8.0, 6.0), crater),
            shot("drying 0 / 30 / 300 s", wide(-8.5, 16.0), drying),
            shot("washed 1 / 0.55 / 0.2", wide(5.5, 16.0), washing),
            shot("close", view(10.0, -8.0, 3.0, 2.2), close),
        ])
    }
}

/// What a cherry-sized fruit bursting leaves where it struck.
fn burst(
    at: Point3<f32>,
    normal: Unit<Vector3<f32>>,
    velocity: Vector3<f32>,
    kind: StainKind,
    seed: f32,
) -> Stroke {
    Stroke::splat(at, normal, velocity, 0.55, kind, seed).with_pulp(1.0)
}

/// Side of the square plot, m.
const PLOT_EXTENT: f32 = 48.0;

/// Height of the lawn.
const GROUND_HEIGHT: f32 = 8.0;

/// Centre of the plot.
const ORIGIN: Point3<f32> = Point3::new(PLOT_EXTENT * 0.5, GROUND_HEIGHT, PLOT_EXTENT * 0.5);

/// Where the crater is cut, from [`ORIGIN`] across the lawn.
const CRATER: Vector3<f32> = Vector3::new(9.0, 0.0, 6.0);

/// A lawn over dirt over rock, at the voxel size levels ship with, with a
/// crater cut through the turf into the dirt.
fn plot() -> (Vec<Vertex>, Vec<u32>) {
    let terrain = Terrain {
        voxel_size: 0.5,
        bounds: Extent {
            min: (0.0, 0.0, 0.0),
            max: (PLOT_EXTENT, GROUND_HEIGHT + 8.0, PLOT_EXTENT),
        },
        base_height: GROUND_HEIGHT,
        material_layers: vec![
            MaterialLayer {
                depth: 0.8,
                material: VoxelMaterialId::Grass,
            },
            MaterialLayer {
                depth: 2.0,
                material: VoxelMaterialId::Dirt,
            },
            MaterialLayer {
                depth: 64.0,
                material: VoxelMaterialId::Rock,
            },
        ],
        bedrock_thickness: 0.0,
        underside: Vec::new(),
        surface_bands: Vec::new(),
        smooth_slopes: true,
        features: Vec::new(),
        volumes: Vec::new(),
    };
    let mut grid = ChunkGrid::new(terrain.voxel_size);
    generate_terrain(&mut grid, &terrain, &terrain.bounds.to_aabb());
    let mut segment = Segment::new("stains", SegmentFrame::identity(), grid, Vec::new());
    let mut rebuilt = Vec::new();
    segment.update(&mut rebuilt);
    segment.detonate(
        ORIGIN + CRATER + Vector3::new(0.0, 0.5, 0.0),
        &BlastConfig::fixed_radius(3.5),
    );
    rebuilt.clear();
    segment.update(&mut rebuilt);
    let (mut vertices, mut indices) = (Vec::new(), Vec::new());
    segment.append_render_data(&mut vertices, &mut indices);
    (vertices, indices)
}

/// The plot's surface under a point, found by a ray straight down through
/// its triangles.
struct Ground<'a>(&'a (Vec<Vertex>, Vec<u32>));

impl Ground<'_> {
    fn at(&self, x: f32, z: f32) -> (Point3<f32>, Unit<Vector3<f32>>) {
        let mut best: Option<(f32, Vector3<f32>)> = None;
        for tri in self.0 .1.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| self.0 .0[tri[i] as usize].pos);
            let Some(y) = height_in(a, b, c, x, z) else {
                continue;
            };
            let n = (b - a).cross(&(c - a));
            // Marching cubes leaves slivers with no area, and no normal.
            if n.norm() < 1e-6 {
                continue;
            }
            if best.map_or(true, |(top, _)| y > top) {
                let n = if n.y < 0.0 { -n } else { n };
                best = Some((y, n.normalize()));
            }
        }
        let (y, n) = best.unwrap_or((GROUND_HEIGHT, Vector3::y()));
        (Point3::new(x, y, z), Unit::new_normalize(n))
    }
}

/// Height of triangle `abc` above `(x, z)`, if it lies over it.
fn height_in(a: Vector3<f32>, b: Vector3<f32>, c: Vector3<f32>, x: f32, z: f32) -> Option<f32> {
    let d = (b.x - a.x) * (c.z - a.z) - (c.x - a.x) * (b.z - a.z);
    if d.abs() < 1e-9 {
        return None;
    }
    let u = ((x - a.x) * (c.z - a.z) - (c.x - a.x) * (z - a.z)) / d;
    let v = ((b.x - a.x) * (z - a.z) - (x - a.x) * (b.z - a.z)) / d;
    if u < 0.0 || v < 0.0 || u + v > 1.0 {
        return None;
    }
    Some(a.y + u * (b.y - a.y) + v * (c.y - a.y))
}

fn environment() -> SceneEnvironment {
    let elevation = SUN_ELEVATION.to_radians();
    let azimuth = SUN_AZIMUTH.to_radians();
    SceneEnvironment::default()
        .with_sun(Vector3::new(
            elevation.cos() * azimuth.sin(),
            elevation.sin(),
            elevation.cos() * azimuth.cos(),
        ))
        .with_sun_colour(Colour::new(1.0, 0.96, 0.88, 1.0))
}
