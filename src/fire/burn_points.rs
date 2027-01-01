//! The points a fire burns at: scattered evenly over what is drawn of a
//! body, so its fire has the shape of what burns.

use std::collections::HashMap;

use nalgebra::{Point3, Vector3};

use crate::model::Model;
use crate::rendering::material::MaterialId;
use crate::utils::noise::perlin_3d;

use super::components::FireSeat;
use super::tinder::Tinder;

/// The closest and the farthest apart points are set, m.
const SPACING: (f32, f32) = (0.11, 0.6);
/// How big a patch of points that burn alike is, in spacings.
const PATCH: f32 = 5.5;
const PATCH_SEED: u32 = 11;
/// How far a level of detail may stray from the finest and still be scattered
/// over, as a share of the spacing.
const STRAY: f32 = 0.15;
/// How far apart the points over a tended fire's bed are, and the scale of
/// their flames, as shares of its width: close together for their size, as
/// the few that fit on a bed must make a whole fire.
const BED_STEP: f32 = 0.12;
const BED_FLAME: f32 = 0.25;

/// The share of its full height a flame holds most of the time: it leaps past
/// it, and falls back.
const FLAME_HOLDS: f32 = 0.65;

/// One place on a surface where a flame can stand.
#[derive(Clone, Copy, Debug)]
pub struct BurnPoint {
    /// Where it is, in the body's frame.
    pub position: Point3<f32>,
    /// The surface's outward normal there, in the body's frame.
    pub normal: Vector3<f32>,
    /// What burns there.
    pub tinder: Tinder,
    /// How far it is from the next, about, m: the scale of its flame.
    pub spacing: f32,
    /// A number in 0..1 of its own, for telling its flame from the next.
    pub seed: f32,
    /// A number in 0..1 much like its neighbours', spread evenly over the
    /// look: what burns on and what dies down does so in patches, not one
    /// flame here and one there.
    pub patch: f32,
}

impl BurnPoint {
    /// How high its flame stands most of the time, burning as hot as `heat`, m.
    pub fn flame_height(&self, heat: f32) -> f32 {
        FLAME_HOLDS * self.spacing * self.tinder.flame_height() * heat
    }
}

/// Points over every surface of `model`. `tinder` says what a material burns
/// as; its wood and its leaves are each given points to their own scale, so a
/// trunk's flames are not as wide as its crown's.
pub fn over(model: &Model, tinder: impl Fn(MaterialId) -> Tinder) -> Vec<BurnPoint> {
    spaced(model, tinder, |_| None)
}

/// Points over every surface of `model`, a part of what has the points
/// `whole`, as far apart as those are: a piece broken off a burning body burns
/// with flames of the same size.
pub fn over_part_of(
    whole: &[BurnPoint],
    model: &Model,
    tinder: impl Fn(MaterialId) -> Tinder,
) -> Vec<BurnPoint> {
    spaced(model, tinder, |kind| {
        let like = whole.iter().find(|point| point.tinder == kind)?;
        Some(like.spacing)
    })
}

/// Points over `model`, as far apart as `spacing` says for each kind of
/// tinder, or by its own area.
fn spaced(
    model: &Model,
    tinder: impl Fn(MaterialId) -> Tinder,
    spacing: impl Fn(Tinder) -> Option<f32>,
) -> Vec<BurnPoint> {
    Tinder::ALL
        .into_iter()
        .flat_map(|kind| {
            let of = |material| tinder(material) == kind;
            let spacing = spacing(kind).unwrap_or_else(|| spacing_over(model, kind, of));
            scatter(model, kind, spacing, of)
        })
        .collect()
}

/// Points over the bed of a tended fire: a disc as wide as its seat.
pub fn over_bed(seat: &FireSeat) -> Vec<BurnPoint> {
    let width = seat.size.x.min(seat.size.z);
    let (step, spacing) = (BED_STEP * width, BED_FLAME * width);
    let (rx, rz) = (0.5 * seat.size.x, 0.5 * seat.size.z);
    let steps = (rx.max(rz) / step).ceil() as i32;
    let mut points = Vec::new();
    for i in -steps..=steps {
        for k in -steps..=steps {
            let seed = seed_of([i, 7, k]);
            let jitter = Vector3::new(seed - 0.5, 0.0, seed_of([k, 3, i]) - 0.5) * step;
            let at = Vector3::new(i as f32, 0.0, k as f32) * step + jitter;
            if (at.x / rx).powi(2) + (at.z / rz).powi(2) > 0.8 {
                continue;
            }
            points.push(BurnPoint {
                position: Point3::from(seat.base + at),
                normal: Vector3::y(),
                tinder: Tinder::Wood,
                spacing,
                seed,
                patch: seed,
            });
        }
    }
    points
}

/// How far apart to set the points of `tinder` over the surfaces of `model` in
/// the materials `of`, m.
fn spacing_over(model: &Model, tinder: Tinder, of: impl Fn(MaterialId) -> bool) -> f32 {
    let area: f32 = triangles(model, &of).map(|t| t.area()).sum();
    (area / tinder.points()).sqrt().clamp(SPACING.0, SPACING.1)
}

/// Points over the surfaces of `model` in the materials `of`, which burn as
/// `tinder`: one to each cell, `spacing` wide, of a grid they pass through.
fn scatter(
    model: &Model,
    tinder: Tinder,
    spacing: f32,
    of: impl Fn(MaterialId) -> bool,
) -> Vec<BurnPoint> {
    let level = model
        .coarser()
        .iter()
        .rev()
        .find(|level| level.deviation <= STRAY * spacing)
        .map_or(model, |level| &*level.model);

    // Each cell keeps the sample nearest a place of its own in it, or flames
    // on a flat side would stand in rows.
    let mut cells: HashMap<[i32; 3], (f32, BurnPoint)> = HashMap::new();
    for triangle in triangles(level, &of) {
        triangle.sample(0.5 * spacing, |position, normal| {
            let cell = position.coords.map(|c| (c / spacing).floor());
            let key = [cell.x as i32, cell.y as i32, cell.z as i32];
            let [x, y, z] = key;
            let place = Vector3::new(seed_of([y, z, x]), seed_of([z, x, y]), seed_of([x, z, y]));
            let place = (cell + Vector3::repeat(0.15) + 0.7 * place) * spacing;
            let off = (position.coords - place).norm_squared();
            let point = BurnPoint {
                position,
                normal,
                tinder,
                spacing,
                seed: seed_of(key),
                patch: 0.0,
            };
            let kept = cells.entry(key).or_insert((off, point));
            if off < kept.0 {
                *kept = (off, point);
            }
        });
    }
    let mut points: Vec<_> = cells.into_iter().collect();
    points.sort_unstable_by_key(|(key, _)| *key);
    let mut points: Vec<_> = points.into_iter().map(|(_, (_, point))| point).collect();
    lay_patches(&mut points);
    points
}

/// Gives each of `points` its `patch`: its place among them by a noise that
/// changes little from one to the next, so that any share of the range is that
/// share of the points, and lies together.
fn lay_patches(points: &mut [BurnPoint]) {
    let noise = |point: &BurnPoint| {
        let at = point.position / (PATCH * point.spacing);
        perlin_3d(at.x, at.y, at.z, PATCH_SEED)
    };
    let mut order: Vec<(f32, usize)> = points.iter().map(noise).zip(0..).collect();
    order.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    let last = points.len().saturating_sub(1).max(1) as f32;
    for (rank, (_, i)) in order.into_iter().enumerate() {
        points[i].patch = rank as f32 / last;
    }
}

/// A triangle of a model, in the model's frame.
struct Triangle {
    corners: [Vector3<f32>; 3],
    normals: [Vector3<f32>; 3],
}

impl Triangle {
    fn area(&self) -> f32 {
        let [a, b, c] = self.corners;
        0.5 * (b - a).cross(&(c - a)).norm()
    }

    /// Calls `each` with points over the triangle no farther than `step`
    /// apart, and the normal at each.
    fn sample(&self, step: f32, mut each: impl FnMut(Point3<f32>, Vector3<f32>)) {
        let [a, b, c] = self.corners;
        let longest = (b - a).norm().max((c - b).norm()).max((a - c).norm());
        let n = (longest / step).ceil().max(1.0) as usize;
        for i in 0..n {
            for j in 0..n - i {
                let u = (i as f32 + 1.0 / 3.0) / n as f32;
                let v = (j as f32 + 1.0 / 3.0) / n as f32;
                let blend = |[p, q, r]: [Vector3<f32>; 3]| p * (1.0 - u - v) + q * u + r * v;
                let normal = blend(self.normals)
                    .try_normalize(1e-6)
                    .unwrap_or_else(Vector3::y);
                each(Point3::from(blend(self.corners)), normal);
            }
        }
    }
}

/// The triangles of `model` in the materials `of`.
fn triangles<'a>(
    model: &'a Model,
    of: &'a impl Fn(MaterialId) -> bool,
) -> impl Iterator<Item = Triangle> + 'a {
    model.parts().iter().flat_map(move |part| {
        let place = part.local_transform.to_matrix();
        let burning = part.primitives.iter().filter(|p| of(p.material));
        burning.flat_map(move |primitive| {
            primitive.indices.chunks_exact(3).map(move |corners| {
                let corner = |i: usize| &primitive.vertices[corners[i] as usize];
                let at = |i: usize| place.transform_point(&Point3::from(corner(i).pos)).coords;
                let normal = |i: usize| place.transform_vector(&corner(i).normal);
                Triangle {
                    corners: [at(0), at(1), at(2)],
                    normals: [normal(0), normal(1), normal(2)],
                }
            })
        })
    })
}

/// A number in 0..1 for a cell, the same every run.
pub(super) fn seed_of([x, y, z]: [i32; 3]) -> f32 {
    let mut h = (x as u32)
        .wrapping_mul(0x8da6_b343)
        .wrapping_add((y as u32).wrapping_mul(0xd816_3841))
        .wrapping_add((z as u32).wrapping_mul(0xcb1a_b31f));
    h = (h ^ (h >> 15)).wrapping_mul(0x2c1b_3c6d);
    h = (h ^ (h >> 12)).wrapping_mul(0x297a_2d39);
    ((h ^ (h >> 15)) >> 8) as f32 / (1u32 << 24) as f32
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fire::testing::point;
    use crate::model::{Mesh, MeshPrimitive, ModelPart};
    use crate::rendering::vertex::Vertex;
    use nalgebra::{Vector2, Vector4};

    /// A square `side` across in the plane y = 0.
    fn square(side: f32) -> Model {
        let corner = |x: f32, z: f32| Vertex {
            pos: Vector3::new(x * side, 0.0, z * side),
            color: Vector4::repeat(1.0),
            tex_coords: Vector2::zeros(),
            normal: Vector3::y(),
            ao: 1.0,
        };
        let vertices = vec![
            corner(0.0, 0.0),
            corner(0.0, 1.0),
            corner(1.0, 1.0),
            corner(1.0, 0.0),
        ];
        let mesh = Mesh::new(vertices, vec![0, 1, 2, 0, 2, 3]);
        Model::single_level(vec![ModelPart::new(vec![MeshPrimitive::new(
            mesh,
            MaterialId(0),
        )])])
    }

    #[test]
    fn points_cover_a_surface_evenly_and_lie_on_it() {
        let side = 2.0;
        let scattered = over(&square(side), |_| Tinder::Wood);
        assert!(scattered.len() > 100);
        for point in &scattered {
            assert!(point.position.y.abs() < 1e-5);
        }
        // Nowhere on it is farther than a cell's diagonal from a point.
        for i in 0..20 {
            for k in 0..20 {
                let at = Point3::new(i as f32 + 0.5, 0.0, k as f32 + 0.5) * (side / 20.0);
                let nearest = scattered
                    .iter()
                    .map(|p| (p.position - at).norm())
                    .fold(f32::MAX, f32::min);
                assert!(nearest < 1.5 * scattered[0].spacing, "{nearest} at {at}");
            }
        }
    }

    #[test]
    fn a_big_look_has_wider_spaced_points_rather_than_more() {
        let small = over(&square(2.0), |_| Tinder::Wood);
        let big = over(&square(6.0), |_| Tinder::Wood);
        assert!(big[0].spacing > 2.0 * small[0].spacing);
        assert!(big.len() < 2 * small.len());
    }

    #[test]
    fn a_patch_is_an_even_share_of_the_points_and_lies_together() {
        let side = 20;
        let mut points: Vec<_> = (0..side * side)
            .map(|i| {
                let at = Point3::new((i % side) as f32, 0.0, (i / side) as f32);
                point(at * 0.1)
            })
            .collect();
        lay_patches(&mut points);

        let low = points.iter().filter(|point| point.patch < 0.4).count();
        assert!(low.abs_diff(points.len() * 2 / 5) <= 1);
        let apart: f32 = points
            .windows(2)
            .filter(|pair| pair[0].position.z == pair[1].position.z)
            .map(|pair| (pair[0].patch - pair[1].patch).abs())
            .sum();
        // Numbers drawn at random are a third apart on average.
        let apart = apart / ((side - 1) * side) as f32;
        assert!(apart <= 0.2, "{apart}");
    }
}
