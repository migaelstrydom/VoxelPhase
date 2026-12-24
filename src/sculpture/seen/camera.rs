//! Draws a sculpture's level from one side with no perspective, a pixel to so
//! many metres, in plain light: its colours, baked shade and shape, and no
//! textures or cast shadows. A look is as good as flat from where its levels
//! change.

use nalgebra::{Matrix3, Matrix4, Vector2, Vector3};

use crate::model::Mesh;

/// Each pixel is drawn as so many by so many, and their mean taken: what an
/// eye makes of an edge over the frames it moves in, where a single frame
/// draws it in steps.
const FINER: usize = 2;
/// Pixels of sky left round a look, for the blur to run out in.
const MARGIN: f32 = 8.0;

/// Light, linear: the sun's, the sky's from above and the ground's from below.
const SUN: Vector3<f32> = Vector3::new(1.0, 0.93, 0.8);
const SKY: Vector3<f32> = Vector3::new(0.34, 0.42, 0.56);
const GROUND: Vector3<f32> = Vector3::new(0.16, 0.17, 0.12);
/// What is behind a look: the sky near the horizon.
const BEHIND: Vector3<f32> = Vector3::new(0.35, 0.5, 0.75);

/// What each of a sculpture's slots is drawn in, in turn: the catalogue does
/// not say what they are made of, only that they differ.
const SLOTS: [Vector3<f32>; 6] = [
    Vector3::new(0.7, 0.66, 0.6),
    Vector3::new(0.55, 0.34, 0.14),
    Vector3::new(0.2, 0.28, 0.42),
    Vector3::new(0.42, 0.12, 0.1),
    Vector3::new(0.16, 0.3, 0.14),
    Vector3::new(0.09, 0.09, 0.1),
];

/// A mesh to draw: where, and which slot it is, which says its colour.
#[derive(Clone, Copy)]
pub struct Drawn<'a> {
    pub placed: Matrix4<f32>,
    pub slot: usize,
    pub mesh: &'a Mesh,
}

/// Linear colours, row by row from the top.
#[derive(Clone)]
pub struct Picture {
    pub width: usize,
    pub height: usize,
    pub pixels: Vec<Vector3<f32>>,
}

/// Where a look is seen from, and at what size.
#[derive(Clone, Copy, Debug)]
pub struct Camera {
    right: Vector3<f32>,
    up: Vector3<f32>,
    /// Toward the eye.
    back: Vector3<f32>,
    /// Toward the sun, over the eye's left shoulder.
    sun: Vector3<f32>,
    /// The middle of what is seen, in the view's right and up.
    middle: Vector2<f32>,
    pixels_a_metre: f32,
    width: usize,
    height: usize,
}

impl Camera {
    /// From `side`, so far round and so far up, radians, seeing all of
    /// `level` at `pixels_a_metre`, or `most` pixels each way of its middle.
    pub fn round(level: &[Drawn], side: (f32, f32), pixels_a_metre: f32, most: usize) -> Self {
        let (azimuth, elevation) = side;
        let back = Vector3::new(
            azimuth.sin() * elevation.cos(),
            elevation.sin(),
            azimuth.cos() * elevation.cos(),
        );
        let right = Vector3::new(azimuth.cos(), 0.0, -azimuth.sin());
        let up = back.cross(&right);
        let (mut low, mut high) = (Vector2::repeat(f32::MAX), Vector2::repeat(f32::MIN));
        for drawn in level {
            for vertex in &drawn.mesh.vertices {
                let at = drawn.placed.transform_point(&vertex.pos.into()).coords;
                let seen = Vector2::new(at.dot(&right), at.dot(&up));
                low = low.inf(&seen);
                high = high.sup(&seen);
            }
        }
        let across = |axis: usize| {
            let across = (high[axis] - low[axis]) * pixels_a_metre + 2.0 * MARGIN;
            (across.ceil().max(1.0) as usize).min(most)
        };
        Self {
            right,
            up,
            back,
            sun: (back + up * 0.9 - right * 0.8).normalize(),
            middle: (low + high) * 0.5,
            pixels_a_metre,
            width: across(0),
            height: across(1),
        }
    }

    /// `level` as seen from here.
    pub fn picture(&self, level: &[Drawn]) -> Picture {
        let (width, height) = (self.width * FINER, self.height * FINER);
        let mut drawn = vec![BEHIND; width * height];
        let mut nearest = vec![f32::MIN; width * height];
        let scale = self.pixels_a_metre * FINER as f32;
        for &Drawn { placed, slot, mesh } in level {
            let turned = placed
                .fixed_view::<3, 3>(0, 0)
                .try_inverse()
                .map_or_else(Matrix3::identity, |inverse| inverse.transpose());
            let paint = SLOTS[slot % SLOTS.len()];
            let corners: Vec<(Vector3<f32>, Vector3<f32>)> = mesh
                .vertices
                .iter()
                .map(|vertex| {
                    let at = placed.transform_point(&vertex.pos.into()).coords;
                    let seen = Vector3::new(
                        (at.dot(&self.right) - self.middle.x) * scale + 0.5 * width as f32,
                        0.5 * height as f32 - (at.dot(&self.up) - self.middle.y) * scale,
                        at.dot(&self.back),
                    );
                    let light = self.light(turned * vertex.normal, vertex.ao);
                    let colour = paint.component_mul(&vertex.color.xyz());
                    (seen, colour.component_mul(&light))
                })
                .collect();
            for t in mesh.indices.chunks_exact(3) {
                let t = [t[0], t[1], t[2]].map(|i| corners[i as usize]);
                fill(&mut drawn, &mut nearest, width, t);
            }
        }
        self.averaged(&drawn)
    }

    /// The light a surface facing `normal` returns, open to the sky by `open`.
    fn light(&self, normal: Vector3<f32>, open: f32) -> Vector3<f32> {
        let normal = normal.try_normalize(1e-9).unwrap_or(self.back);
        let around = GROUND.lerp(&SKY, 0.5 * (normal.y + 1.0)) * open;
        SUN * normal.dot(&self.sun).max(0.0) + around
    }

    fn averaged(&self, drawn: &[Vector3<f32>]) -> Picture {
        let share = 1.0 / (FINER * FINER) as f32;
        let mut pixels = vec![Vector3::zeros(); self.width * self.height];
        for (index, colour) in drawn.iter().enumerate() {
            let (x, y) = (index % (self.width * FINER), index / (self.width * FINER));
            pixels[y / FINER * self.width + x / FINER] += colour * share;
        }
        Picture {
            width: self.width,
            height: self.height,
            pixels,
        }
    }
}

/// Draws the triangle of `corners` (across, down, and how near, each with its
/// colour) into `drawn`, `width` across, where it faces the eye and nothing is
/// nearer.
fn fill(
    drawn: &mut [Vector3<f32>],
    nearest: &mut [f32],
    width: usize,
    corners: [(Vector3<f32>, Vector3<f32>); 3],
) {
    let [a, b, c] = corners.map(|corner| corner.0);
    // Reckoned the same way round from both triangles on an edge, so that no
    // point near it is outside them both.
    let side = |p: Vector3<f32>, q: Vector3<f32>, x: f32, y: f32| {
        let turned = (p.x, p.y) > (q.x, q.y);
        let (p, q) = if turned { (q, p) } else { (p, q) };
        let [px, py, qx, qy, x, y] = [p.x, p.y, q.x, q.y, x, y].map(f64::from);
        let side = (qx - px) * (y - py) - (qy - py) * (x - px);
        if turned {
            -side
        } else {
            side
        }
    };
    // Down the picture is down in it, so what faces the eye runs clockwise.
    let whole = side(a, b, c.x, c.y);
    if whole >= -1e-9 {
        return;
    }
    let height = drawn.len() / width;
    let span = |least: f32, most: f32, end: usize| {
        let from = (least - 0.5).ceil().max(0.0) as usize;
        from..((most - 0.5).floor() + 1.0).clamp(0.0, end as f32) as usize
    };
    for y in span(a.y.min(b.y).min(c.y), a.y.max(b.y).max(c.y), height) {
        for x in span(a.x.min(b.x).min(c.x), a.x.max(b.x).max(c.x), width) {
            let (at_x, at_y) = (x as f32 + 0.5, y as f32 + 0.5);
            let shares = [
                side(b, c, at_x, at_y) / whole,
                side(c, a, at_x, at_y) / whole,
                side(a, b, at_x, at_y) / whole,
            ];
            if shares.iter().any(|share| *share < 0.0) {
                continue;
            }
            let shares = shares.map(|share| share as f32);
            let near = shares[0] * a.z + shares[1] * b.z + shares[2] * c.z;
            let index = y * width + x;
            if near > nearest[index] {
                nearest[index] = near;
                drawn[index] =
                    corners[0].1 * shares[0] + corners[1].1 * shares[1] + corners[2].1 * shares[2];
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f32::consts::FRAC_PI_2;

    use super::*;
    use crate::rendering::colour::Colour;
    use crate::shape::{Block, Shape};

    fn block() -> Mesh {
        Block::new(Vector3::new(1.0, 0.5, 0.25))
            .colour(Colour::WHITE)
            .mesh()
    }

    fn drawn(mesh: &Mesh) -> [Drawn<'_>; 1] {
        [Drawn {
            placed: Matrix4::identity(),
            slot: 0,
            mesh,
        }]
    }

    /// A block two by one by a half metre, at ten pixels to the metre, covers
    /// as many pixels as the side of it that is seen.
    #[test]
    fn a_block_covers_the_side_of_it_that_is_seen() {
        let block = block();
        for (azimuth, elevation, covers) in [
            (0.0, 0.0, 200.0),
            (FRAC_PI_2, 0.0, 50.0),
            (0.0, FRAC_PI_2, 100.0),
        ] {
            let picture = Camera::round(&drawn(&block), (azimuth, elevation), 10.0, 500)
                .picture(&drawn(&block));
            let sky = picture.pixels[0];
            let covered = picture.pixels.iter().filter(|p| **p != sky).count() as f32;
            assert!((covered - covers).abs() <= 0.1 * covers, "{covered} px");
        }
    }

    /// A square cut into long slivers from a corner has no gaps in it.
    #[test]
    fn triangles_that_share_an_edge_leave_nothing_between_them() {
        let (width, height) = (600, 400);
        let flat = |x: f32, y: f32| (Vector3::new(x, y, 0.0), Vector3::zeros());
        let mut drawn = vec![BEHIND; width * height];
        let mut nearest = vec![f32::MIN; width * height];
        let along = |i: usize| flat(599.3, 0.7 + 398.1 * i as f32 / 97.0);
        for i in 0..97 {
            let sliver = [flat(0.3, 0.7), along(i + 1), along(i)];
            fill(&mut drawn, &mut nearest, width, sliver);
        }
        for y in 1..398 {
            for x in 0..width {
                let inside =
                    (y as f32 + 0.5 - 0.7) / 398.1 < (x as f32 + 0.2) / 599.0 - 0.01 && x < 599;
                assert!(!inside || drawn[y * width + x] != BEHIND, "{x}, {y}");
            }
        }
    }

    /// From in front the near face is seen, not the far one, and right is
    /// right.
    #[test]
    fn what_is_nearer_hides_what_is_behind() {
        let block = block();
        let camera = Camera::round(&drawn(&block), (0.0, 0.0), 10.0, 500);
        assert!((camera.right - Vector3::x()).norm() < 1e-6);
        assert!((camera.up - Vector3::y()).norm() < 1e-6);
        let picture = camera.picture(&drawn(&block));
        let middle = picture.pixels[picture.height / 2 * picture.width + picture.width / 2];
        let lit = SLOTS[0].component_mul(&camera.light(Vector3::z(), 1.0));
        assert!((middle - lit).norm() < 1e-4);
    }
}
