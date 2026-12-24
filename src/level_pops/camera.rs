//! Draws a model's level from one side with no perspective, a pixel to so
//! many metres, in plain light: its colours, baked shade and shape, and no
//! textures or cast shadows. A look is as good as flat from where its levels
//! change.

use nalgebra::{Vector2, Vector3};

use crate::model::ModelPart;

/// Each pixel is drawn as so many by so many, and their mean taken: what an
/// eye makes of an edge over the frames it moves in, where a single frame
/// draws it in steps.
const FINER: usize = 3;
/// Most pixels across a picture: a screen's height. Of a look larger than
/// that where its level changes, the middle is seen.
const MOST_ACROSS: usize = 1000;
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
    /// From `azimuth` round and `elevation` up, radians, seeing all of
    /// `parts` at `pixels_a_metre`, or as much as a screen holds.
    pub fn round(parts: &[ModelPart], azimuth: f32, elevation: f32, pixels_a_metre: f32) -> Self {
        let back = Vector3::new(
            azimuth.sin() * elevation.cos(),
            elevation.sin(),
            azimuth.cos() * elevation.cos(),
        );
        let right = Vector3::new(azimuth.cos(), 0.0, -azimuth.sin());
        let up = back.cross(&right);
        let (mut least, mut most) = (Vector2::repeat(f32::MAX), Vector2::repeat(f32::MIN));
        for part in parts {
            let placed = part.local_transform.to_matrix();
            for vertex in part.primitives.iter().flat_map(|p| &p.mesh.vertices) {
                let at = placed.transform_point(&vertex.pos.into()).coords;
                let seen = Vector2::new(at.dot(&right), at.dot(&up));
                least = least.inf(&seen);
                most = most.sup(&seen);
            }
        }
        let across = |axis: usize| {
            let across = (most[axis] - least[axis]) * pixels_a_metre + 2.0 * MARGIN;
            (across.ceil().max(1.0) as usize).min(MOST_ACROSS)
        };
        Self {
            right,
            up,
            back,
            sun: (back + up * 0.9 - right * 0.8).normalize(),
            middle: (least + most) * 0.5,
            pixels_a_metre,
            width: across(0),
            height: across(1),
        }
    }

    /// `parts` as seen from here.
    pub fn picture(&self, parts: &[ModelPart]) -> Picture {
        let (width, height) = (self.width * FINER, self.height * FINER);
        let mut drawn = vec![BEHIND; width * height];
        let mut nearest = vec![f32::MIN; width * height];
        let scale = self.pixels_a_metre * FINER as f32;
        for part in parts {
            let placed = part.local_transform.to_matrix();
            let turned = placed
                .fixed_view::<3, 3>(0, 0)
                .try_inverse()
                .map(|inverse| inverse.transpose())
                .unwrap_or_else(nalgebra::Matrix3::identity);
            for primitive in &part.primitives {
                let paint = SLOTS[primitive.material.0 as usize % SLOTS.len()];
                let corners: Vec<(Vector3<f32>, Vector3<f32>)> = primitive
                    .mesh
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
                for t in primitive.mesh.indices.chunks_exact(3) {
                    let t = [t[0], t[1], t[2]].map(|i| corners[i as usize]);
                    fill(&mut drawn, &mut nearest, width, t);
                }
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
    let side = |p: Vector3<f32>, q: Vector3<f32>, x: f32, y: f32| {
        (q.x - p.x) * (y - p.y) - (q.y - p.y) * (x - p.x)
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
    use crate::model::MeshPrimitive;
    use crate::rendering::colour::Colour;
    use crate::rendering::material::MaterialId;
    use crate::shape::{Block, Shape};

    fn block() -> Vec<ModelPart> {
        let mesh = Block::new(Vector3::new(1.0, 0.5, 0.25))
            .colour(Colour::WHITE)
            .mesh();
        vec![ModelPart::new(vec![MeshPrimitive::new(
            mesh,
            MaterialId(0),
        )])]
    }

    /// A block two by one by a half metre, at ten pixels to the metre, covers
    /// as many pixels as the side of it that is seen.
    #[test]
    fn a_block_covers_the_side_of_it_that_is_seen() {
        for (azimuth, elevation, covers) in [
            (0.0, 0.0, 200.0),
            (FRAC_PI_2, 0.0, 50.0),
            (0.0, FRAC_PI_2, 100.0),
        ] {
            let picture = Camera::round(&block(), azimuth, elevation, 10.0).picture(&block());
            let sky = picture.pixels[0];
            let covered = picture.pixels.iter().filter(|p| **p != sky).count() as f32;
            assert!((covered - covers).abs() <= 0.1 * covers, "{covered} px");
        }
    }

    /// From in front the near face is seen, not the far one, and right is
    /// right.
    #[test]
    fn what_is_nearer_hides_what_is_behind() {
        let camera = Camera::round(&block(), 0.0, 0.0, 10.0);
        assert!((camera.right - Vector3::x()).norm() < 1e-6);
        assert!((camera.up - Vector3::y()).norm() < 1e-6);
        let picture = camera.picture(&block());
        let middle = picture.pixels[picture.height / 2 * picture.width + picture.width / 2];
        let lit = SLOTS[0].component_mul(&camera.light(Vector3::z(), 1.0));
        assert!((middle - lit).norm() < 1e-4);
    }
}
