//! A box shaded toward the sides where it meets others, its edges cut back:
//! a stone among stones, whose joints look as dark from afar as near to.
//!
//! ```text
//!   near: ▔▔░▒╲▓╱▒░▔▔      a groove, in a band of shade
//!   far:  ▔▔░▒▒▒▒░▔▔       the band alone: the groove would be narrower than
//!                          a pixel, and break up into dots
//! ```
//!
//! A groove has the light of the face it is cut in, and its shade only from
//! the tint: lit by the way its sides lean, it would be black on one side of a
//! stone and bright on the other, and be missed when it goes.

use nalgebra::{Vector2, Vector3};

use super::hull::{dominant_axis, tangent_axes};
use super::meshing::Shape;
use crate::model::Mesh;
use crate::rendering::colour::Colour;
use crate::rendering::vertex::Vertex;

/// A box, its faces shaded toward some of its sides.
#[derive(Clone, Copy, Debug)]
pub struct BandedBox {
    half: Vector3<f32>,
    /// How wide a band is, m.
    width: f32,
    /// How much of its light the box loses where its other faces meet each
    /// side: along x, y and z, on the low side and the high. None where 0.
    lost: [[f32; 2]; 3],
    /// How far its edges are cut back, m, and the share of the light at its
    /// edge that is left in the depth of the cut, on a side that is dark.
    cut: f32,
    deep: f32,
    uv_scale: f32,
    textured_from: Vector3<f32>,
    colour: Colour,
}

impl BandedBox {
    /// Of `half` extents, in white, the faces that meet each side losing as
    /// much of their light there as `lost` says (x, y, z; low, high), and none
    /// `width` from it.
    pub fn new(half: Vector3<f32>, width: f32, lost: [[f32; 2]; 3]) -> Self {
        Self {
            half,
            width: width.min(0.4 * half.min()),
            lost,
            cut: 0.0,
            deep: 1.0,
            uv_scale: 1.0,
            textured_from: Vector3::zeros(),
            colour: Colour::WHITE,
        }
    }

    /// Its edges cut back by `cut` metres, `deep` of the light at the edge
    /// left in the depth of the cut along its dark sides.
    pub fn cut_back(mut self, cut: f32, deep: f32) -> Self {
        self.cut = cut;
        self.deep = deep;
        self
    }

    /// With `per_metre` texture coordinates a metre across its faces.
    pub fn uv_scale(mut self, per_metre: f32) -> Self {
        self.uv_scale = per_metre;
        self
    }

    /// Its texture read as though its middle were at `place`, in metres.
    pub fn textured_from(mut self, place: Vector3<f32>) -> Self {
        self.textured_from = place;
        self
    }

    /// In `colour`.
    pub fn colour(mut self, colour: Colour) -> Self {
        self.colour = colour;
        self
    }

    fn is_dark(&self, side: Side) -> bool {
        self.lost[side.axis][usize::from(side.high)] > 0.0
    }

    /// Where a face is cut along `axis`, each with the light kept there.
    fn cuts(&self, axis: usize) -> Vec<(f32, f32)> {
        let reach = self.half[axis] - self.cut;
        let [low, high] = self.lost[axis];
        let mut cuts = vec![(-reach, 1.0 - low)];
        if low > 0.0 {
            cuts.push((self.width - reach, 1.0));
        }
        if high > 0.0 {
            cuts.push((reach - self.width, 1.0));
        }
        cuts.push((reach, 1.0 - high));
        cuts
    }

    fn vertex(&self, pos: Vector3<f32>, normal: Vector3<f32>, light: f32) -> Vertex {
        let (u, v) = tangent_axes(dominant_axis(normal));
        let read = pos + self.textured_from;
        let mut color = self.colour.to_vec4() * light;
        color.w = self.colour.a;
        Vertex {
            pos,
            color,
            tex_coords: Vector2::new(read[u], read[v]) * self.uv_scale + Vector2::repeat(0.5),
            normal,
            ao: 1.0,
        }
    }

    /// Adds the face on `side`. One on a dark side lies against another box,
    /// and has no bands of its own.
    fn face(&self, mesh: &mut Mesh, side: Side) {
        let (u, v) = tangent_axes(side.axis);
        let plain = |axis: usize| {
            let reach = self.half[axis] - self.cut;
            vec![(-reach, 1.0), (reach, 1.0)]
        };
        let (across, up) = if self.is_dark(side) {
            (plain(u), plain(v))
        } else {
            (self.cuts(u), self.cuts(v))
        };
        let normal = side.normal();
        for v_pair in up.windows(2) {
            for u_pair in across.windows(2) {
                let corner = |(at_u, light_u): (f32, f32), (at_v, light_v): (f32, f32)| {
                    let mut pos = normal * self.half[side.axis];
                    pos[u] = at_u;
                    pos[v] = at_v;
                    self.vertex(pos, normal, light_u * light_v)
                };
                let [a, b] = [u_pair[0], u_pair[1]];
                let [c, d] = [v_pair[0], v_pair[1]];
                let corners = [corner(a, c), corner(b, c), corner(b, d), corner(a, d)];
                add_facing(mesh, &corners, normal);
            }
        }
    }

    /// A corner of what is cut off where `sides` meet, on the face at
    /// `sides[on]`; along the edge, if only two meet there, it is at `along`,
    /// with the light kept there.
    fn cut_corner(
        &self,
        sides: &[Side],
        on: usize,
        along: Option<(usize, f32, f32)>,
        normal: Vector3<f32>,
    ) -> Vertex {
        let mut pos = Vector3::zeros();
        let mut light = 1.0;
        if let Some((axis, at, kept)) = along {
            pos[axis] = at;
            light = kept;
        }
        for (index, side) in sides.iter().enumerate() {
            let back = if index == on { 0.0 } else { self.cut };
            pos[side.axis] = side.sign() * (self.half[side.axis] - back);
            light *= 1.0 - self.lost[side.axis][usize::from(side.high)];
        }
        if self.is_dark(sides[on]) {
            light *= self.deep;
        }
        self.vertex(pos, normal, light)
    }

    /// Which way what is cut off where `sides` meet is lit from: as the faces
    /// it is seen beside, those that are not dark, or between them all.
    fn lit(&self, sides: &[Side]) -> Vector3<f32> {
        let all = || sides.iter().map(|side| side.normal()).sum();
        let seen: Vector3<f32> = sides
            .iter()
            .filter(|side| !self.is_dark(**side))
            .map(|side| side.normal())
            .sum();
        let lit = if seen.norm_squared() > 0.0 {
            seen
        } else {
            all()
        };
        lit.normalize()
    }

    /// Adds what is seen where its edges and corners are cut off.
    fn cut_edges(&self, mesh: &mut Mesh) {
        for axis in 0..3 {
            let (a, b) = tangent_axes(axis);
            let cuts = self.cuts(axis);
            for sides in Side::of(a)
                .into_iter()
                .flat_map(|a| Side::of(b).map(|b| [a, b]))
            {
                let out = sides[0].normal() + sides[1].normal();
                let lit = self.lit(&sides);
                for pair in cuts.windows(2) {
                    let [from, to] = [pair[0], pair[1]].map(|(at, kept)| Some((axis, at, kept)));
                    let corners = [(0, from), (1, from), (1, to), (0, to)]
                        .map(|(on, along)| self.cut_corner(&sides, on, along, lit));
                    add_facing(mesh, &corners, out);
                }
            }
        }
        for x in Side::of(0) {
            for y in Side::of(1) {
                for z in Side::of(2) {
                    let sides = [x, y, z];
                    let out = x.normal() + y.normal() + z.normal();
                    let lit = self.lit(&sides);
                    let corners = [0, 1, 2].map(|on| self.cut_corner(&sides, on, None, lit));
                    add_facing(mesh, &corners, out);
                }
            }
        }
    }
}

/// One of a box's six sides.
#[derive(Clone, Copy, Debug)]
struct Side {
    axis: usize,
    high: bool,
}

impl Side {
    /// The two across `axis`.
    fn of(axis: usize) -> [Self; 2] {
        [true, false].map(|high| Self { axis, high })
    }

    fn sign(self) -> f32 {
        if self.high {
            1.0
        } else {
            -1.0
        }
    }

    fn normal(self) -> Vector3<f32> {
        let mut normal = Vector3::zeros();
        normal[self.axis] = self.sign();
        normal
    }
}

/// Adds the convex polygon of `corners`, in order round it, wound to face
/// `out`.
fn add_facing(mesh: &mut Mesh, corners: &[Vertex], out: Vector3<f32>) {
    let base = mesh.vertices.len() as u32;
    mesh.vertices.extend_from_slice(corners);
    let [a, b, c] = [0, 1, 2].map(|i| corners[i].pos);
    let ahead = (b - a).cross(&(c - a)).dot(&out) > 0.0;
    for i in 1..corners.len() as u32 - 1 {
        let (second, third) = if ahead { (i, i + 1) } else { (i + 1, i) };
        mesh.indices.extend([base, base + second, base + third]);
    }
}

impl Shape for BandedBox {
    fn mesh(&self) -> Mesh {
        let mut mesh = Mesh::default();
        for side in (0..3).flat_map(Side::of) {
            self.face(&mut mesh, side);
        }
        if self.cut > 0.0 {
            self.cut_edges(&mut mesh);
        }
        mesh
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HALF: Vector3<f32> = Vector3::new(1.0, 0.3, 0.8);

    /// Dark on its high x side and its foot.
    fn banded() -> Mesh {
        BandedBox::new(HALF, 0.1, [[0.0, 0.4], [0.3, 0.0], [0.0; 2]]).mesh()
    }

    #[test]
    fn it_is_the_box_and_faces_out() {
        let mesh = banded();
        let mut area = 0.0;
        for t in mesh.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[t[i] as usize]);
            let twice = (b.pos - a.pos).cross(&(c.pos - a.pos));
            assert!(twice.dot(&a.normal) > 0.0);
            assert!(a.normal.dot(&a.pos) > 0.0);
            area += 0.5 * twice.norm();
        }
        let whole = 8.0 * (HALF.x * HALF.y + HALF.y * HALF.z + HALF.z * HALF.x);
        assert!((area - whole).abs() < 1e-3, "{area} of {whole} m²");
    }

    /// Dark at a dark side, on the faces that meet it alone, and as light as
    /// ever a band's width away.
    #[test]
    fn it_is_dark_toward_its_dark_sides() {
        for vertex in &banded().vertices {
            let (at, out) = (vertex.pos, vertex.normal);
            let beside = out.x < 0.5 && at.x > HALF.x - 1e-4;
            let foot = out.y > -0.5 && at.y < 1e-4 - HALF.y;
            let hidden = out.x > 0.5 || out.y < -0.5;
            let light = match (hidden, beside, foot) {
                (true, ..) | (_, false, false) => 1.0,
                (_, true, false) => 0.6,
                (_, false, true) => 0.7,
                (_, true, true) => 0.42,
            };
            assert!((vertex.color.x - light).abs() < 1e-4, "{at} {out}");
        }
    }

    #[test]
    fn a_box_with_no_dark_side_is_plain() {
        let mesh = BandedBox::new(HALF, 0.1, [[0.0; 2]; 3]).mesh();
        assert_eq!(mesh.indices.len() / 3, 12);
    }

    /// Cut back, it is still closed: as much of it faces each way as the
    /// other, and it holds the box less its edges.
    #[test]
    fn cut_back_it_is_closed() {
        let cut = 0.02;
        let mesh = BandedBox::new(HALF, 0.1, [[0.2, 0.4], [0.3, 0.0], [0.0; 2]])
            .cut_back(cut, 0.5)
            .mesh();
        let (mut toward, mut volume) = (Vector3::zeros(), 0.0);
        for t in mesh.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| mesh.vertices[t[i] as usize].pos);
            toward += (b - a).cross(&(c - a));
            volume += a.dot(&b.cross(&c)) / 6.0;
        }
        assert!(toward.norm() < 1e-4, "{toward}");
        let whole = 8.0 * HALF.x * HALF.y * HALF.z;
        let edges = 4.0 * 0.5 * cut * cut * 2.0 * HALF.sum();
        assert!((whole - volume - edges).abs() < 0.1 * edges, "{volume}");
    }

    /// A groove along a dark side is lit as the face it is cut in, and an
    /// edge that meets nothing as it leans.
    #[test]
    fn a_groove_is_lit_as_the_face_it_is_cut_in() {
        let mesh = BandedBox::new(HALF, 0.1, [[0.0, 0.4], [0.0; 2], [0.0; 2]])
            .cut_back(0.02, 0.5)
            .mesh();
        let normals_near = |x: f32| -> Vec<Vector3<f32>> {
            let edge = Vector3::new(x * (HALF.x - 0.01), HALF.y - 0.01, 0.0);
            mesh.indices
                .chunks_exact(3)
                .map(|t| [0, 1, 2].map(|i| mesh.vertices[t[i] as usize]))
                .filter(|t| {
                    let normal = (t[1].pos - t[0].pos).cross(&(t[2].pos - t[0].pos));
                    let out = Vector3::new(x, 1.0, 0.0).normalize();
                    normal.normalize().dot(&out) > 0.99 && (t[0].pos - edge).dot(&out).abs() < 1e-3
                })
                .map(|t| t[0].normal)
                .collect()
        };
        let (dark, open) = (normals_near(1.0), normals_near(-1.0));
        assert!(!dark.is_empty() && dark.iter().all(|n| *n == Vector3::y()));
        assert!(!open.is_empty() && open.iter().all(|n| n.y < 0.8));
    }
}
