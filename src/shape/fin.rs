//! A fin: a web of skin stretched on rays, thin and two-faced, its edge
//! scalloped between the rays, frayed and torn, its web worn through in
//! holes. A fish's fins, a wing grown from a fin, a fringe.
//!
//! ```text
//!   rays (root ─▶ tip, bowed) ──web between, ridged over each ray──▶ middle sheet
//!   middle sheet ± half its thickness ──▶ a front and a back face, joined
//!   round its edge and round every hole: a thin closed solid
//!   each vertex coloured from ray to web, web to edge, shaded at the root
//! ```
//!
//! Not clay: a web is thinner than any grid clay could be skinned from,
//! and its ragged edge is where a fish shows its age, so it is meshed
//! straight from its rays. A coarser level has fewer columns between two
//! rays and fewer rows along them; its holes fall where its quads' middles
//! do, so they may close or open: its deviation is measured on its meshes.

use std::f32::consts::PI;
use std::sync::{Arc, Mutex};

use nalgebra::{Vector2, Vector3, Vector4};
use rustc_hash::FxHashMap;

use super::measure::measured_deviation;
use super::meshing::{Divisions, Shape};
use crate::model::{Detail, Mesh};
use crate::rendering::vertex::Vertex;
use crate::utils::noise::fbm_perlin_3d;

/// How wide a ray's ridge is, as a share of the gap to the next ray.
const RAY_WIDTH: f32 = 0.24;
/// The thinnest a web is made, m: thinner and its two faces fight.
const THINNEST: f32 = 0.0004;
/// How much of the light a web keeps where it leaves the body.
const ROOT_SHADE: f32 = 0.5;
/// The fewest columns between two rays, and rows along them.
const LEAST_COLUMNS: u32 = 1;
const LEAST_ROWS: u32 = 2;

/// One ray of a fin: a spine the web is stretched on.
#[derive(Clone, Copy, Debug)]
pub struct FinRay {
    /// Where it leaves the body.
    pub root: Vector3<f32>,
    /// Where it ends.
    pub tip: Vector3<f32>,
    /// How far its middle bows off the straight line between them, m.
    pub bow: Vector3<f32>,
}

impl FinRay {
    /// A straight ray from `root` to `tip`.
    pub fn new(root: Vector3<f32>, tip: Vector3<f32>) -> Self {
        Self {
            root,
            tip,
            bow: Vector3::zeros(),
        }
    }

    /// Bowed `bow` off straight at its middle.
    pub fn bowed(mut self, bow: Vector3<f32>) -> Self {
        self.bow = bow;
        self
    }

    /// The point `v` of the way along it.
    pub fn at(&self, v: f32) -> Vector3<f32> {
        self.root + (self.tip - self.root) * v + self.bow * (4.0 * v * (1.0 - v))
    }
}

/// A tear in a fin, from its edge inward.
#[derive(Clone, Copy, Debug)]
pub struct FinTear {
    /// Where across the fin it is, in rays: 2.5 is half way between the
    /// third ray and the fourth, and a whole number is a ray broken short.
    pub at: f32,
    /// How wide it is at the edge, in rays.
    pub width: f32,
    /// How much of the fin's length it takes there, 0 to 1.
    pub depth: f32,
}

/// A hole worn through a fin's web.
#[derive(Clone, Copy, Debug)]
pub struct FinHole {
    /// Where across the fin it is, in rays, and how far along them, 0 to 1.
    pub at: (f32, f32),
    /// How far it reaches across, in rays, and along, as a share.
    pub reach: (f32, f32),
}

/// What a fin is painted in (linear).
#[derive(Clone, Copy, Debug)]
pub struct FinPaint {
    /// Its rays.
    pub ray: (f32, f32, f32),
    /// The web where it leaves the body.
    pub web: (f32, f32, f32),
    /// The web at its edge.
    pub edge: (f32, f32, f32),
}

/// A fin or a wing: a web of skin stretched on rays.
///
/// Its front is the face that looks along `across × along`: across in the
/// rays' order, along from their roots to their tips.
#[derive(Clone)]
pub struct Fin {
    /// Its rays, in order across it. Two at least.
    pub rays: Vec<FinRay>,
    /// Half the thickness of a ray where it leaves the body, m.
    pub ray_girth: f32,
    /// Half the thickness of the web there, m. Both thin toward the edge.
    pub web: f32,
    /// How far the web's edge hangs back between two rays' tips, as a
    /// share of their length.
    pub scallop: f32,
    /// How far the web bellies toward the fin's front between two rays,
    /// m; negative for the back.
    pub belly: f32,
    /// How ragged the edge is, as a share of the fin's length.
    pub fray: f32,
    /// Where its edge is torn.
    pub tears: Vec<FinTear>,
    /// Where its web is worn through.
    pub holes: Vec<FinHole>,
    /// What it is painted in.
    pub paint: FinPaint,
    /// Seed of its raggedness.
    pub seed: u32,
    /// Quads across each gap between two rays, at the finest.
    columns: Divisions,
    /// Quads along the rays, at the finest.
    rows: Divisions,
    /// Its meshes made so far, by detail: each is asked for when it is
    /// made and again when how far it strays is measured.
    made: Arc<Mutex<FxHashMap<Detail, Arc<Mesh>>>>,
}

impl Fin {
    /// A whole fin on `rays`, as thin as a carp's, cut into six columns
    /// between two rays and sixteen rows along them at the finest.
    pub fn on(rays: Vec<FinRay>, paint: FinPaint, seed: u32) -> Self {
        assert!(rays.len() >= 2, "a fin needs two rays at least");
        Self {
            rays,
            ray_girth: 0.003,
            web: 0.0011,
            scallop: 0.15,
            belly: 0.0,
            fray: 0.18,
            tears: Vec::new(),
            holes: Vec::new(),
            paint,
            seed,
            columns: Divisions::new(6, LEAST_COLUMNS),
            rows: Divisions::new(16, LEAST_ROWS),
            made: Arc::new(Mutex::new(FxHashMap::default())),
        }
    }

    /// Cut into `columns` quads across each gap between two rays and `rows`
    /// along them, on each face, at the finest.
    pub fn divided(mut self, columns: u32, rows: u32) -> Self {
        self.columns = Divisions::new(columns, LEAST_COLUMNS);
        self.rows = Divisions::new(rows, LEAST_ROWS);
        self
    }

    /// With rays `ray_girth` and a web `web` thick at the root, each by
    /// half.
    pub fn thick(mut self, ray_girth: f32, web: f32) -> Self {
        self.ray_girth = ray_girth;
        self.web = web;
        self
    }

    /// With its edge hung back `scallop` between rays and ragged by `fray`.
    pub fn edged(mut self, scallop: f32, fray: f32) -> Self {
        self.scallop = scallop;
        self.fray = fray;
        self
    }

    /// With its web bellied `belly` metres toward its front.
    pub fn bellied(mut self, belly: f32) -> Self {
        self.belly = belly;
        self
    }

    /// Torn: each tear where it is across the fin, how wide and how deep.
    pub fn torn(mut self, tears: &[(f32, f32, f32)]) -> Self {
        self.tears = tears
            .iter()
            .map(|&(at, width, depth)| FinTear { at, width, depth })
            .collect();
        self
    }

    /// Worn through: each hole where it is and how far it reaches.
    pub fn holed_at(mut self, holes: &[FinHole]) -> Self {
        self.holes = holes.to_vec();
        self
    }

    /// How much of the rays' length the web reaches `u` rays across.
    fn reach(&self, u: f32) -> f32 {
        let between = (u.fract() * PI).sin().max(0.0);
        let mut reach = 1.0 - self.scallop * between.powf(0.8);
        let ragged = fbm_perlin_3d(u * 3.7, 0.37, 0.0, 3, 0.6, self.seed);
        reach *= 1.0 - self.fray * (0.5 + 0.5 * ragged) * (0.35 + 0.65 * between);
        for tear in &self.tears {
            let off = ((u - tear.at) / (0.5 * tear.width)).abs().min(1.0);
            reach *= 1.0 - tear.depth * (1.0 - off).powf(1.4);
        }
        reach.max(0.02)
    }

    /// How much of a ray's ridge stands at `u` rays across, 0 to 1.
    fn ridge(u: f32) -> f32 {
        let bump = |off: f32| (1.0 - (off / RAY_WIDTH).powi(2)).max(0.0).powi(2);
        let between = u.fract();
        bump(between) + bump(1.0 - between)
    }

    /// Whether the web is worn through at (`u`, `v`).
    fn holed(&self, u: f32, v: f32) -> bool {
        self.holes.iter().any(|hole| {
            // A ragged round, not a punched one.
            let ragged = 1.0 + 0.45 * fbm_perlin_3d(u * 5.0, v * 9.0, 0.5, 2, 0.5, self.seed);
            let across = (u - hole.at.0) / (hole.reach.0 * ragged);
            let along = (v - hole.at.1) / (hole.reach.1 * ragged);
            across * across + along * along < 1.0
        })
    }

    /// Its mesh at `detail`, made once.
    fn made(&self, detail: Detail) -> Arc<Mesh> {
        let mut made = self
            .made
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        made.entry(detail)
            .or_insert_with(|| Arc::new(self.build(detail)))
            .clone()
    }

    /// The fin meshed with the columns and rows it has at `detail`.
    fn build(&self, detail: Detail) -> Mesh {
        let columns = self.columns.at(detail) as usize;
        let rows = self.rows.at(detail) as usize;
        let gaps = self.rays.len() - 1;
        let (across, along) = (gaps * columns, rows);
        let wide = across + 1;
        let index = |iu: usize, iv: usize| iu + iv * wide;

        // The web's middle sheet, how thick it is there, and its paint.
        let mut middle = Vec::with_capacity(wide * (along + 1));
        let mut half_thick = Vec::with_capacity(middle.capacity());
        let mut paint = Vec::with_capacity(middle.capacity());
        let colour = |c: (f32, f32, f32)| Vector3::new(c.0, c.1, c.2);
        for iv in 0..=along {
            for iu in 0..=across {
                let u = iu as f32 / columns as f32;
                let gap = (u.floor() as usize).min(gaps - 1);
                let between = u - gap as f32;
                let v = iv as f32 / along as f32 * self.reach(u);
                let (near, far) = (self.rays[gap], self.rays[gap + 1]);
                let (a, b) = (near.at(v), far.at(v));
                let run = (near.tip - near.root + far.tip - far.root) * 0.5;
                let out = (b - a).cross(&run).try_normalize(1e-9);
                let bellied =
                    out.unwrap_or_else(Vector3::zeros) * self.belly * (between * PI).sin() * v;
                middle.push(a + (b - a) * between + bellied);

                let ridge = Self::ridge(u).min(1.0);
                let thick = self.web * (1.0 - 0.75 * v) + self.ray_girth * ridge * (1.0 - 0.7 * v);
                half_thick.push(thick.max(THINNEST));

                let web = colour(self.paint.web).lerp(&colour(self.paint.edge), v * v);
                let shade = ROOT_SHADE + (1.0 - ROOT_SHADE) * (v / 0.3).min(1.0);
                // The crease where web meets ray holds a little shadow.
                let crease = 1.0 - 0.22 * (4.0 * ridge * (1.0 - ridge)).max(0.0);
                paint.push((web.lerp(&colour(self.paint.ray), ridge), shade * crease));
            }
        }

        // A sheet's normals, from its neighbours on the grid.
        let normals = |sheet: &[Vector3<f32>]| -> Vec<Vector3<f32>> {
            let mut normals = vec![Vector3::zeros(); sheet.len()];
            for iv in 0..=along {
                for iu in 0..=across {
                    let du = sheet[index((iu + 1).min(across), iv)]
                        - sheet[index(iu.saturating_sub(1), iv)];
                    let dv = sheet[index(iu, (iv + 1).min(along))]
                        - sheet[index(iu, iv.saturating_sub(1))];
                    normals[index(iu, iv)] = du.cross(&dv);
                }
            }
            // Where the rays leave one point the sheet has no width, and
            // takes the lie of the row beyond.
            for iv in (0..along).rev() {
                for iu in 0..=across {
                    if normals[index(iu, iv)].norm() < 1e-10 {
                        normals[index(iu, iv)] = normals[index(iu, iv + 1)];
                    }
                }
            }
            normals
                .into_iter()
                .map(|n| n.try_normalize(1e-12).unwrap_or_else(Vector3::y))
                .collect()
        };
        let lie = normals(&middle);
        let face = |sign: f32| -> Vec<Vector3<f32>> {
            (0..middle.len())
                .map(|at| middle[at] + lie[at] * (sign * half_thick[at]))
                .collect()
        };
        let (front, back) = (face(1.0), face(-1.0));
        let (front_normals, back_normals) = (normals(&front), normals(&back));

        let count = middle.len() as u32;
        let mut mesh = Mesh::default();
        for (sheet, sheet_normals, sign) in
            [(&front, &front_normals, 1.0), (&back, &back_normals, -1.0)]
        {
            for at in 0..middle.len() {
                let (colour, shade) = paint[at];
                mesh.vertices.push(Vertex {
                    pos: sheet[at],
                    color: Vector4::new(colour.x, colour.y, colour.z, 1.0),
                    tex_coords: Vector2::zeros(),
                    normal: sheet_normals[at] * sign,
                    ao: shade,
                });
            }
        }

        // Which quads hold web, and which are worn through.
        let webbed: Vec<bool> = (0..along * across)
            .map(|quad| {
                let (iu, iv) = (quad % across, quad / across);
                let u = (iu as f32 + 0.5) / columns as f32;
                let v = (iv as f32 + 0.5) / along as f32;
                !self.holed(u, v)
            })
            .collect();
        let has_web = |iu: isize, iv: isize| {
            iu >= 0
                && iv >= 0
                && (iu as usize) < across
                && (iv as usize) < along
                && webbed[iu as usize + iv as usize * across]
        };
        for iv in 0..along {
            for iu in 0..across {
                if !webbed[iu + iv * across] {
                    continue;
                }
                let [a, b, c, d] = [
                    index(iu, iv),
                    index(iu + 1, iv),
                    index(iu, iv + 1),
                    index(iu + 1, iv + 1),
                ]
                .map(|at| at as u32);
                mesh.indices.extend([a, b, c, b, d, c]);
                mesh.indices.extend([a, c, b, b, c, d].map(|at| at + count));
                // The two faces joined wherever the web ends: round the
                // fin's edge and round each hole, wound to face away from
                // the quad.
                let (x, y) = (iu as isize, iv as isize);
                let sides = [
                    ((x, y - 1), (a, b)),
                    ((x + 1, y), (b, d)),
                    ((x, y + 1), (d, c)),
                    ((x - 1, y), (c, a)),
                ];
                for ((nu, nv), (p, q)) in sides {
                    if !has_web(nu, nv) {
                        mesh.indices
                            .extend([p, p + count, q + count, p, q + count, q]);
                    }
                }
            }
        }
        mesh
    }
}

impl Shape for Fin {
    fn mesh(&self, detail: Detail) -> Mesh {
        (*self.made(detail)).clone()
    }

    fn deviation(&self, detail: Detail) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        measured_deviation(&self.made(detail), &self.made(Detail::FINEST))
    }

    fn strays(&self, detail: Detail, mesh: &Mesh, finest: &Mesh) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        measured_deviation(mesh, finest)
    }

    fn coarsest(&self) -> Detail {
        self.columns.coarsest().max(self.rows.coarsest())
    }

    /// Each hole is a loop through it, which a coarser grid may close up
    /// or open again.
    fn topology_slack(&self) -> i64 {
        2 * self.holes.len() as i64
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shape::measure::assert_honest;

    const PAINT: FinPaint = FinPaint {
        ray: (1.0, 1.0, 1.0),
        web: (0.5, 0.5, 0.5),
        edge: (0.2, 0.2, 0.2),
    };

    /// A fan of four rays in the plane z = 0, from the origin toward +Y.
    fn fan() -> Fin {
        let rays = (0..4)
            .map(|ray| {
                let x = -0.15 + 0.1 * ray as f32;
                FinRay::new(Vector3::new(0.2 * x, 0.0, 0.0), Vector3::new(x, 0.3, 0.0))
            })
            .collect();
        Fin::on(rays, PAINT, 1)
            .thick(0.004, 0.001)
            .edged(0.2, 0.0)
            .divided(6, 10)
    }

    /// Every edge of `mesh` shared by exactly two triangles.
    fn closed(mesh: &Mesh) -> bool {
        let mut edges: FxHashMap<(u32, u32), u32> = FxHashMap::default();
        for t in mesh.indices.chunks_exact(3) {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *edges.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        edges.values().all(|shared| *shared == 2)
    }

    #[test]
    fn a_fin_is_a_closed_thin_sheet_facing_out_on_both_faces() {
        let mesh = fan().mesh(Detail::FINEST);
        assert!(closed(&mesh), "a fin has an open edge");
        // Rays in order toward +X, running to +Y: its front faces +Z.
        let half = mesh.vertices.len() / 2;
        for (at, vertex) in mesh.vertices.iter().enumerate() {
            let front = if at < half { 1.0 } else { -1.0 };
            assert!(vertex.normal.z * front > 0.5, "{:?}", vertex.normal);
            assert!(vertex.pos.z.abs() <= 0.0051);
        }
        // Every triangle of a face (not of the wall round its edge) faces
        // the way its vertices do.
        let faces = mesh.indices.chunks_exact(3).filter(|t| {
            let front = |i: &u32| (*i as usize) < half;
            t.iter().all(front) || !t.iter().any(front)
        });
        for t in faces {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize]);
            let facing = (b.pos - a.pos).cross(&(c.pos - a.pos));
            assert!(facing.dot(&a.normal) >= 0.0, "a face is wound inward");
        }
    }

    #[test]
    fn a_tear_shortens_the_web_and_a_hole_opens_it_closed_all_round() {
        let whole = fan();
        let torn = fan().torn(&[(1.5, 0.6, 0.7)]);
        assert!(torn.reach(1.5) < 0.4 * whole.reach(1.5));
        assert!((torn.reach(0.5) - whole.reach(0.5)).abs() < 1e-6);

        let holed = fan().holed_at(&[FinHole {
            at: (1.5, 0.5),
            reach: (0.3, 0.15),
        }]);
        let (whole, holed) = (whole.mesh(Detail::FINEST), holed.mesh(Detail::FINEST));
        assert!(closed(&holed), "a hole leaves an open edge");
        // A hole is a loop through the solid.
        assert_eq!(
            whole.euler_characteristic() - holed.euler_characteristic(),
            2
        );
    }

    #[test]
    fn a_fin_is_honest_about_its_levels() {
        assert_honest(&fan().torn(&[(1.5, 0.6, 0.7)]));
        assert_honest(&fan().holed_at(&[FinHole {
            at: (1.5, 0.5),
            reach: (0.3, 0.15),
        }]));
    }
}
