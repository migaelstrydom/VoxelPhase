//! Clay: a form modelled as lumps pressed together and smoothed, hollowed
//! and carved, then skinned with a dense mesh.
//!
//! ```text
//!   lumps (balls, limbs) ──smooth union──▶ a solid, as a distance field
//!        ├── relief: folds, lumps and scales raised on its surface
//!        ├── hollow: only a shell of it kept
//!        └── cuts: lumps carved out of it (sockets, mouths, breaks)
//!   field ──skin(spacing)──▶ mesh: a vertex per cell the surface crosses,
//!                            its normal the field's gradient, its colour the
//!                            lumps' colours blended, its occlusion how
//!                            closed-in the surface is there
//! ```
//!
//! Where [`super::parts`] sets ellipsoids side by side and shades the crease
//! between them, clay has no crease: a toe runs into a foot and a foot into
//! an ankle as flesh does. It has no texture coordinates either, so what is
//! painted on it is painted on its vertices ([`super::paint`]) and its fine
//! grain comes from its material.

use std::f32::consts::TAU;

use nalgebra::{Vector2, Vector3, Vector4};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

use super::ellipsoid::Ellipsoid;
use super::measure::measured_deviation;
use super::meshing::Shape;
use crate::model::{Detail, Mesh, MeshPrimitive};
use crate::rendering::material::MaterialId;
use crate::rendering::vertex::Vertex;
use crate::utils::noise::fbm_perlin_3d;

/// Cells of the coarse grid that finds where the surface is, to a side, in
/// cells of the grid the skin is cut from.
const COARSE: usize = 4;

/// Most samples a skin's grid may hold: past this the spacing is opened up.
const MOST_SAMPLES: usize = 60_000_000;

/// How far over the surface a lump's colour carries into its neighbour's, as
/// a multiple of the blend between them.
const COLOUR_CARRY: f32 = 0.6;

/// Distances along the normal at which a vertex's occlusion is judged, in
/// cells of the finest grid the form is skinned at (whatever detail it is
/// made at), and how much of the light a wholly closed-in vertex keeps.
const OCCLUSION_REACH: [f32; 4] = [1.5, 3.0, 6.0, 12.0];
const OCCLUSION_FLOOR: f32 = 0.25;

/// Radius of the ball that stands for a half-space, m: its side bows less
/// than a millimetre across half a metre.
const HALF_SPACE_RADIUS: f32 = 50.0;
/// How many steps coarser a form is taken to hold together, unless it says
/// otherwise: two, where a wall a few cells thick at the finest is still
/// a cell thick.
const COARSEST: Detail = Detail::coarsened(2);

/// Pieces of a skin fewer than this many cells of its finest grid across
/// are specks, dropped from every level.
const SPECK_CELLS: f32 = 3.0;

/// One lump of clay.
#[derive(Clone, Copy, Debug)]
pub enum Lump {
    /// A rounded mass.
    Ball(Ellipsoid),
    /// A limb: round in section, `radii.0` thick at `from` and `radii.1` at
    /// `to`, rounded at both ends.
    Limb {
        from: Vector3<f32>,
        to: Vector3<f32>,
        radii: (f32, f32),
    },
}

impl Lump {
    /// A ball of `radius` at `centre`.
    pub fn ball(radius: f32, centre: (f32, f32, f32)) -> Self {
        Lump::Ball(Ellipsoid::ball(
            radius,
            Vector3::new(centre.0, centre.1, centre.2),
        ))
    }

    /// An ellipsoid of `radii` at `centre`, on the form's axes.
    pub fn mass(radii: (f32, f32, f32), centre: (f32, f32, f32)) -> Self {
        Lump::Ball(Ellipsoid::new(radii, centre))
    }

    /// A limb from `from` to `to`.
    pub fn limb(from: (f32, f32, f32), to: (f32, f32, f32), radii: (f32, f32)) -> Self {
        Lump::Limb {
            from: Vector3::new(from.0, from.1, from.2),
            to: Vector3::new(to.0, to.1, to.2),
            radii,
        }
    }

    /// Everything behind the plane through `point` that faces along
    /// `facing`, for cutting a form off flat: a ball so large that its side
    /// is a plane across anything a creature is made of. Only for
    /// [`Clay::cut`]; pressed on, it would be the whole form.
    pub fn half_space(point: Vector3<f32>, facing: Vector3<f32>) -> Self {
        let behind = point - facing.normalize() * HALF_SPACE_RADIUS;
        Lump::Ball(Ellipsoid::ball(HALF_SPACE_RADIUS, behind))
    }

    /// How far outside the lump `p` is; negative inside.
    fn distance(&self, p: Vector3<f32>) -> f32 {
        match *self {
            Lump::Ball(ball) => ball.distance_outside(p),
            Lump::Limb { from, to, radii } => round_cone(p, from, to, radii.0, radii.1),
        }
    }

    /// A sphere that holds it: its centre and radius.
    fn bounds(&self) -> (Vector3<f32>, f32) {
        match *self {
            Lump::Ball(ball) => (ball.centre, ball.radii.max()),
            Lump::Limb { from, to, radii } => (
                0.5 * (from + to),
                0.5 * (to - from).norm() + radii.0.max(radii.1),
            ),
        }
    }
}

/// Distance to a cone with rounded ends (Quilez's exact form).
fn round_cone(p: Vector3<f32>, a: Vector3<f32>, b: Vector3<f32>, r1: f32, r2: f32) -> f32 {
    let ba = b - a;
    let l2 = ba.norm_squared();
    if l2 < 1e-12 {
        return (p - a).norm() - r1.max(r2);
    }
    let rr = r1 - r2;
    let a2 = l2 - rr * rr;
    let il2 = 1.0 / l2;
    let pa = p - a;
    let y = pa.dot(&ba);
    let z = y - l2;
    let x2 = (pa * l2 - ba * y).norm_squared();
    let y2 = y * y * l2;
    let z2 = z * z * l2;
    let k = rr.signum() * rr * rr * x2;
    if z.signum() * a2 * z2 > k {
        return (x2 + z2).sqrt() * il2 - r2;
    }
    if y.signum() * a2 * y2 < k {
        return (x2 + y2).sqrt() * il2 - r1;
    }
    ((x2 * a2 * il2).sqrt() + y * rr) * il2 - r1
}

/// The lesser of two distances, rounded off over `blend` where they meet.
fn smooth_min(a: f32, b: f32, blend: f32) -> f32 {
    if blend <= 0.0 {
        return a.min(b);
    }
    let h = (blend - (a - b).abs()).max(0.0) / blend;
    a.min(b) - h * h * blend * 0.25
}

/// Something raised on, or pressed into, a form's surface.
#[derive(Clone, Copy, Debug)]
pub enum Relief {
    /// Soft swellings in every direction: fat, lumps, an uneven casting.
    Lumps {
        /// Swellings to the metre.
        frequency: f32,
        /// How far they stand out and sink in, m.
        depth: f32,
        seed: u32,
    },
    /// Ridges that run along `along`: folds of cloth, wrinkles of skin.
    Folds {
        /// The way the folds run.
        along: Vector3<f32>,
        /// Folds to the metre across them.
        frequency: f32,
        /// How far a fold stands out, m.
        depth: f32,
        seed: u32,
    },
    /// Close-set bumps with creases between: scales, pebbled hide.
    Scales {
        /// Width of a scale, m.
        size: f32,
        /// How deep the creases between them are, m.
        depth: f32,
    },
    /// Ridges in rings about a point, each rising gently outward and
    /// falling away at its outer edge: the growth lines of a shell.
    Rings {
        /// The point the rings are about.
        about: Vector3<f32>,
        /// From one ridge to the next, m.
        spacing: f32,
        /// How far the proudest ridge stands out, m.
        depth: f32,
        seed: u32,
    },
    /// Scales that overlap like the tiles of a roof, laid in rows round an
    /// axis with each one's free edge toward the tail: a fish's flank.
    Shingles {
        /// A point on the axis the rows run round.
        origin: Vector3<f32>,
        /// The way the axis runs, toward the tail: the way the free edges
        /// face.
        toward: Vector3<f32>,
        /// Scales in a row, all the way round the axis. They are as wide
        /// as that makes them, so narrower where the form is.
        around: u32,
        /// From one row to the next, m: as much of a scale as shows.
        row: f32,
        /// How far a scale's free edge stands off the scale it lies on, m.
        depth: f32,
    },
}

/// Of a ring of [`Relief::Rings`]: the share of its width over which it
/// falls away, how far the rings wander from round in ring widths, and how
/// many ring widths a wander is long.
const RING_FALL: f32 = 0.3;
const RING_WANDER: f32 = 0.8;
const RING_WANDER_LENGTH: f32 = 3.0;

/// How far a shingle reaches from its middle, along the axis in rows and
/// round it in scales: enough that the rows before it always cover its
/// head.
const SHINGLE_REACH: (f32, f32) = (1.3, 0.62);

/// The narrowest a shingle is laid, in rows: narrower than this (near the
/// axis, where the rows pinch) and the scales fade out.
const SHINGLE_NARROWEST: (f32, f32) = (0.4, 1.0);

impl Relief {
    /// How far the surface is raised at `p`, m.
    fn raise(&self, p: Vector3<f32>) -> f32 {
        match *self {
            Relief::Lumps {
                frequency,
                depth,
                seed,
            } => {
                let at = p * frequency;
                depth * fbm_perlin_3d(at.x, at.y, at.z, 3, 0.5, seed)
            }
            Relief::Folds {
                along,
                frequency,
                depth,
                seed,
            } => {
                // Squeezed along the folds, so the noise's features run that
                // way; a fold is where the field crosses zero.
                let along = along.normalize();
                let across = p - along * p.dot(&along) * 0.85;
                let at = across * frequency;
                let field = fbm_perlin_3d(at.x, at.y, at.z, 2, 0.5, seed);
                // Rounded at its crest and in its trough: a fold with an
                // edge to it is a crack.
                let off = (field.abs() * 2.5).min(1.0);
                depth * (1.0 - 2.0 * off * off * (3.0 - 2.0 * off))
            }
            Relief::Scales { size, depth } => {
                // The crease is the edge of a cell: far from the nearest
                // cell's middle.
                let at = p / size;
                let cell = at.map(f32::floor);
                let mut nearest = f32::MAX;
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            let c = cell + Vector3::new(dx as f32, dy as f32, dz as f32);
                            let jitter = Vector3::new(hash(c, 1), hash(c, 2), hash(c, 3));
                            nearest = nearest.min((at - c - jitter).norm());
                        }
                    }
                }
                -depth * (nearest * 1.6).clamp(0.0, 1.0).powi(2)
            }
            Relief::Rings {
                about,
                spacing,
                depth,
                seed,
            } => {
                let at = p / (spacing * RING_WANDER_LENGTH);
                let wander = fbm_perlin_3d(at.x, at.y, at.z, 2, 0.5, seed);
                let ring = (p - about).norm() / spacing + RING_WANDER * wander;
                let within = ring - ring.floor();
                // Level with the form at both its edges, so a ring may stand
                // prouder than its neighbour without a step between them.
                let rise = (within / (1.0 - RING_FALL)).min(1.0);
                let fall = ((1.0 - within) / RING_FALL).min(1.0);
                let proud = 0.4 + 0.6 * hash(Vector3::new(ring.floor(), 0.0, 0.0), seed);
                depth * proud * rise * fall * fall * (3.0 - 2.0 * fall)
            }
            Relief::Shingles {
                origin,
                toward,
                around,
                row,
                depth,
            } => {
                let axis = toward.normalize();
                let from_origin = p - origin;
                let along = from_origin.dot(&axis);
                let out = from_origin - axis * along;
                // Any two directions square to the axis and each other
                // serve to measure the way round it.
                let spare = if axis.y.abs() < 0.9 {
                    Vector3::y()
                } else {
                    Vector3::x()
                };
                let side = axis.cross(&spare).normalize();
                let up = side.cross(&axis);
                let round = out.dot(&side).atan2(out.dot(&up)) / TAU * around as f32;
                let rows = along / row;

                // The scale on top is the one nearest the head that reaches
                // here: every other row is laid half a scale round.
                let first = (rows - SHINGLE_REACH.0).ceil() as i32;
                let last = (rows + SHINGLE_REACH.0).floor() as i32;
                let top = (first..=last).find_map(|at| {
                    let shift = 0.5 * at.rem_euclid(2) as f32;
                    let column = (round - shift).round();
                    let across = (round - shift - column) / SHINGLE_REACH.1;
                    let down = (rows - at as f32) / SHINGLE_REACH.0;
                    (across * across + down * down < 1.0).then_some((at, column, across, down))
                });
                let Some((at, column, across, down)) = top else {
                    return -0.5 * depth;
                };
                // A tile tipped up toward its free edge, a little domed
                // across, and no two quite alike.
                let tipped = (0.5 + 0.5 * down) * (0.8 + 0.2 * (1.0 - across * across));
                let own = 0.75 + 0.5 * hash(Vector3::new(at as f32, column, 0.0), 4);
                // Where the rows pinch toward the axis the scales give out.
                let width = TAU * out.norm() / around as f32 / row;
                let (none, whole) = SHINGLE_NARROWEST;
                let shown = ((width - none) / (whole - none)).clamp(0.0, 1.0);
                depth * shown * (tipped * own - 0.5)
            }
        }
    }

    /// The most the raising can change over a metre, m: how much steeper
    /// than a plain distance it can make the field.
    fn steepness(&self) -> f32 {
        match *self {
            Relief::Lumps {
                frequency, depth, ..
            } => depth.abs() * frequency * 2.5,
            Relief::Folds {
                frequency, depth, ..
            } => depth.abs() * frequency * 12.5,
            Relief::Scales { size, depth } => depth.abs() / size * 3.2,
            // A ring falls away over a share of its width, and the wander
            // crowds the rings as much again.
            Relief::Rings { spacing, depth, .. } => {
                depth.abs() / spacing * (1.5 / RING_FALL) * (1.0 + RING_WANDER)
            }
            // A free edge is a step, which no slope bounds; what it can
            // move the surface by is already allowed for by its reach.
            Relief::Shingles { row, depth, .. } => depth.abs() / row * 2.0,
        }
    }

    /// The furthest it moves the surface either way, m.
    fn reach(&self) -> f32 {
        match *self {
            Relief::Lumps { depth, .. }
            | Relief::Folds { depth, .. }
            | Relief::Scales { depth, .. }
            | Relief::Rings { depth, .. }
            | Relief::Shingles { depth, .. } => depth.abs(),
        }
    }
}

/// A number in 0..1 for a cell and a salt.
fn hash(cell: Vector3<f32>, salt: u32) -> f32 {
    let [x, y, z] = [cell.x, cell.y, cell.z].map(|c| c as i32 as u32);
    let mut h = x.wrapping_mul(73_856_093)
        ^ y.wrapping_mul(19_349_663)
        ^ z.wrapping_mul(83_492_791)
        ^ salt.wrapping_mul(0x9E37_79B1);
    h ^= h >> 15;
    h = h.wrapping_mul(0x2C1B_3C6D);
    h ^= h >> 12;
    (h >> 8) as f32 / (1u32 << 24) as f32
}

/// A lump pressed onto the form.
#[derive(Clone, Copy, Debug)]
struct Pressed {
    lump: Lump,
    /// Its colour (linear).
    colour: Vector3<f32>,
    /// How far its join with what is already there is rounded off, m.
    blend: f32,
}

/// A form in clay.
#[derive(Clone, Debug)]
pub struct Clay {
    lumps: Vec<Pressed>,
    /// Lumps carved out, each with how far its edge is rounded off.
    cuts: Vec<(Lump, f32)>,
    /// Lumps the form is kept within: whatever lies outside any is gone.
    within: Vec<Lump>,
    relief: Vec<Relief>,
    /// Thickness of the shell kept, if the form is hollow.
    shell: Option<f32>,
    /// How far the join of each lump pressed on from here is rounded off.
    blend: f32,
    /// The spacing of the grid its skin is cut from at the finest, m, as a
    /// shape: unset for a form only skinned by hand.
    grain: Option<f32>,
    /// The coarsest detail at which it still holds together, as a shape.
    coarsest: Detail,
    /// Loops a coarser grid may close up, as a shape.
    closing: u32,
    /// Whether, as a shape, it measures how far it strays rather than
    /// declaring a cell of its grid.
    measured: bool,
}

impl Clay {
    /// Nothing yet, whose lumps will join over `blend` metres.
    pub fn new(blend: f32) -> Self {
        Self {
            lumps: Vec::new(),
            cuts: Vec::new(),
            within: Vec::new(),
            relief: Vec::new(),
            shell: None,
            blend,
            grain: None,
            coarsest: COARSEST,
            closing: 0,
            measured: false,
        }
    }

    /// As a shape, skinned from a grid of `spacing` metres at the finest:
    /// finer is smoother and carries more painted detail, at four times the
    /// triangles for half the spacing.
    pub fn grain(mut self, spacing: f32) -> Self {
        self.grain = Some(spacing);
        self
    }

    /// As a shape, whose `loops` narrowest loops (the eye of a volute) a
    /// coarser grid may close up.
    pub fn may_close(mut self, loops: u32) -> Self {
        self.closing = loops;
        self
    }

    /// As a shape, measuring how far each coarser level strays rather than
    /// declaring a cell of its grid: for a form with parts thinner than its
    /// coarsest cells (teeth, fringes), which a coarser grid thins or
    /// drops. Each level is then meshed twice when sculpted.
    pub fn measured(mut self) -> Self {
        self.measured = true;
        self
    }

    /// As a shape, coarsened no further than `detail`: where a thinner wall
    /// would wear through, or a slender piece come apart.
    pub fn coarsest(mut self, detail: Detail) -> Self {
        self.coarsest = detail;
        self
    }

    /// From here on, lumps join over `blend` metres.
    pub fn smoothing(mut self, blend: f32) -> Self {
        self.blend = blend;
        self
    }

    /// Press `lump` on, in `colour` (linear red, green, blue).
    pub fn add(mut self, lump: Lump, colour: (f32, f32, f32)) -> Self {
        self.lumps.push(Pressed {
            lump,
            colour: Vector3::new(colour.0, colour.1, colour.2),
            blend: self.blend,
        });
        self
    }

    /// Carve `lump` out, its edge rounded off over `blend` metres.
    pub fn cut(mut self, lump: Lump, blend: f32) -> Self {
        self.cuts.push((lump, blend));
        self
    }

    /// Keep only what lies within `lump`, cut off sharp at its surface: a
    /// piece of the form to skin apart from the rest (finer, say), which
    /// the rest, with `lump` cut from it, meets face to face.
    pub fn within(mut self, lump: Lump) -> Self {
        self.within.push(lump);
        self
    }

    /// Raise `relief` on the surface.
    pub fn relief(mut self, relief: Relief) -> Self {
        self.relief.push(relief);
        self
    }

    /// Keep only a shell `thickness` metres deep under the surface. Cuts go
    /// right through it.
    pub fn hollow(mut self, thickness: f32) -> Self {
        self.shell = Some(thickness);
        self
    }

    /// How far outside the form `p` is; negative inside.
    pub fn distance(&self, p: Vector3<f32>) -> f32 {
        let mut d = f32::MAX;
        for pressed in &self.lumps {
            d = smooth_min(d, pressed.lump.distance(p), pressed.blend);
        }
        for relief in &self.relief {
            d -= relief.raise(p);
        }
        if let Some(thickness) = self.shell {
            d = d.max(-(d + thickness));
        }
        for (cut, blend) in &self.cuts {
            d = -smooth_min(-d, cut.distance(p), *blend);
        }
        for keep in &self.within {
            d = d.max(keep.distance(p));
        }
        d
    }

    /// The colour of the surface at `p`: each lump's, weighed by how near
    /// its own surface is.
    fn colour(&self, p: Vector3<f32>) -> Vector3<f32> {
        let near: Vec<f32> = self.lumps.iter().map(|l| l.lump.distance(p)).collect();
        let nearest = near.iter().copied().fold(f32::MAX, f32::min);
        let (mut sum, mut weight) = (Vector3::zeros(), 0.0);
        for (pressed, d) in self.lumps.iter().zip(&near) {
            let carry = (pressed.blend * COLOUR_CARRY).max(1e-4);
            let w = (-(d - nearest) / carry).exp();
            sum += pressed.colour * w;
            weight += w;
        }
        sum / weight.max(1e-6)
    }

    /// The box that holds the form: its low and high corners.
    fn bounds(&self) -> (Vector3<f32>, Vector3<f32>) {
        let (mut low, mut high) = (Vector3::repeat(f32::MAX), Vector3::repeat(f32::MIN));
        for pressed in &self.lumps {
            let (centre, radius) = pressed.lump.bounds();
            low = low.inf(&(centre - Vector3::repeat(radius)));
            high = high.sup(&(centre + Vector3::repeat(radius)));
        }
        let swell: f32 = self.relief.iter().map(Relief::reach).sum();
        let (mut low, mut high) = (low.add_scalar(-swell), high.add_scalar(swell));
        for keep in &self.within {
            let (centre, radius) = keep.bounds();
            low = low.sup(&(centre - Vector3::repeat(radius)));
            high = high.inf(&(centre + Vector3::repeat(radius)));
        }
        (low, high)
    }

    /// The form's skin, cut from a grid of about `spacing` metres, in
    /// `material`. Finer is smoother and carries more painted detail, at
    /// four times the triangles for half the spacing.
    pub fn skin(&self, spacing: f32, material: MaterialId) -> MeshPrimitive {
        self.skin_at(spacing, Detail::FINEST, material)
    }

    /// The skin [`Self::skin`] cuts at `spacing`, made at `detail`: cut from
    /// a grid coarsened by it, but shaded as the finest is, so that its
    /// occlusion reaches as far and it darkens in the same places.
    pub fn skin_at(&self, spacing: f32, detail: Detail, material: MaterialId) -> MeshPrimitive {
        MeshPrimitive::new(self.skinned(spacing, detail), material)
    }

    /// Its skin, cut from a grid of `spacing` metres coarsened by `detail`,
    /// shaded as the finest is.
    fn skinned(&self, spacing: f32, detail: Detail) -> Mesh {
        let (low, high) = self.bounds();
        let extent = high - low;
        let cells = |h: f32| extent.map(|side| (side / h).ceil() as usize + 2 * COARSE);
        // Opened up if the grid would be too big to hold.
        let opened = |mut h: f32| {
            while cells(h).iter().map(|n| n + 1).product::<usize>() > MOST_SAMPLES {
                h *= 1.15;
            }
            h
        };
        let h = opened(detail.grain(spacing));
        let shading_cell = opened(spacing);
        // Whole coarse cells, with one to spare all round.
        let dims = cells(h).map(|n| n.div_ceil(COARSE) * COARSE);
        let origin = low - Vector3::repeat(COARSE as f32 * h);
        let grid = Grid { origin, h, dims };
        let samples = grid.sample(self);
        let (positions, indices) = grid.net(&samples);

        let vertices: Vec<Vertex> = positions
            .par_iter()
            .map(|&pos| {
                let step = 0.5 * h;
                let slope = |axis: Vector3<f32>| {
                    self.distance(pos + axis * step) - self.distance(pos - axis * step)
                };
                let normal = Vector3::new(
                    slope(Vector3::x()),
                    slope(Vector3::y()),
                    slope(Vector3::z()),
                )
                .try_normalize(1e-12)
                .unwrap_or_else(Vector3::y);
                // Open where the field grows as fast as the distance walked
                // out along the normal; closed in where something else is
                // met on the way.
                let mut closed = 0.0;
                let mut weight = 0.0;
                for (step, cells) in OCCLUSION_REACH.iter().enumerate() {
                    let reach = cells * shading_cell;
                    let w = 0.5f32.powi(step as i32);
                    closed +=
                        w * (1.0 - self.distance(pos + normal * reach) / reach).clamp(0.0, 1.0);
                    weight += w;
                }
                let colour = self.colour(pos);
                Vertex {
                    pos,
                    color: Vector4::new(colour.x, colour.y, colour.z, 1.0),
                    tex_coords: Vector2::zeros(),
                    normal,
                    ao: 1.0 - (1.0 - OCCLUSION_FLOOR) * closed / weight,
                }
            })
            .collect();
        Mesh::new(vertices, indices)
    }

    fn spacing(&self) -> f32 {
        self.grain
            .expect("clay as a shape is given a grain: Clay::grain")
    }
}

impl Shape for Clay {
    /// Its skin, without specks smaller than [`SPECK_CELLS`] of its finest
    /// grid: the same at every level, so no level has a piece another
    /// lacks.
    fn mesh(&self, detail: Detail) -> Mesh {
        self.skinned(self.spacing(), detail)
            .without_specks(SPECK_CELLS * self.spacing())
    }

    fn deviation(&self, detail: Detail) -> f32 {
        if detail == Detail::FINEST {
            return 0.0;
        }
        self.strays(detail, &self.mesh(detail), &self.mesh(Detail::FINEST))
    }

    /// A cell of the grid it is cut from: a skin cut from surface nets
    /// strays from the form by less than half a cell, either way, wherever
    /// the form is thicker than a cell. Measured, if it said it has parts
    /// that are not.
    fn strays(&self, detail: Detail, mesh: &Mesh, finest: &Mesh) -> f32 {
        let cell = detail.grain(self.spacing());
        if detail == Detail::FINEST {
            0.0
        } else if self.measured {
            measured_deviation(mesh, finest)
        } else {
            cell
        }
    }

    fn coarsest(&self) -> Detail {
        self.coarsest
    }

    fn topology_slack(&self) -> i64 {
        2 * self.closing as i64
    }
}

/// A cell of the grid a skin is cut from, by the indices of its low corner.
type Cell = (usize, usize, usize);

/// The grid a skin is cut from.
struct Grid {
    /// Its low corner.
    origin: Vector3<f32>,
    /// The side of a cell, m.
    h: f32,
    /// Cells along each axis: a whole number of coarse cells.
    dims: Vector3<usize>,
}

impl Grid {
    fn point(&self, x: usize, y: usize, z: usize) -> Vector3<f32> {
        self.origin + Vector3::new(x as f32, y as f32, z as f32) * self.h
    }

    /// Samples along x and y, and in a slab of constant z.
    fn row(&self) -> usize {
        self.dims.x + 1
    }

    fn slab(&self) -> usize {
        self.row() * (self.dims.y + 1)
    }

    /// The form's distance at every point of the grid, exact wherever the
    /// surface is near and merely of the right sign elsewhere.
    fn sample(&self, clay: &Clay) -> Vec<f32> {
        // The coarse grid first: a coarse cell can hold surface only if a
        // corner of it is within its own diagonal of the surface.
        let coarse = self.dims.map(|n| n / COARSE);
        let coarse_row = coarse.x + 1;
        let coarse_slab = coarse_row * (coarse.y + 1);
        let stride = COARSE as f32 * self.h;
        let coarse_samples: Vec<f32> = (0..coarse_slab * (coarse.z + 1))
            .into_par_iter()
            .map(|index| {
                let (x, y, z) = (
                    index % coarse_row,
                    (index % coarse_slab) / coarse_row,
                    index / coarse_slab,
                );
                clay.distance(self.origin + Vector3::new(x as f32, y as f32, z as f32) * stride)
            })
            .collect();
        // The field changes by at most `steep` to the metre, so a corner
        // further than this from zero has no surface in its cell.
        let steep = 1.0 + clay.relief.iter().map(Relief::steepness).sum::<f32>();
        let swell: f32 = clay.relief.iter().map(Relief::reach).sum();
        let near = stride * 3.0f32.sqrt() * 1.5 * steep + swell;

        let (row, slab) = (self.row(), self.slab());
        (0..slab * (self.dims.z + 1))
            .into_par_iter()
            .map(|index| {
                let (x, y, z) = (index % row, (index % slab) / row, index / slab);
                let corner = (x / COARSE).min(coarse.x)
                    + (y / COARSE).min(coarse.y) * coarse_row
                    + (z / COARSE).min(coarse.z) * coarse_slab;
                let rough = coarse_samples[corner];
                if rough.abs() > near {
                    rough
                } else {
                    clay.distance(self.point(x, y, z))
                }
            })
            .collect()
    }

    /// The surface as a net: a vertex in every cell the surface crosses,
    /// where its crossings of the cell's edges average, and a quad round
    /// every edge of the grid it crosses.
    fn net(&self, samples: &[f32]) -> (Vec<Vector3<f32>>, Vec<u32>) {
        let (row, slab) = (self.row(), self.slab());
        let at = |x: usize, y: usize, z: usize| samples[x + y * row + z * slab];
        const CORNERS: [(usize, usize, usize); 8] = [
            (0, 0, 0),
            (1, 0, 0),
            (0, 1, 0),
            (1, 1, 0),
            (0, 0, 1),
            (1, 0, 1),
            (0, 1, 1),
            (1, 1, 1),
        ];
        const EDGES: [(usize, usize); 12] = [
            (0, 1),
            (2, 3),
            (4, 5),
            (6, 7),
            (0, 2),
            (1, 3),
            (4, 6),
            (5, 7),
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
        ];

        // Vertices, a slab of cells to a core.
        let found: Vec<Vec<(Cell, Vector3<f32>)>> = (0..self.dims.z)
            .into_par_iter()
            .map(|z| {
                let mut slab_vertices = Vec::new();
                for y in 0..self.dims.y {
                    for x in 0..self.dims.x {
                        let corner = CORNERS.map(|(dx, dy, dz)| at(x + dx, y + dy, z + dz));
                        let inside = corner.iter().filter(|d| **d < 0.0).count();
                        if inside == 0 || inside == 8 {
                            continue;
                        }
                        let (mut sum, mut crossings) = (Vector3::zeros(), 0.0);
                        for (a, b) in EDGES {
                            let (da, db) = (corner[a], corner[b]);
                            if (da < 0.0) == (db < 0.0) {
                                continue;
                            }
                            let t = da / (da - db);
                            let (pa, pb) = (CORNERS[a], CORNERS[b]);
                            let from = Vector3::new(pa.0 as f32, pa.1 as f32, pa.2 as f32);
                            let to = Vector3::new(pb.0 as f32, pb.1 as f32, pb.2 as f32);
                            sum += from + (to - from) * t;
                            crossings += 1.0;
                        }
                        let within = sum / crossings;
                        slab_vertices.push(((x, y, z), self.point(x, y, z) + within * self.h));
                    }
                }
                slab_vertices
            })
            .collect();

        let mut positions = Vec::new();
        let mut vertex_of: FxHashMap<Cell, u32> = FxHashMap::default();
        for (cell, position) in found.into_iter().flatten() {
            vertex_of.insert(cell, positions.len() as u32);
            positions.push(position);
        }

        // A quad round each crossed edge, joining the four cells that share
        // it, wound to face out of the solid.
        let mut indices = Vec::new();
        let mut quad = |cells: [Cell; 4], flipped: bool| {
            let Some(corners) = cells
                .iter()
                .map(|cell| vertex_of.get(cell).copied())
                .collect::<Option<Vec<u32>>>()
            else {
                return;
            };
            let [a, b, c, d] = [corners[0], corners[1], corners[2], corners[3]];
            if flipped {
                indices.extend([a, c, b, a, d, c]);
            } else {
                indices.extend([a, b, c, a, c, d]);
            }
        };
        for z in 1..self.dims.z {
            for y in 1..self.dims.y {
                for x in 1..self.dims.x {
                    let here = at(x, y, z) < 0.0;
                    if here != (at(x + 1, y, z) < 0.0) {
                        quad(
                            [(x, y - 1, z - 1), (x, y, z - 1), (x, y, z), (x, y - 1, z)],
                            !here,
                        );
                    }
                    if here != (at(x, y + 1, z) < 0.0) {
                        quad(
                            [(x - 1, y, z - 1), (x - 1, y, z), (x, y, z), (x, y, z - 1)],
                            !here,
                        );
                    }
                    if here != (at(x, y, z + 1) < 0.0) {
                        quad(
                            [(x - 1, y - 1, z), (x, y - 1, z), (x, y, z), (x - 1, y, z)],
                            !here,
                        );
                    }
                }
            }
        }
        (positions, indices)
    }
}

#[cfg(test)]
mod tests {
    use std::f32::consts::PI;

    use super::*;

    const WHITE: (f32, f32, f32) = (1.0, 1.0, 1.0);

    /// The volume a closed mesh encloses.
    fn enclosed(mesh: &MeshPrimitive) -> f32 {
        let volumes = mesh.indices.chunks_exact(3).map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.vertices[i as usize].pos);
            a.dot(&b.cross(&c)) / 6.0
        });
        volumes.sum()
    }

    /// How many triangles share each edge of the mesh.
    fn sharing(mesh: &MeshPrimitive) -> Vec<u32> {
        let mut edges: FxHashMap<(u32, u32), u32> = FxHashMap::default();
        for t in mesh.indices.chunks_exact(3) {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *edges.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        edges.into_values().collect()
    }

    /// Whether every edge of the mesh is shared by exactly two triangles.
    fn closed(mesh: &MeshPrimitive) -> bool {
        let sharing = sharing(mesh);
        !sharing.is_empty() && sharing.iter().all(|shared| *shared == 2)
    }

    /// Whether the mesh has no open edge. Where two sheets of surface pass
    /// through one cell they share its vertex, and an edge there is shared
    /// by four triangles: sealed, though not a simple surface.
    fn watertight(mesh: &MeshPrimitive) -> bool {
        let sharing = sharing(mesh);
        !sharing.is_empty() && sharing.iter().all(|shared| shared % 2 == 0)
    }

    #[test]
    fn a_ball_skins_as_a_closed_sphere_facing_out() {
        let ball = Clay::new(0.0).add(Lump::ball(0.5, (1.0, 2.0, 3.0)), WHITE);
        let mesh = ball.skin(0.02, MaterialId(0));
        assert!(closed(&mesh));
        let volume = enclosed(&mesh);
        let sphere = 4.0 / 3.0 * PI * 0.5f32.powi(3);
        assert!(
            (volume / sphere - 1.0).abs() < 0.01,
            "{volume} m³ of {sphere}"
        );
        let centre = Vector3::new(1.0, 2.0, 3.0);
        for vertex in &mesh.vertices {
            let out = (vertex.pos - centre).normalize();
            assert!(
                vertex.normal.dot(&out) > 0.99,
                "a normal looks {:?}",
                vertex.normal
            );
            assert!(
                (vertex.ao - 1.0).abs() < 0.05,
                "open ground shaded {}",
                vertex.ao
            );
        }
    }

    #[test]
    fn a_limb_is_as_thick_as_asked_at_each_end() {
        let limb = Lump::limb((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.2, 0.05));
        assert!((limb.distance(Vector3::new(0.3, 0.0, 0.0)) - 0.1).abs() < 0.02);
        assert!((limb.distance(Vector3::new(0.1, 1.0, 0.0)) - 0.05).abs() < 0.02);
        assert!(limb.distance(Vector3::new(0.0, 0.5, 0.0)) < 0.0);
    }

    #[test]
    fn two_lumps_blend_into_one_closed_skin_with_a_shaded_waist() {
        let form = Clay::new(0.08)
            .add(Lump::ball(0.3, (0.0, 0.0, 0.0)), (1.0, 0.0, 0.0))
            .add(Lump::ball(0.3, (0.5, 0.0, 0.0)), (0.0, 0.0, 1.0));
        let mesh = form.skin(0.015, MaterialId(0));
        assert!(closed(&mesh));
        // Merely overlapping, the two would meet in a crease 0.166 m from
        // their axis. Blended, the waist is fuller than that.
        let waist_girth = mesh
            .vertices
            .iter()
            .filter(|v| (v.pos.x - 0.25).abs() < 0.01)
            .map(|v| v.pos.yz().norm())
            .fold(f32::MAX, f32::min);
        assert!(waist_girth > 0.175, "a waist {waist_girth} m thick");
        // Red at one end, blue at the other, and the waist between them in
        // shade.
        let end = |x: f32| {
            let nearest = mesh
                .vertices
                .iter()
                .min_by(|a, b| (a.pos.x - x).abs().total_cmp(&(b.pos.x - x).abs()));
            *nearest.unwrap()
        };
        assert!(end(-0.3).color.x > 0.95 && end(0.8).color.z > 0.95);
        let waist = mesh
            .vertices
            .iter()
            .filter(|v| (v.pos.x - 0.25).abs() < 0.02)
            .map(|v| v.ao)
            .fold(1.0, f32::min);
        assert!(waist < 0.9, "the waist is lit {waist}");
    }

    #[test]
    fn a_hollow_form_cut_open_shows_its_inside() {
        let whole = Clay::new(0.0).add(Lump::ball(0.4, (0.0, 0.0, 0.0)), WHITE);
        let shell = whole
            .clone()
            .hollow(0.03)
            .cut(Lump::ball(0.2, (0.0, 0.4, 0.0)), 0.01);
        let mesh = shell.skin(0.01, MaterialId(0));
        assert!(closed(&mesh));
        // A shell holds far less than the ball it was.
        assert!(enclosed(&mesh) < 0.3 * enclosed(&whole.skin(0.01, MaterialId(0))));
        // Nothing is left where the cut went, and the inside wall is there.
        assert!(mesh
            .vertices
            .iter()
            .all(|v| (v.pos - Vector3::y() * 0.4).norm() > 0.18));
        let inner = mesh
            .vertices
            .iter()
            .filter(|v| v.pos.norm() < 0.385)
            .count();
        assert!(inner > mesh.vertices.len() / 4, "no inside wall");
    }

    #[test]
    fn a_piece_kept_within_a_lump_meets_the_rest_cut_from_it_face_to_face() {
        let whole = Clay::new(0.0).add(Lump::ball(0.4, (0.0, 0.0, 0.0)), WHITE);
        let keeper = Lump::ball(0.25, (0.4, 0.0, 0.0));
        let piece = whole.clone().within(keeper).skin(0.01, MaterialId(0));
        let rest = whole.clone().cut(keeper, 0.0).skin(0.01, MaterialId(0));
        assert!(closed(&piece));
        assert!(closed(&rest));
        // Only what is in both, and skinned from no bigger a grid than it.
        assert!(piece
            .vertices
            .iter()
            .all(|v| v.pos.norm() < 0.41 && (v.pos - Vector3::x() * 0.4).norm() < 0.26));
        assert!(piece.vertices.len() < rest.vertices.len());
        // Together they hold what the whole did.
        let full = enclosed(&whole.skin(0.01, MaterialId(0)));
        let parts = enclosed(&piece) + enclosed(&rest);
        assert!((parts - full).abs() < 0.01 * full, "{parts} against {full}");
    }

    #[test]
    fn folds_stand_out_of_the_surface_they_are_raised_on() {
        let smooth = Clay::new(0.0).add(Lump::ball(0.4, (0.0, 0.0, 0.0)), WHITE);
        let folded = smooth.clone().relief(Relief::Folds {
            along: Vector3::y(),
            frequency: 12.0,
            depth: 0.02,
            seed: 3,
        });
        let mesh = folded.skin(0.01, MaterialId(0));
        assert!(watertight(&mesh));
        let radii: Vec<f32> = mesh.vertices.iter().map(|v| v.pos.norm()).collect();
        let (low, high) = radii
            .iter()
            .fold((f32::MAX, f32::MIN), |(lo, hi), r| (lo.min(*r), hi.max(*r)));
        assert!(high - low > 0.02, "folds only {} m deep", high - low);
        assert!(high < 0.43 && low > 0.37);
    }

    #[test]
    fn rings_only_raise_the_surface_and_no_further_than_their_depth() {
        let ringed = Clay::new(0.0)
            .add(Lump::ball(0.4, (0.0, 0.0, 0.0)), WHITE)
            .relief(Relief::Rings {
                about: Vector3::new(0.0, 0.4, 0.0),
                spacing: 0.06,
                depth: 0.012,
                seed: 5,
            });
        let mesh = ringed.skin(0.008, MaterialId(0));
        assert!(watertight(&mesh));
        let radii: Vec<f32> = mesh.vertices.iter().map(|v| v.pos.norm()).collect();
        let (low, high) = radii
            .iter()
            .fold((f32::MAX, f32::MIN), |(lo, hi), r| (lo.min(*r), hi.max(*r)));
        assert!(low > 0.395, "a ring sinks to {low}");
        assert!((0.406..0.416).contains(&high), "the proudest stands {high}");
    }

    #[test]
    fn shingles_climb_toward_the_tail_and_drop_at_each_free_edge() {
        let (row, depth) = (0.02, 0.004);
        let shingles = Relief::Shingles {
            origin: Vector3::zeros(),
            toward: -Vector3::z(),
            around: 24,
            row,
            depth,
        };
        // Down a flank a tenth of a metre off the axis, in half-millimetre
        // steps: the surface climbs, and drops back about once a row.
        let at = |step: usize| shingles.raise(Vector3::new(0.1, 0.0, -0.0005 * step as f32));
        let (mut climbs, mut drops) = (0, 0);
        for step in 0..400 {
            let change = at(step + 1) - at(step);
            assert!(at(step).abs() <= depth);
            if change < -0.2 * depth {
                drops += 1;
            } else if change > 0.0 {
                climbs += 1;
            }
        }
        assert!((5..=12).contains(&drops), "{drops} free edges in ten rows");
        assert!(climbs > 300, "it climbed for only {climbs} steps of 400");
        // Hard by the axis, where a scale would be a sliver, there is none.
        assert_eq!(shingles.raise(Vector3::new(0.001, 0.0, -0.05)), 0.0);
    }

    #[test]
    fn a_rounded_form_is_honest_about_its_levels() {
        let white = (1.0, 1.0, 1.0);
        let form = Clay::new(0.03)
            .add(Lump::mass((0.2, 0.12, 0.15), (0.0, 0.0, 0.0)), white)
            .add(
                Lump::limb((0.0, 0.0, 0.0), (0.25, 0.1, 0.0), (0.05, 0.03)),
                white,
            )
            .grain(0.01);
        crate::shape::measure::assert_honest(&form);
    }
}
