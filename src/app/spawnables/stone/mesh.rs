//! Drawing a stone block as weathered stone rather than as its collider: a
//! sculpture of one part, the hull worn down to its [`StoneSurface`] and
//! tinted with its patina.
//!
//! ```text
//!   hull ──▶ WornHull (StoneWeathering: project onto ──▶ normal, occlusion)
//!                      StoneSurface, nudged off creases
//!        ──▶ tinted by Patina (streaks, lichen, grime; a break painted clean)
//! ```
//!
//! The collider stays the few-faced hull it always was; only the drawing is
//! dense, and coarser levels cut the faces into a coarser grid.

use std::sync::Arc;

use nalgebra::Vector3;

use super::patina::{occlusion, Patina};
use super::surface::StoneSurface;
use crate::app::spawnables::shared::models::PiecePlacement;
use crate::collision::convex_hull::cube_hull;
#[cfg(test)]
use crate::model::{Detail, Mesh};
#[cfg(test)]
use crate::rendering::vertex::Vertex;
#[cfg(test)]
use crate::sculpture::Tint;
use crate::sculpture::{Part, Sculpture, Slot};
#[cfg(test)]
use crate::shape::Shape;
use crate::shape::{PieceHull, SurfaceUvs, WearGrid, Weathering, WornHull, WornPoint};

/// The one slot of a stone's sculpture: the stone.
pub const STONE: Slot = Slot(0);

/// Spacing of the grid a face is tessellated into, as a fraction of the
/// block's thickness. Fine enough that a rounded arris has several rows of
/// vertices across it; any finer is spent on detail the texture's relief
/// already draws.
const SPACING: f32 = 0.05;

/// Most vertices one piece may be drawn with at its finest.
///
/// Every model is re-uploaded each frame, so the drawing's density is paid for
/// every frame by every stone, not once. At this ceiling a thirteen-stone arch
/// is a few megabytes a frame, beside terrain's thirty.
const MAX_VERTICES: usize = 4500;

/// Coarsest grid a face is ever cut into: enough that a small wedge still
/// has its arrises rounded.
const MIN_DIVISIONS: u32 = 3;

/// How far a vertex on the crease between a break and old surface is moved
/// into its own face before its normal is read, as a fraction of thickness.
/// Without it the crease vertex averages the two, and the one edge that
/// ought to be sharp is shaded soft.
const CREASE_NUDGE: f32 = 0.008;

/// A piece of weathered stone, in its own frame, as a sculpture of one
/// part in [`STONE`]: a cleaved block's wedges are drawn by the same code as
/// the block.
pub fn weathered_stone(piece: &PieceHull, uvs: SurfaceUvs) -> Sculpture {
    let (shape, patina) = worn(piece, uvs);
    Sculpture::new().part(Part::new().shape(shape, STONE).tint(STONE, patina))
}

/// A weathered stone box, for a block whose collider is a box.
pub fn weathered_stone_box(piece: &PiecePlacement, uvs: SurfaceUvs) -> Sculpture {
    weathered_stone(
        &PieceHull::new(&cube_hull(piece.half_extents), piece.offset),
        uvs,
    )
}

/// The piece's worn shape, and the patina it is tinted with.
fn worn(piece: &PieceHull, uvs: SurfaceUvs) -> (WornHull, Patina) {
    let framed = piece.hull.translated(piece.offset);
    let surface = Arc::new(StoneSurface::new(&framed, piece.whole));
    let thickness = surface.thickness();
    let grid = WearGrid {
        spacing: SPACING * thickness,
        most_vertices: MAX_VERTICES,
        least: MIN_DIVISIONS,
    };
    let weathering = StoneWeathering {
        surface: surface.clone(),
        nudge: CREASE_NUDGE * thickness,
    };
    let shape =
        WornHull::new(piece.hull.clone(), Arc::new(weathering), uvs, grid).offset(piece.offset);
    let patina = Patina {
        surface,
        offset: piece.offset,
    };
    (shape, patina)
}

/// How a stone's hull is worn: each point projected onto its weathered
/// surface, its normal read a nudge into its own face where it sits on the
/// crease between a break and old surface.
struct StoneWeathering {
    surface: Arc<StoneSurface>,
    /// How far a crease point is moved into its face before its normal is
    /// read, m. See [`CREASE_NUDGE`].
    nudge: f32,
}

impl Weathering for StoneWeathering {
    fn wear(&self, on_hull: Vector3<f32>, face_centre: Vector3<f32>) -> WornPoint {
        let surface = &self.surface;
        let pos = surface.project(&on_hull);
        let wear = surface.wear(&pos);
        let toward_centre = face_centre - on_hull;
        let read_at =
            if wear.fresh > 0.02 && wear.fresh < 0.98 && toward_centre.magnitude() > self.nudge {
                surface.project(&(on_hull + toward_centre.normalize() * self.nudge))
            } else {
                pos
            };
        WornPoint {
            pos,
            normal: surface.normal(&read_at),
            open: occlusion(&wear),
        }
    }
}

/// Triangles of a drawing that face the opposite way to the surface they sit
/// on: each one is a fold, and a fold shows as a hole.
#[cfg(test)]
pub fn inside_out(vertices: &[Vertex], indices: &[u32]) -> usize {
    indices
        .chunks(3)
        .filter(|t| {
            let [a, b, c] = [0, 1, 2].map(|k| &vertices[t[k] as usize]);
            let facet = (b.pos - a.pos).cross(&(c.pos - a.pos));
            facet.magnitude() > 1e-9 && facet.dot(&(a.normal + b.normal + c.normal)) < 0.0
        })
        .count()
}

/// The finest drawing of a piece, as the sculpture makes it, without
/// sculpting its coarser levels: for tests that look at many pieces.
#[cfg(test)]
pub fn finest_mesh(piece: &PieceHull, uvs: SurfaceUvs) -> Mesh {
    let (shape, patina) = worn(piece, uvs);
    let mut mesh = shape.mesh(Detail::FINEST);
    patina.paint(&mut mesh);
    mesh
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::*;
    use crate::collision::convex_hull::ConvexHull;
    use crate::collision::hull_split::{split_hull, Plane};

    fn slab() -> ConvexHull {
        cube_hull(Vector3::new(0.6, 0.25, 0.3))
    }

    fn drawn(hull: &ConvexHull, at: Vector3<f32>, whole: Option<&ConvexHull>) -> Mesh {
        finest_mesh(
            &PieceHull::new(hull, at).within(whole),
            SurfaceUvs::PerMetre(1.0),
        )
    }

    /// Every edge of the drawing must be shared by exactly two triangles, or
    /// the stone has a crack through it that shows the sky.
    fn assert_closed(mesh: &Mesh) {
        let key = |v: &Vertex| [v.pos.x.to_bits(), v.pos.y.to_bits(), v.pos.z.to_bits()];
        let mut edges: HashMap<([u32; 3], [u32; 3]), i32> = HashMap::new();
        for tri in mesh.indices.chunks(3) {
            for e in 0..3 {
                let a = key(&mesh.vertices[tri[e] as usize]);
                let b = key(&mesh.vertices[tri[(e + 1) % 3] as usize]);
                if a == b {
                    continue;
                }
                let (lo, hi, sign) = if a < b { (a, b, 1) } else { (b, a, -1) };
                *edges.entry((lo, hi)).or_insert(0) += sign;
            }
        }
        let open = edges.values().filter(|&&count| count != 0).count();
        assert_eq!(open, 0, "{open} edges are open or wound inconsistently");
    }

    /// The wear is noise laid over space, so where a block stands decides
    /// what its corners meet. Among these placements are ones where a chip
    /// once rose faster than the rounded corner fell and folded the drawing.
    #[test]
    fn a_weathered_block_is_right_side_out_wherever_it_stands() {
        let hull = cube_hull(Vector3::new(0.2, 0.1, 0.12));
        for k in 0..60 {
            let offset = Vector3::new(k as f32 * 1.37, 0.3 + k as f32 * 0.71, k as f32 * -2.1);
            let mesh = drawn(&hull, offset, None);
            assert_eq!(
                inside_out(&mesh.vertices, &mesh.indices),
                0,
                "placement {k}"
            );
        }
    }

    #[test]
    fn a_weathered_block_is_watertight() {
        assert_closed(&drawn(&slab(), Vector3::zeros(), None));
    }

    #[test]
    fn a_weathered_wedge_is_watertight() {
        let whole = slab();
        let split = split_hull(
            &whole,
            Plane {
                normal: Vector3::new(1.0, 0.25, -0.1).normalize(),
                offset: 0.1,
            },
        )
        .expect("splits");
        let centre = split.front.centroid();
        let piece = split.front.translated(-centre);
        assert_closed(&drawn(&piece, centre, Some(&whole)));
    }

    #[test]
    fn a_stone_keeps_to_its_vertex_budget() {
        for half in [
            Vector3::new(0.25, 0.75, 0.6),
            Vector3::new(2.5, 1.6, 1.5),
            Vector3::new(0.3, 0.3, 0.3),
        ] {
            let mesh = drawn(&cube_hull(half), Vector3::zeros(), None);
            assert!(
                mesh.vertices.len() <= MAX_VERTICES,
                "{half:?} drew {} vertices",
                mesh.vertices.len()
            );
        }
    }

    /// Normals come from the field, and must face out of the stone. The wall
    /// of a chip may lean a little past square to the way the hull faces —
    /// that is what a steep bite looks like — but only on the odd vertex, and
    /// never far: a normal pointing into the stone is a fold in the drawing.
    #[test]
    fn every_normal_faces_out() {
        let hull = slab();
        // Different places in the world wear differently; try several.
        for step in 0..8 {
            let at = Vector3::new(step as f32 * 3.7, step as f32 * 1.3, step as f32 * -2.9);
            let surface = StoneSurface::new(&hull.translated(at), None);
            let mesh = drawn(&hull, at, None);
            let dots: Vec<f32> = mesh
                .vertices
                .iter()
                .map(|v| v.normal.dot(&-surface.inward(&(v.pos + at))))
                .collect();
            let worst = dots.iter().copied().fold(f32::MAX, f32::min);
            let under = dots.iter().filter(|d| **d < 0.0).count();
            assert!(worst > -0.3, "a normal faces into the stone: {worst}");
            assert!(
                under * 1000 <= dots.len(),
                "{under} of {} normals lean past square",
                dots.len()
            );
        }
    }

    /// Every coarser level of a voussoir-sized block is still right side
    /// out: a fold at a distance is a hole at a distance.
    #[test]
    fn every_level_is_right_side_out() {
        let sculpted = weathered_stone(
            &PieceHull::new(&slab(), Vector3::new(3.0, 1.0, -2.0)),
            SurfaceUvs::PerMetre(1.0),
        )
        .sculpt();
        assert!(sculpted.levels() > 1);
        for level in 0..sculpted.levels() {
            for (_, _, mesh) in sculpted.meshes_at(level) {
                assert_eq!(
                    inside_out(&mesh.vertices, &mesh.indices),
                    0,
                    "level {level}"
                );
            }
        }
    }
}
