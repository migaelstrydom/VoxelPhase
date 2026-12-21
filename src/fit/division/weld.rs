//! Welding the corners a cut leaves nearer each other than [`ON_CUT`]: the
//! edge between them collapsed, so that no cut leaves a sliver for a later
//! cut to split into slivers thinner still.
//!
//! A plane passing a few millimetres from a corner crosses the edges that
//! fan out of it micrometres apart. Left as they are, the wall over that cut
//! has a needle on each such edge, a later cut across the needles splits
//! edges that all but lie on each other, and so on until two crossings land
//! on the very same place.
//!
//! An edge is welded by moving one corner onto the other: only a corner
//! this cut made moves, along the plane, and no corner, nor any moved onto
//! it before, ends as far as [`ON_CUT`] from where the cut made it. So
//! nothing moves further than a corner within [`ON_CUT`] of the cut is
//! already taken to lie on it. An edge whose welding would pinch a tile's
//! surface, turn one of its faces over or move a corner that far is left as
//! it is: short, but sound, and no later cut splits it finer, since each
//! welds the crossings it makes.

use rustc_hash::{FxHashMap, FxHashSet};

use super::cells::{edges, Cells, Face, TileId, ON_CUT};

impl Cells {
    /// Welds each edge shorter than [`ON_CUT`] between two corners on the
    /// cut, `ahead` of it by 0, of which one at least is from `new` on: one
    /// the cut made.
    pub(super) fn weld_along_cut(&mut self, ahead: &[f32], new: u32) {
        let on_cut = |corner: u32| ahead[corner as usize] == 0.0;
        let mut weld = Weld::of(&self.faces, on_cut);
        // Moving a corner leaves new edges at the one it moved onto: look
        // again until a round welds nothing.
        loop {
            let mut welded = false;
            for (a, b) in weld.short(self, on_cut, new) {
                for (gone, kept) in [(b, a), (a, b)] {
                    if gone >= new
                        && weld.may_move(self, gone, kept)
                        && weld.sound(self, gone, kept)
                    {
                        weld.collapse(&mut self.faces, gone, kept);
                        welded = true;
                        break;
                    }
                }
            }
            if !welded {
                break;
            }
        }
        weld.finish(&mut self.faces);
    }
}

/// The welding of one cut's short edges, as it goes.
struct Weld {
    /// The faces at each corner on the cut, by index, dropped ones included.
    at: FxHashMap<u32, Vec<usize>>,
    /// Faces a weld left with no area, to be taken out.
    dropped: Vec<bool>,
    /// The corners each corner a weld kept now stands for, itself
    /// included: those whose faces were moved onto it.
    holds: FxHashMap<u32, Vec<u32>>,
}

impl Weld {
    fn of(faces: &[Face], on_cut: impl Fn(u32) -> bool) -> Self {
        let mut at: FxHashMap<u32, Vec<usize>> = FxHashMap::default();
        for (index, face) in faces.iter().enumerate() {
            for corner in face.corners.into_iter().filter(|&corner| on_cut(corner)) {
                at.entry(corner).or_default().push(index);
            }
        }
        Self {
            at,
            dropped: vec![false; faces.len()],
            holds: FxHashMap::default(),
        }
    }

    /// The edges of the faces still standing that are shorter than
    /// [`ON_CUT`] between two corners on the cut, one of them from `new` on,
    /// shortest first.
    fn short(&self, cells: &Cells, on_cut: impl Fn(u32) -> bool, new: u32) -> Vec<(u32, u32)> {
        let mut short: Vec<(f32, u32, u32)> = Vec::new();
        let standing = cells
            .faces
            .iter()
            .zip(&self.dropped)
            .filter(|(_, &dropped)| !dropped);
        for (face, _) in standing {
            for (a, b) in edges(face.corners) {
                if a < b && b >= new && on_cut(a) && on_cut(b) {
                    let length = (cells.corners[a as usize] - cells.corners[b as usize]).norm();
                    if length < ON_CUT {
                        short.push((length, a, b));
                    }
                }
            }
        }
        short.sort_by(|x, y| x.0.total_cmp(&y.0).then((x.1, x.2).cmp(&(y.1, y.2))));
        short.dedup_by_key(|&mut (_, a, b)| (a, b));
        short.into_iter().map(|(_, a, b)| (a, b)).collect()
    }

    /// Whether `gone` may be moved onto `kept`: no corner it stands for
    /// would end as far as [`ON_CUT`] from where the cut made it.
    fn may_move(&self, cells: &Cells, gone: u32, kept: u32) -> bool {
        let to = cells.corners[kept as usize];
        self.held_by(gone)
            .iter()
            .all(|&corner| (cells.corners[corner as usize] - to).norm() < ON_CUT)
    }

    /// The corners `corner` stands for.
    fn held_by(&self, corner: u32) -> Vec<u32> {
        self.holds
            .get(&corner)
            .cloned()
            .unwrap_or_else(|| vec![corner])
    }

    /// The faces at `corner` still standing.
    fn faces_at<'a>(&'a self, corner: u32) -> impl Iterator<Item = usize> + 'a {
        self.at
            .get(&corner)
            .into_iter()
            .flatten()
            .copied()
            .filter(|&face| !self.dropped[face])
    }

    /// Whether moving `gone` onto `kept` leaves every tile's surface as
    /// sound as it was: the edge between them is there, every tile's
    /// surface stays a surface (the corners it has beside both are those
    /// across the edge, and no edge runs beside both), and no face that
    /// moves turns over.
    fn sound(&self, cells: &Cells, gone: u32, kept: u32) -> bool {
        let faces = |corner: u32| self.faces_at(corner).map(|face| &cells.faces[face]);
        if !faces(gone).any(|face| face.corners.contains(&kept)) {
            return false;
        }
        let tiles: FxHashSet<TileId> = faces(gone)
            .chain(faces(kept))
            .flat_map(|face| [Some(face.behind), face.ahead])
            .flatten()
            .collect();
        let pinches = tiles.into_iter().any(|tile| {
            let of_tile = |corner: u32| -> Vec<[u32; 3]> {
                faces(corner).filter_map(|face| face.out_of(tile)).collect()
            };
            pinched(&of_tile(gone), &of_tile(kept), gone, kept)
        });
        if pinches {
            return false;
        }
        faces(gone)
            .filter(|face| !face.corners.contains(&kept))
            .all(|face| {
                let moved = face.corners.map(|c| if c == gone { kept } else { c });
                cells.doubled_area(moved).dot(&face.normal) > 0.0
            })
    }

    /// Moves `gone` onto `kept`: the faces with both are dropped, having no
    /// area left, and the rest at `gone` are at `kept` instead.
    fn collapse(&mut self, faces: &mut [Face], gone: u32, kept: u32) {
        let at_gone: Vec<usize> = self.faces_at(gone).collect();
        for index in at_gone {
            let face = &mut faces[index];
            if face.corners.contains(&kept) {
                self.dropped[index] = true;
            } else {
                for corner in &mut face.corners {
                    if *corner == gone {
                        *corner = kept;
                    }
                }
                self.at.entry(kept).or_default().push(index);
            }
        }
        self.at.remove(&gone);
        let mut holds = self.held_by(kept);
        holds.extend(self.held_by(gone));
        self.holds.remove(&gone);
        self.holds.insert(kept, holds);
    }

    /// Takes the dropped faces out.
    fn finish(self, faces: &mut Vec<Face>) {
        let mut index = 0;
        faces.retain(|_| {
            index += 1;
            !self.dropped[index - 1]
        });
    }
}

/// Whether collapsing the edge between `a` and `b` would pinch the surface
/// whose triangles at them are `at_a` and `at_b`: a corner beside both that
/// is not across the edge from it, or an edge beside both. Either would
/// leave two parts of the surface meeting at one corner or one edge.
fn pinched(at_a: &[[u32; 3]], at_b: &[[u32; 3]], a: u32, b: u32) -> bool {
    let beside = |triangles: &[[u32; 3]], corner: u32| -> FxHashSet<u32> {
        triangles
            .iter()
            .flatten()
            .copied()
            .filter(|&other| other != corner && other != a && other != b)
            .collect()
    };
    let across: FxHashSet<u32> = at_a
        .iter()
        .filter(|triangle| triangle.contains(&b))
        .flatten()
        .copied()
        .filter(|&corner| corner != a && corner != b)
        .collect();
    let both: FxHashSet<u32> = beside(at_a, a)
        .intersection(&beside(at_b, b))
        .copied()
        .collect();
    if both != across {
        return true;
    }
    let far_edge = |triangle: &[u32; 3], corner: u32| -> Option<(u32, u32)> {
        if triangle.contains(&a) && triangle.contains(&b) {
            return None;
        }
        let [x, y] = {
            let mut rest = triangle.iter().copied().filter(|&c| c != corner);
            [rest.next()?, rest.next()?]
        };
        Some((x.min(y), x.max(y)))
    };
    let edges_a: FxHashSet<(u32, u32)> = at_a.iter().filter_map(|t| far_edge(t, a)).collect();
    at_b.iter()
        .filter_map(|t| far_edge(t, b))
        .any(|edge| edges_a.contains(&edge))
}

#[cfg(test)]
mod tests {
    use nalgebra::{Point3, Vector3};

    use super::*;
    use crate::collision::hull_split::Plane;
    use crate::collision::Facet;

    /// A pyramid with its apex 2 mm over z = 0 and its base a metre below,
    /// two corners of the base half a millimetre apart: z = 0 crosses the
    /// edges up to them about a micrometre apart.
    fn pyramid() -> Cells {
        let base = [
            (1.0, 0.0),
            (1.0, 0.0005),
            (0.0, 1.0),
            (-1.0, 0.0),
            (0.0, -1.0),
        ];
        let mut corners: Vec<Point3<f32>> =
            base.iter().map(|&(x, y)| Point3::new(x, y, -1.0)).collect();
        corners.push(Point3::new(0.0, 0.0, 0.002));
        let apex = 5;
        let mut triangles: Vec<[u32; 3]> = (0..5).map(|k| [k, (k + 1) % 5, apex]).collect();
        triangles.extend([[0, 4, 3], [0, 3, 2], [0, 2, 1]]);
        let faces = triangles
            .into_iter()
            .map(|of| {
                let Facet { corners, normal } = Facet::by_corners(&corners, of);
                Face {
                    corners,
                    normal,
                    behind: TileId(0),
                    ahead: None,
                }
            })
            .collect();
        Cells { corners, faces }
    }

    fn edge_lengths_on_cut(cells: &Cells, ahead: &[f32]) -> Vec<f32> {
        cells
            .faces
            .iter()
            .flat_map(|face| edges(face.corners))
            .filter(|&(a, b)| ahead[a as usize] == 0.0 && ahead[b as usize] == 0.0)
            .map(|(a, b)| (cells.corners[a as usize] - cells.corners[b as usize]).norm())
            .collect()
    }

    fn open(cells: &Cells) -> usize {
        let triangles: Vec<[u32; 3]> = cells.faces.iter().map(|face| face.corners).collect();
        super::super::cells::open_edges(&triangles).len()
    }

    #[test]
    fn crossings_nearer_each_other_than_on_cut_are_welded_and_the_surface_stays_closed() {
        let mut cells = pyramid();
        let plane = Plane::through(Vector3::zeros(), Vector3::z());
        let ahead = cells.split_along(TileId(0), &plane);
        let lengths = edge_lengths_on_cut(&cells, &ahead);
        assert_eq!(
            lengths.len(),
            2 * 4,
            "four edges round the cut, each in two faces"
        );
        assert!(
            lengths.iter().all(|&length| length >= ON_CUT),
            "{lengths:?}"
        );
        assert_eq!(open(&cells), 0);
        for face in &cells.faces {
            assert!(cells.doubled_area(face.corners).dot(&face.normal) > 0.0);
        }
    }

    /// Welding the only three crossings round a tetrahedron's apex would
    /// leave no surface there: the edge is left short.
    #[test]
    fn an_edge_whose_welding_would_pinch_the_surface_is_left() {
        let corners = vec![
            Point3::new(1.0, 0.0, -1.0),
            Point3::new(1.0, 0.0005, -1.0),
            Point3::new(-1.0, 0.0, -1.0),
            Point3::new(0.0, 0.0, 0.002),
        ];
        let triangles = [[0, 1, 3], [1, 2, 3], [2, 0, 3], [0, 2, 1]];
        let faces = triangles
            .into_iter()
            .map(|of| {
                let Facet { corners, normal } = Facet::by_corners(&corners, of);
                Face {
                    corners,
                    normal,
                    behind: TileId(0),
                    ahead: None,
                }
            })
            .collect();
        let mut cells = Cells { corners, faces };
        let ahead = cells.split_along(TileId(0), &Plane::through(Vector3::zeros(), Vector3::z()));
        let lengths = edge_lengths_on_cut(&cells, &ahead);
        assert!(lengths.iter().any(|&length| length < ON_CUT), "{lengths:?}");
        assert_eq!(open(&cells), 0);
    }
}
