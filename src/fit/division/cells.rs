//! A solid in cells: the triangles of its skin and of the walls between its
//! tiles, all sharing one list of corners.
//!
//! Wherever an edge is split, every face along it is split there, whichever
//! tile it is of. So two faces that meet always meet along a whole edge of
//! both, and what lies across any edge is found by its two corners.

use nalgebra::{Point3, Vector3};
use rustc_hash::FxHashMap;

use crate::collision::hull_split::Plane;
use crate::collision::Facet;

/// How near a cut a corner is taken to lie on it, m. Cut as near as that, a
/// triangle would leave a sliver; the tiles meet at the corner instead, off
/// the plane by no more. Likewise two corners a cut leaves this near each
/// other are welded into one (`weld`), where that leaves the surface sound. So a wall reaches this far past its cut, and whatever
/// is to clear it stands further in from the cut than this.
pub const ON_CUT: f32 = 1e-3;

/// One tile of a division.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct TileId(pub(super) usize);

/// A triangle of the skin, or of a wall between two tiles.
#[derive(Debug, Clone, Copy)]
pub(super) struct Face {
    /// Its corners, wound to face out of the tile behind it.
    pub corners: [u32; 3],
    /// Its unit normal, out of the tile behind it: that of the face of the
    /// whole it was cut from, or of the cut it is a wall on. Its corners say
    /// so only to within [`ON_CUT`], which for a sliver is not at all.
    pub normal: Vector3<f32>,
    /// The tile behind it.
    pub behind: TileId,
    /// The tile it faces into, for a wall.
    pub ahead: Option<TileId>,
}

impl Face {
    /// Its corners wound to face out of `tile`, if it bounds it.
    pub fn out_of(&self, tile: TileId) -> Option<[u32; 3]> {
        self.facet_of(tile).map(|facet| facet.corners)
    }

    /// Itself as a facet of `tile`, facing out of it, if it bounds it.
    pub fn facet_of(&self, tile: TileId) -> Option<Facet> {
        if self.behind == tile {
            Some(Facet {
                corners: self.corners,
                normal: self.normal,
            })
        } else if self.ahead == Some(tile) {
            Some(Facet {
                corners: turned(self.corners),
                normal: -self.normal,
            })
        } else {
            None
        }
    }

    /// The same face, of `new` where it was of `old`.
    pub fn handed_over(mut self, old: TileId, new: TileId) -> Self {
        if self.behind == old {
            self.behind = new;
        } else if self.ahead == Some(old) {
            self.ahead = Some(new);
        }
        self
    }
}

/// `corners` wound the other way.
fn turned([a, b, c]: [u32; 3]) -> [u32; 3] {
    [a, c, b]
}

/// The three directed edges of a triangle.
pub(super) fn edges([a, b, c]: [u32; 3]) -> [(u32, u32); 3] {
    [(a, b), (b, c), (c, a)]
}

/// The directed edges of `triangles` that none of them runs along the other
/// way, in their order.
pub(super) fn open_edges(triangles: &[[u32; 3]]) -> Vec<(u32, u32)> {
    let mut unmatched: FxHashMap<(u32, u32), i32> = FxHashMap::default();
    for (from, to) in triangles.iter().flat_map(|&corners| edges(corners)) {
        *unmatched.entry((from, to)).or_default() += 1;
        *unmatched.entry((to, from)).or_default() -= 1;
    }
    triangles
        .iter()
        .flat_map(|&corners| edges(corners))
        .filter(|edge| {
            let left = unmatched.get_mut(edge);
            left.is_some_and(|left| {
                let open = *left > 0;
                *left -= 1;
                open
            })
        })
        .collect()
}

/// The faces of every tile, and their corners.
#[derive(Debug, Clone)]
pub(super) struct Cells {
    pub corners: Vec<Point3<f32>>,
    pub faces: Vec<Face>,
}

impl Cells {
    /// Splits `tile`'s faces where `plane` crosses them, and every other
    /// face along an edge so split, and welds the crossings nearer each
    /// other than [`ON_CUT`] (`weld`). Returns how far ahead of the plane
    /// each corner lies, 0 for one on it.
    pub fn split_along(&mut self, tile: TileId, plane: &Plane) -> Vec<f32> {
        let new = self.corners.len() as u32;
        let mut ahead: Vec<f32> = self
            .corners
            .iter()
            .map(|corner| {
                let ahead = plane.distance(corner.coords);
                if ahead.abs() <= ON_CUT {
                    0.0
                } else {
                    ahead
                }
            })
            .collect();
        let mut middles: FxHashMap<(u32, u32), u32> = FxHashMap::default();
        for face in &self.faces {
            for (a, b) in face.out_of(tile).into_iter().flat_map(edges) {
                let (a, b) = (a.min(b), a.max(b));
                let (from, to) = (ahead[a as usize], ahead[b as usize]);
                if from * to < 0.0 {
                    middles.entry((a, b)).or_insert_with(|| {
                        let [at, end] = [a, b].map(|corner| self.corners[corner as usize]);
                        self.corners.push(at + (end - at) * (from / (from - to)));
                        ahead.push(0.0);
                        self.corners.len() as u32 - 1
                    });
                }
            }
        }
        let faces = std::mem::take(&mut self.faces);
        for face in faces {
            self.push_split(face, &middles);
        }
        self.weld_along_cut(&ahead, new);
        ahead
    }

    /// Adds `face`, split at each of its edges that has a corner in
    /// `middles`: its longest such edge first, each part then likewise.
    fn push_split(&mut self, face: Face, middles: &FxHashMap<(u32, u32), u32>) {
        let length = |(a, b): (u32, u32)| {
            (self.corners[a as usize] - self.corners[b as usize]).norm_squared()
        };
        let split = edges(face.corners)
            .into_iter()
            .enumerate()
            .filter_map(|(k, edge)| {
                let middle = *middles.get(&(edge.0.min(edge.1), edge.0.max(edge.1)))?;
                Some((k, middle, length(edge)))
            })
            .max_by(|a, b| a.2.total_cmp(&b.2));
        let Some((k, middle, _)) = split else {
            self.faces.push(face);
            return;
        };
        let [from, to, opposite] = [0, 1, 2].map(|i| face.corners[(k + i) % 3]);
        for corners in [[from, middle, opposite], [middle, to, opposite]] {
            self.push_split(Face { corners, ..face }, middles);
        }
    }

    /// Twice the area of the triangle `corners`, along its normal.
    pub fn doubled_area(&self, corners: [u32; 3]) -> Vector3<f32> {
        let [a, b, c] = corners.map(|corner| self.corners[corner as usize]);
        (b - a).cross(&(c - a))
    }
}
