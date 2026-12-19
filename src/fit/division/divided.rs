//! The division itself: cutting tiles off, and the surface each collides as.

use nalgebra::{Point3, Vector3};
use rustc_hash::FxHashSet;

use super::cells::{open_edges, Cells, Face, TileId};
use super::close::{close, Unclosed};
use crate::collision::hull_split::Plane;
use crate::collision::{Facet, SurfaceId, TriangleSurface};
use crate::fit::corners::compacted;
use crate::fit::ReducedSurface;
use crate::geometry::Together;

/// A closed surface divided into tiles.
#[derive(Debug, Clone)]
pub struct Division {
    cells: Cells,
    /// How many tiles it is in.
    tiles: usize,
}

impl Division {
    /// The tile a surface is before it is cut.
    pub const WHOLE: TileId = TileId(0);

    /// `whole` as one tile, or `None` if it has a hole in it, however small:
    /// a surface that is not closed has no inside to divide, and the edge of
    /// the hole could not be told from a cut's.
    pub fn of(whole: &ReducedSurface) -> Option<Self> {
        if !open_edges(whole.indices()).is_empty() {
            return None;
        }
        let corners = whole.vertices().to_vec();
        let faces = whole
            .indices()
            .iter()
            .map(|&of| {
                let Facet { corners, normal } = Facet::by_corners(&corners, of);
                Face {
                    corners,
                    normal,
                    behind: Self::WHOLE,
                    ahead: None,
                }
            })
            .collect();
        Some(Self {
            cells: Cells { corners, faces },
            tiles: 1,
        })
    }

    /// How many tiles it is in, those with nothing to them included.
    pub fn len(&self) -> usize {
        self.tiles
    }

    /// Whether `tile` has no faces: a cut took all there was of it.
    pub fn is_empty(&self, tile: TileId) -> bool {
        self.cells
            .faces
            .iter()
            .all(|face| face.out_of(tile).is_none())
    }

    /// Cuts `tile` along `plane`. What lies ahead falls into pieces that each
    /// hang together there, and `takes` says of each, by its corners, whether
    /// it is cut off: those that are become the tile returned, and `tile`
    /// keeps the rest. As `fracture::sever_look` cuts a look; taking all of
    /// them, as `fracture::split_look` does.
    ///
    /// `None` if none is taken, and [`Unclosed`] if no wall could be laid over
    /// the cut. Either way there is no new tile and every tile has the
    /// surface it had, but in more triangles: those the plane crosses stay
    /// split along it.
    pub fn cut_off(
        &mut self,
        tile: TileId,
        plane: &Plane,
        takes: impl Fn(&[Vector3<f32>]) -> bool,
    ) -> Result<Option<TileId>, Unclosed> {
        let ahead = self.cells.split_along(tile, plane);
        let pieces = self.pieces_ahead(tile, plane, &ahead);
        let off = TileId(self.tiles);
        let mut taken = Vec::new();
        for piece in pieces {
            let mut corners: Vec<u32> = piece
                .iter()
                .flat_map(|&face| self.cells.faces[face].corners)
                .collect();
            corners.sort_unstable();
            corners.dedup();
            let at: Vec<Vector3<f32>> = corners
                .iter()
                .map(|&corner| self.cells.corners[corner as usize].coords)
                .collect();
            if takes(&at) {
                taken.extend(piece);
            }
        }
        if taken.is_empty() {
            return Ok(None);
        }
        // The tile was closed, so what is taken is open only along the cut,
        // and its edge there runs round the hole in the rest the way the wall
        // over that hole does.
        let skin: Vec<[u32; 3]> = taken
            .iter()
            .filter_map(|&face| self.cells.faces[face].out_of(tile))
            .collect();
        let wall = close(&open_edges(&skin), &self.cells.corners, plane.normal)?;
        self.tiles += 1;
        for face in taken {
            let face = &mut self.cells.faces[face];
            *face = face.handed_over(tile, off);
        }
        self.cells
            .faces
            .extend(wall.into_iter().map(|corners| Face {
                corners,
                normal: plane.normal,
                behind: tile,
                ahead: Some(off),
            }));
        Ok(Some(off))
    }

    /// `tile`'s faces ahead of `plane`, by index, in the pieces that hang
    /// together there, `ahead` being how far ahead of it each corner is.
    fn pieces_ahead(&self, tile: TileId, plane: &Plane, ahead: &[f32]) -> Vec<Vec<usize>> {
        let is_ahead = |corners: [u32; 3]| {
            let furthest = corners
                .map(|corner| ahead[corner as usize])
                .into_iter()
                .max_by(|a, b| a.abs().total_cmp(&b.abs()))
                .unwrap_or(0.0);
            // A face lying in the plane has its tile's stone behind it.
            furthest > 0.0
                || (furthest == 0.0 && self.cells.doubled_area(corners).dot(&plane.normal) < 0.0)
        };
        let mut hanging = Together::new(self.cells.corners.len());
        let mut found: Vec<(usize, u32)> = Vec::new();
        for (index, face) in self.cells.faces.iter().enumerate() {
            let Some([a, b, c]) = face.out_of(tile).filter(|&corners| is_ahead(corners)) else {
                continue;
            };
            hanging.join(a as usize, b as usize);
            hanging.join(b as usize, c as usize);
            found.push((index, a));
        }
        let mut pieces: Vec<(usize, Vec<usize>)> = Vec::new();
        for (face, corner) in found {
            let name = hanging.piece(corner as usize);
            match pieces.iter_mut().find(|(piece, _)| *piece == name) {
                Some((_, faces)) => faces.push(face),
                None => pieces.push((name, vec![face])),
            }
        }
        pieces.into_iter().map(|(_, faces)| faces).collect()
    }

    /// The tiles that meet `tile` along a face, an edge or a
    /// corner, lowest first, wherever they are now: a division knows how its
    /// tiles lie and not which have left. When `tile` leaves, those of them
    /// still there have their surfaces made anew.
    pub fn neighbours(&self, tile: TileId) -> Vec<TileId> {
        let corners: FxHashSet<u32> = self
            .cells
            .faces
            .iter()
            .filter_map(|face| face.out_of(tile))
            .flatten()
            .collect();
        let mut met: Vec<TileId> = self
            .cells
            .faces
            .iter()
            .filter(|face| face.corners.iter().any(|corner| corners.contains(corner)))
            .flat_map(|face| [Some(face.behind), face.ahead])
            .flatten()
            .filter(|&other| other != tile)
            .collect();
        met.sort_unstable();
        met.dedup();
        met
    }

    /// What `tile` collides as with those that `left` names gone: its skin
    /// and its walls towards them, bordered by the faces its neighbours still
    /// there meet it with; about `origin`, made of `surface`.
    ///
    /// When a tile leaves, the surfaces of its [`neighbours`](Self::neighbours)
    /// are asked for again with it among those gone: each drops what it
    /// referred to of it and gains the wall that faced it.
    pub fn surface(
        &self,
        tile: TileId,
        left: impl Fn(TileId) -> bool,
        origin: Point3<f32>,
        surface: SurfaceId,
    ) -> TriangleSurface {
        // Each face in the open, wound out of the one tile there that it
        // bounds.
        let there = |other: TileId| other == tile || !left(other);
        let open = |face: &Face| {
            let of = match face.ahead {
                None => there(face.behind).then_some(face.behind),
                Some(ahead) => match (there(face.behind), there(ahead)) {
                    (true, false) => Some(face.behind),
                    (false, true) => Some(ahead),
                    (true, true) | (false, false) => None,
                },
            }?;
            Some((of, face.facet_of(of)?))
        };
        let (own, others): (Vec<_>, Vec<_>) = self
            .cells
            .faces
            .iter()
            .filter_map(open)
            .partition(|(of, _)| *of == tile);
        let corners: Vec<[u32; 3]> = own.iter().map(|(_, facet)| facet.corners).collect();
        let border: FxHashSet<u32> = open_edges(&corners)
            .into_iter()
            .flat_map(|(from, to)| [from, to])
            .collect();
        let bordering = others
            .into_iter()
            .filter(|(_, facet)| facet.corners.iter().any(|corner| border.contains(corner)));
        let count = own.len();
        let all = own.into_iter().chain(bordering);
        let (corners, normals): (Vec<_>, Vec<_>) =
            all.map(|(_, facet)| (facet.corners, facet.normal)).unzip();
        let (mut vertices, corners) = compacted(&self.cells.corners, &corners);
        for vertex in &mut vertices {
            *vertex -= origin.coords;
        }
        let facets: Vec<Facet> = corners
            .into_iter()
            .zip(normals)
            .map(|(corners, normal)| Facet { corners, normal })
            .collect();
        TriangleSurface::bordered(&vertices, &facets[..count], &facets[count..], surface)
    }
}
