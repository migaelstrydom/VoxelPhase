//! A cell's square, and the lips where its water goes over an edge.
//!
//! ```text
//!   corner ●─────────● corner        the square ends along its lip, and the
//!          │         │               fall's curtain hangs from the lip's two
//!          │         │               ends and its middle
//!          ●────●────●  lip
//!          ┆    ┆    ┆  curtain
//!
//!   where the water goes over both edges at a corner, the corner is cut off
//!   halfway between their middles, and both lips end there: a lip running
//!   across the lattice is a staircase of such corners, and cut so it is
//!   straight
//! ```

use nalgebra::Vector2;
use smallvec::SmallVec;

use crate::water::drawn::DrawnFall;
use crate::water::falling::{along_edge, edge_ends};
use crate::water::field::Fall;
use crate::water::geometry::SpanIndex;

use super::curtain::Lip;
use super::field_mesher::Laying;
use super::hood::{CORNERS, WIDE};
use super::sources::VertexSource;

/// For each direction (an index into `ORTHOGONAL`), the corners of a square
/// at the two ends of its edge that way, in `edge_ends`' order.
pub(super) const EDGE_CORNERS: [[usize; 2]; 4] = [[1, 2], [3, 2], [0, 3], [0, 1]];

/// For each corner of a square, the directions of the two edges meeting
/// there: the one that comes to it going round the square, and the one that
/// leaves it.
const CORNER_EDGES: [[usize; 2]; 4] = [[2, 3], [3, 0], [0, 1], [1, 2]];

impl Laying<'_> {
    /// Lay the square of `cell` over its column (i, k), and hang the curtains
    /// of the water falling from it.
    pub(super) fn square(&mut self, (i, k): (i32, i32), cell: SpanIndex) {
        let corners = CORNERS.map(|(di, dk)| self.corner((i + di, k + dk), cell));
        let falls: [Option<DrawnFall>; 4] =
            std::array::from_fn(|direction| self.hood.drawn.fall(cell, direction).copied());
        // Only water still going over an edge shapes the surface there: a
        // spent fall's curtain hangs from where its water left. Nor does water
        // leaving by a slot down in its side, which goes from the slot and not
        // from the surface over it.
        let over = falls
            .map(|fall| fall.is_some_and(|fall| fall.fall.spent.is_none() && fall.off_the_top));
        if over == [false; 4] {
            self.polygon(&corners);
        }
        let middles: [Option<u32>; 4] = std::array::from_fn(|direction| {
            let [a, b] = EDGE_CORNERS[direction].map(|corner| corners[corner]);
            over[direction].then(|| self.between(a, b))
        });
        let cuts: [Option<u32>; 4] = std::array::from_fn(|corner| {
            let [before, after] = CORNER_EDGES[corner];
            Some(self.between(middles[before]?, middles[after]?))
        });
        let outline: [u32; 4] =
            std::array::from_fn(|corner| cuts[corner].unwrap_or(corners[corner]));
        // Each lip runs straight from end to end, with its middle halfway, as
        // its curtain hangs.
        let lips: [Option<[u32; 3]>; 4] = std::array::from_fn(|direction| {
            let middle = middles[direction]?;
            let [a, b] = EDGE_CORNERS[direction];
            let whole = cuts[a].is_none() && cuts[b].is_none();
            let (start, end) = (outline[a], outline[b]);
            let middle = if whole {
                middle
            } else {
                self.between(start, end)
            };
            Some([start, middle, end])
        });
        if over != [false; 4] {
            self.square_with_lips(outline, lips);
        }
        for (fall, lip) in falls.iter().zip(lips) {
            if let Some(DrawnFall { fall, .. }) = fall {
                let lip = lip.map(|lip| self.carried_out(fall, lip));
                self.hang(fall, lip);
            }
        }
    }

    /// Lay a square with the `outline` of its corners and the middle of each
    /// of its `lips` along it.
    fn square_with_lips(&mut self, outline: [u32; 4], lips: [Option<[u32; 3]>; 4]) {
        let mut ring: SmallVec<[u32; 8]> = SmallVec::new();
        let mut first = 0;
        for corner in 0..4 {
            ring.push(outline[corner]);
            let [_, leaving] = CORNER_EDGES[corner];
            if let Some([_, middle, _]) = lips[leaving] {
                first = ring.len();
                ring.push(middle);
            }
        }
        // Fanned from a lip's middle, no triangle is folded flat.
        ring.rotate_left(first);
        self.polygon(&ring);
    }

    /// Where the curtain of `fall` hangs from: the surface's vertices along its
    /// lip, `lip`, or, where the lip really ends elsewhere (`end_offset`: the
    /// column below carries the ledge on past the cell's edge, or the lip cuts
    /// an inner corner), others carried out there, with the surface laid out to
    /// them.
    fn carried_out(&mut self, fall: &Fall, lip: [u32; 3]) -> Lip<u32> {
        let ends = [0, 1].map(|end| {
            let beside = self.hood.drawn.beside(self.hood.field, fall, end);
            end_offset(fall, end, beside)
        });
        // The middle stays halfway, so the lip still runs straight.
        let offsets = [ends[0], 0.5 * (ends[0] + ends[1]), ends[1]];
        let out: [u32; 3] = std::array::from_fn(|i| {
            if offsets[i] == Vector2::zeros() {
                return lip[i];
            }
            let xz = self.mesh.vertices[lip[i] as usize].xz + offsets[i];
            self.vertex(xz, VertexSource::Carried(lip[i]))
        });
        // Triangles whose corners did not move have no area and are left out.
        for triangle in [
            [lip[0], out[0], out[1]],
            [lip[0], out[1], lip[1]],
            [lip[1], out[1], out[2]],
            [lip[1], out[2], lip[2]],
        ] {
            self.face_up(triangle);
        }
        Lip {
            top: out,
            edge: [lip[0], lip[2]],
        }
    }
}

/// How far from the end `end` of its cell's edge the lip of `fall` really
/// ends, level, m, running on there into the fall `beside` it: out past
/// the edge as far as the ledge runs, the mean of the two where they go
/// over the same way, so both hang from one point; round an inner corner,
/// halfway across it to the middle of the other fall's edge, so the lip
/// cuts the corner as a square's outer one is cut and a lip running
/// across the lattice has no notch at each step of its staircase; round
/// an outer corner, nowhere, since its end is the cut already.
fn end_offset(fall: &Fall, end: usize, beside: Option<(&Fall, usize)>) -> Vector2<f32> {
    let reach = match beside {
        None => fall.reach[end],
        Some((other, meets)) if other.direction == fall.direction => {
            0.5 * (fall.reach[end] + other.reach[meets])
        }
        Some((other, _)) if other.from != fall.from => {
            let along = along_edge(fall.step(), edge_ends(fall.step())[end]);
            let along = Vector2::new(along.di as f32, along.dk as f32);
            return (fall.face() - along) * (0.25 * WIDE);
        }
        Some(_) => 0.0,
    };
    fall.face() * (reach * WIDE)
}
