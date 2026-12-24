//! The entablature: the beams the columns carry, each a wall with a cornice
//! on it.
//!
//! ```text
//!    ______________________________  crown ┐
//!   |______________________________|       ├ cornice: a stone of its own,
//!      ▔▔  mutules  ▔▔   ▔▔   ▔▔           ┘ standing out over the wall
//!     |‖‖‖|      |‖‖‖|      |‖‖‖|    frieze: triglyphs, metopes between ┐
//!     |===========================|  taenia                             ├ wall
//!     |          ▔▔▔ regula       |  architrave                         ┘
//! ```
//!
//! A beam is described with its foot at y 0, the columns' row along x and
//! what faces out of the temple toward +z. The wall collides as the box its
//! architrave is: what is carved into it or stands out of it does so by less
//! than the 2 cm a collider may stray from its look.

use nalgebra::{Isometry3, UnitQuaternion, Vector2, Vector3};

use super::layout::TempleLayout;
use super::paint::{LAPIS, OCHRE, ROSE};
use super::piece::bare;
use crate::app::spawnables::masonry::{Solid, Stone};
use crate::rendering::colour::Colour;

/// The furthest carving goes into or out of a stone's collider, m.
pub(super) const RELIEF: f32 = 0.018;
/// How far a moulding flares, m: at a corner it does so both ways at once.
const FLARE: f32 = 0.013;
/// How far a triglyph's face stands out past the architrave's, m.
const TRIGLYPH_PROUD: f32 = 0.014;
/// How far a painted ground stands out of the stone it is on, m.
pub(super) const PAINTED: f32 = 0.004;
/// How much of a triglyph its plain head is, by height.
const HEAD: f32 = 0.12;
/// How far a shank's edges are cut back, as a share of the shank's width.
const GLYPH: f32 = 0.28;
/// Heights of the taenia, and of a regula under it, as shares of the
/// architrave's.
const TAENIA: f32 = 0.1;
const REGULA: f32 = 0.07;
/// How much of the cornice's height its crown is.
const CROWN: f32 = 0.38;
/// How much of the cornice's overhang a mutule covers.
const MUTULE: f32 = 0.72;

/// A beam's length and what it meets at its ends.
#[derive(Clone, Copy)]
pub(super) struct Run {
    /// Half its wall's length, m.
    pub half: f32,
    /// How many triglyphs it shows, the outer two flush with its ends.
    pub triglyphs: u32,
    /// Whether its ends are the temple's corners, carved as its face is and
    /// with the cornice standing out over them. A beam between two others
    /// has plain ends.
    pub corners: bool,
}

impl Run {
    /// Where along it the middles of its triglyphs, `width` wide, are.
    fn stations(&self, width: f32) -> Vec<f32> {
        if self.triglyphs < 2 {
            return vec![0.0];
        }
        let reach = self.half - width / 2.0;
        let gap = 2.0 * reach / (self.triglyphs - 1) as f32;
        (0..self.triglyphs)
            .map(|i| i as f32 * gap - reach)
            .collect()
    }
}

/// Where something carved on a face goes: from a frame with x along the
/// face, y up from the beam's foot and z out of the wall's plane.
type Face = Isometry3<f32>;

/// The two stones of a beam over `run`: its wall, and the cornice on it.
pub(super) fn beam(lay: &TempleLayout, run: Run) -> Vec<Stone> {
    let depth = lay.beam_depth;
    // A layer of the beam, standing `out` past the wall's faces that look
    // out of the temple.
    let layer = |bottom: f32, top: f32, out: f32| {
        let ends = run.half + if run.corners { out } else { 0.0 };
        Solid::block(
            Vector3::new(-ends, bottom, -depth),
            Vector3::new(ends, top, depth + out),
        )
    };
    // A moulding round the same faces, flaring from flush with a layer
    // `out` to stand proud of it: a square ledge this shallow would throw a
    // shadow too thin for the shadow map to draw whole. It begins at `back`.
    let moulding = |bottom: f32, top: f32, back: f32, out: f32, proud: f32| {
        let ends = run.half + if run.corners { out } else { 0.0 };
        let flare = if run.corners { proud } else { 0.0 };
        Solid::flared(
            Vector3::new(-ends, bottom, back),
            Vector3::new(ends, top, depth + out),
            Vector2::new(flare, proud),
        )
    };
    let architrave = lay.architrave_h;
    let frieze_top = architrave + lay.frieze_h;
    let top = frieze_top + lay.cornice_h;
    let taenia = architrave * (1.0 - TAENIA);

    // Inside the temple a moulding stays under the stone's plain face.
    let inside = PAINTED - depth;
    // A beam's plain end shows the stone, not the paint: there the band is
    // only as thick as it is painted on the face.
    let band = if run.corners { inside } else { depth - PAINTED };

    let mut wall = bare(&layer(0.0, frieze_top, 0.0))
        .drawn(&layer(0.0, taenia, 0.0), Colour::WHITE)
        .drawn(&layer(taenia, architrave, -PAINTED), Colour::WHITE)
        .drawn(&moulding(taenia, architrave, band, 0.0, FLARE), OCHRE)
        .drawn(&layer(architrave, frieze_top, -RELIEF), Colour::WHITE)
        .cracking();
    let crown = top - CROWN * lay.cornice_h;
    let out = lay.cornice_out;
    let mut cornice = bare(&layer(frieze_top, top, out))
        .drawn(&layer(frieze_top, crown, out), Colour::WHITE)
        .drawn(&moulding(crown, top, inside, out, FLARE), Colour::WHITE)
        .cracking();

    for (face, half) in faces(lay, run) {
        wall = wall.drawn(&placed(metopes(lay, half), &face, 0.0), ROSE);
    }
    for (face, along) in carved_at(lay, run) {
        for (solid, paint) in triglyph(lay) {
            wall = wall.drawn(&placed(solid, &face, along), paint);
        }
        cornice = cornice.drawn(&placed(mutule(lay), &face, along), LAPIS);
    }
    vec![wall, cornice]
}

/// The faces of a beam that look out of the temple: each, and half its
/// length.
fn faces(lay: &TempleLayout, run: Run) -> Vec<(Face, f32)> {
    let mut faces = vec![(Face::translation(0.0, 0.0, lay.beam_depth), run.half)];
    if run.corners {
        faces.extend([-1.0_f32, 1.0].map(|side| {
            let turn =
                UnitQuaternion::from_axis_angle(&Vector3::y_axis(), side * 90_f32.to_radians());
            let middle = Vector3::new(side * run.half, 0.0, 0.0);
            (Face::from_parts(middle.into(), turn), lay.beam_depth)
        }));
    }
    faces
}

/// Every triglyph's place: its face, and how far along it.
fn carved_at(lay: &TempleLayout, run: Run) -> Vec<(Face, f32)> {
    let mut faces = faces(lay, run).into_iter();
    let front = faces.next().into_iter().flat_map(|(face, _)| {
        run.stations(lay.triglyph_w)
            .into_iter()
            .map(move |along| (face, along))
    });
    // One on each end, at the temple's corner; the beam that meets this one
    // there begins with the next.
    let ends = faces
        .zip([1.0, -1.0])
        .map(|((face, half), toward)| (face, toward * (half - lay.triglyph_w / 2.0)));
    front.chain(ends).collect()
}

/// The painted ground of the frieze on a face `half` long each way, which
/// shows between the triglyphs.
fn metopes(lay: &TempleLayout, half: f32) -> Solid {
    let foot = lay.architrave_h;
    Solid::block(
        Vector3::new(RELIEF - half, foot, -RELIEF),
        Vector3::new(half - RELIEF, foot + lay.frieze_h, PAINTED - RELIEF),
    )
}

fn placed(solid: Solid, face: &Face, along: f32) -> Solid {
    solid
        .moved(Vector3::x() * along)
        .turned(face.rotation)
        .moved(face.translation.vector)
}

/// A triglyph's solids on a face: three shanks with their edges cut back,
/// so that a groove lies between each two, their ground, the head over them,
/// and the regula under the taenia below.
fn triglyph(lay: &TempleLayout) -> Vec<(Solid, Colour)> {
    let half = lay.triglyph_w / 2.0;
    let foot = lay.architrave_h;
    let top = foot + lay.frieze_h;
    let head = top - HEAD * lay.frieze_h;
    let shank = lay.triglyph_w / 3.0;
    let cut = GLYPH * shank;
    // Drawn out along z, then stood up: the profile's -y is out of the wall.
    let upright = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), -90_f32.to_radians());
    let shanks = (0..3).map(|i| {
        let left = i as f32 * shank - half;
        let profile = [
            Vector2::new(left, RELIEF),
            Vector2::new(left + shank, RELIEF),
            Vector2::new(left + shank - cut, -TRIGLYPH_PROUD),
            Vector2::new(left + cut, -TRIGLYPH_PROUD),
        ];
        Solid::prism(&profile, foot, head).turned(upright)
    });
    let slab = |bottom: f32, top: f32, back: f32, front: f32| {
        Solid::block(
            Vector3::new(-half, bottom, back),
            Vector3::new(half, top, front),
        )
    };
    let under = foot * (1.0 - TAENIA);
    shanks
        .chain([
            // Behind the shanks, over the metopes' ground: what shows in the
            // grooves.
            slab(foot, head, -RELIEF, 2.0 * PAINTED - RELIEF),
            // In front of that ground, whose top shows with the cornice gone.
            slab(head, top, PAINTED - RELIEF, TRIGLYPH_PROUD),
            slab(under - REGULA * foot, under, 0.0, TRIGLYPH_PROUD),
        ])
        .map(|solid| (solid, LAPIS))
        .collect()
}

/// The slab hanging under the cornice over a triglyph.
fn mutule(lay: &TempleLayout) -> Solid {
    let half = lay.triglyph_w / 2.0;
    let under = lay.architrave_h + lay.frieze_h;
    let clear = 0.5 * (1.0 - MUTULE) * lay.cornice_out;
    Solid::block(
        Vector3::new(-half, under - RELIEF, clear),
        Vector3::new(half, under, lay.cornice_out - clear),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_runs_outer_triglyphs_are_flush_with_its_ends_and_evenly_apart() {
        let run = Run {
            half: 3.0,
            triglyphs: 7,
            corners: true,
        };
        let stations = run.stations(0.4);
        assert_eq!(stations.len(), 7);
        assert!((stations[0] + 2.8).abs() < 1e-5 && (stations[6] - 2.8).abs() < 1e-5);
        for pair in stations.windows(2) {
            assert!((pair[1] - pair[0] - 5.6 / 6.0).abs() < 1e-5);
        }
    }
}
