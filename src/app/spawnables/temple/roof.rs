//! The roof: two sloped panels leaning on each other at the ridge, carved
//! into tiles, with palmettes along their edges.
//!
//! ```text
//!            ❦             crowns: ochre palmettes, one at each end of the ridge
//!          ╱▔▔╲
//!        ╱▔│ │ ▔╲          pans: courses of flat tiles, each lapping the next
//!      ╱▔ │  │   ▔╲        covers: ribs over the joints between pans
//!   ❦╱▔  │   │     ▔╲❦     and one at each corner of the eaves
//!     ♣  ♣   ♣  ♣   ♣      antefixes: a small painted one over each triglyph
//! ```
//!
//! A panel collides as one slab. The tiles rise out of it and sink into it
//! by less than a collider may stray from its look. Each palmette is a stone
//! bonded to the panel.

use std::f32::consts::FRAC_PI_2;

use nalgebra::{Isometry3, Matrix3, Rotation3, UnitQuaternion, Vector2, Vector3};

use super::entablature::RELIEF;
use super::layout::{TempleLayout, ROOF_SLOPE};
use super::paint::{OCHRE, PAN};
use super::palmette::{palmette, Foot};
use super::piece::Stone;
use super::solid::Solid;
use crate::rendering::colour::Colour;

/// Half the gap between the panels at the ridge, m: two that share a face
/// would start out in contact all along it. They are drawn closed.
const RIDGE_GAP: f32 = 0.002;
/// How far the crowns' feet are off the ridge, m: a crown is the one
/// panel's, and bears on nothing of the other's.
const OFF_RIDGE: f32 = 0.004;
/// Half the width of a crown's foot, m: as wide as the slope falls away
/// under it by less than a collider may stray.
const CROWN_FOOT: f32 = 0.07;

/// Lengths as shares of the columns' height: a course of pans down the
/// slope, half a cover's width, half the ridge cap's.
const COURSE: f32 = 0.11;
const COVER: f32 = 0.013;
const RIDGE_CAP: f32 = 0.022;
/// Heights of the palmettes, likewise.
const CROWN: f32 = 0.12;
const CORNER: f32 = 0.075;
const ANTEFIX: f32 = 0.065;

/// The slope of one panel, and where on it things go.
struct Slope<'a> {
    lay: &'a TempleLayout,
    /// Which side of the ridge: 1 or -1.
    side: f32,
    /// How much longer the slope is than its run.
    lean: f32,
    /// Its length from ridge to eave, along the top, m.
    length: f32,
    /// Half its length along the ridge, m.
    half: f32,
}

impl<'a> Slope<'a> {
    fn new(lay: &'a TempleLayout, side: f32) -> Self {
        let lean = (1.0 + ROOF_SLOPE * ROOF_SLOPE).sqrt();
        let run = lay.eave_dist() + lay.roof_out + lay.roof_t * ROOF_SLOPE / lean;
        Self {
            lay,
            side,
            lean,
            length: run * lean,
            half: lay.half_l + lay.beam_depth + lay.cornice_out + lay.roof_out,
        }
    }

    /// The slab `down` to its top, its upright face `from` the ridge.
    fn slab(&self, from: f32, down: f32) -> Solid {
        let lay = self.lay;
        let eave = lay.eave_dist() + lay.roof_out;
        let under = |x: f32| lay.pediment_h - ROOF_SLOPE * x;
        let thick = lay.roof_t - down;
        let square = Vector2::new(ROOF_SLOPE, 1.0) / self.lean * thick;
        let foot = Vector2::new(eave, under(eave));
        let profile = [
            Vector2::new(from, under(from)),
            foot,
            foot + square,
            Vector2::new(from, under(from) + thick * self.lean),
        ];
        let sided = profile.map(|p| Vector2::new(self.side * p.x, p.y));
        Solid::prism(&sided, -self.half, self.half)
    }

    /// How high the top of the ridge is.
    fn ridge(&self) -> f32 {
        self.lay.pediment_h + self.lay.roof_t * self.lean
    }

    /// The point of the top `down` it from the ridge and `along` it.
    fn point(&self, down: f32, along: f32) -> Vector3<f32> {
        let run = down / self.lean;
        Vector3::new(self.side * run, self.ridge() - ROOF_SLOPE * run, along)
    }

    /// The frame lying on the top at the ridge: y square out of it, z down
    /// it.
    fn frame(&self) -> Isometry3<f32> {
        let down = Vector3::new(self.side, -ROOF_SLOPE, 0.0) / self.lean;
        let out = Vector3::new(self.side * ROOF_SLOPE, 1.0, 0.0) / self.lean;
        let axes = Matrix3::from_columns(&[out.cross(&down), out, down]);
        let turn = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(axes));
        Isometry3::from_parts(self.point(0.0, 0.0).into(), turn)
    }

    /// A course of pans from `top` to `foot` down the slope: sunk where the
    /// course above laps it, level with the slab at its lower edge.
    fn course(&self, top: f32, foot: f32) -> Solid {
        let sunk = -RELIEF * Vector3::new(self.side * ROOF_SLOPE, 1.0, 0.0) / self.lean;
        let corners = [
            self.point(top, 0.0) + sunk,
            self.point(foot, 0.0) + sunk,
            self.point(foot, 0.0),
        ];
        Solid::prism(&corners.map(|c| c.xy()), -self.half, self.half)
    }

    /// The covers' middles along the ridge: one over every triglyph's, and
    /// one between.
    fn covers(&self) -> Vec<f32> {
        let gap = 0.25 * self.lay.spacing;
        let reach = self.half - COVER * self.lay.col_height;
        let beside = ((reach - self.lay.half_l) / gap).floor() as i32;
        let bays = (2.0 * self.lay.half_l / gap).round() as i32;
        (-beside..=bays + beside)
            .map(|cover| cover as f32 * gap - self.lay.half_l)
            .collect()
    }

    /// A cover down the slope, a low gable in section, `along` the ridge.
    fn cover(&self, along: f32) -> Solid {
        let half = COVER * self.lay.col_height;
        let section = [
            Vector2::new(half, -RELIEF),
            Vector2::new(0.7 * half, 0.4 * RELIEF),
            Vector2::new(0.0, RELIEF),
            Vector2::new(-0.7 * half, 0.4 * RELIEF),
            Vector2::new(-half, -RELIEF),
        ];
        let frame = self.frame();
        Solid::prism(&section, 0.0, self.length)
            .turned(frame.rotation)
            .moved(frame.translation.vector + Vector3::z() * along)
    }

    /// This panel's half of the cap along the ridge.
    fn cap(&self) -> Solid {
        let half = RIDGE_CAP * self.lay.col_height;
        let foot = self.point(half * self.lean, 0.0).xy();
        let ridge = Vector2::new(0.0, self.ridge());
        let up = Vector2::y();
        let section = [
            ridge - up * RELIEF,
            foot - up * RELIEF,
            foot + up * 0.4 * RELIEF,
            ridge + up * RELIEF,
        ];
        Solid::prism(&section, -self.half, self.half)
    }

    /// The panel, tiled.
    fn panel(&self) -> Stone {
        let courses = (self.length / (COURSE * self.lay.col_height))
            .round()
            .max(1.0);
        let edge = |course: f32| self.length * course / courses;
        let pans = (0..courses as usize).map(|i| self.course(edge(i as f32), edge(i as f32 + 1.0)));
        let pans = pans.map(|pan| (pan, PAN));
        let covers = self.covers().into_iter().map(|along| self.cover(along));
        let covers = covers
            .chain([self.cap()])
            .map(|cover| (cover, Colour::WHITE));
        pans.chain(covers).fold(
            Stone::new(&self.slab(RIDGE_GAP, 0.0)).drawn(&self.slab(0.0, RELIEF), Colour::WHITE),
            |panel, (tile, paint)| panel.drawn(&tile, paint),
        )
    }

    /// The palmettes over the triglyphs, facing out over the eave.
    fn antefixes(&self) -> Vec<Stone> {
        let height = ANTEFIX * self.lay.col_height;
        let foot = Foot {
            half: 0.2 * height,
            sunk: [RELIEF; 2],
        };
        let facing = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), self.side * FRAC_PI_2);
        let gap = 0.5 * self.lay.spacing;
        let count = (2.0 * self.lay.half_l / gap).round() as usize;
        (0..=count)
            .map(|i| {
                let along = i as f32 * gap - self.lay.half_l;
                let at = self.point(self.length - 0.15 * height, along);
                palmette(
                    height,
                    foot,
                    Colour::WHITE,
                    Isometry3::from_parts(at.into(), facing),
                )
            })
            .collect()
    }

    /// The ochre palmettes facing out over the ends: one on each corner of the
    /// eave, and the two on the ridge, which are the panel's to the east.
    fn crowns(&self) -> Vec<Stone> {
        let ends = |height: f32, foot: Foot, at: Vector3<f32>| {
            [-1.0, 1.0].map(|end| {
                let along = end * (self.half - 0.15 * height);
                let at = at + Vector3::z() * along;
                palmette(
                    height,
                    foot,
                    OCHRE,
                    Isometry3::translation(at.x, at.y, at.z),
                )
            })
        };
        let corner = CORNER * self.lay.col_height;
        let half = 0.2 * corner;
        // Let into the slope evenly, though it falls away under one side.
        let fall = self.side * ROOF_SLOPE * half;
        let foot = Foot {
            half,
            sunk: [RELIEF - fall, RELIEF + fall],
        };
        let mut crowns = Vec::from(ends(
            corner,
            foot,
            self.point(self.length - 2.0 * half, 0.0),
        ));
        if self.side > 0.0 {
            let foot = Foot {
                half: CROWN_FOOT,
                sunk: [0.0; 2],
            };
            let on = Vector3::new(0.0, self.ridge() + OFF_RIDGE, 0.0);
            crowns.extend(ends(CROWN * self.lay.col_height, foot, on));
        }
        crowns
    }
}

/// The panel on the `side` (1 or -1) of the ridge and the palmettes on it,
/// with y 0 at the foot of the gables and z along the ridge. It lies on the
/// gables' slopes and meets the other in an upright joint. It never cracks:
/// it is far too thin for its length to be cut as one hull.
pub(super) fn panel(lay: &TempleLayout, side: f32) -> Vec<Stone> {
    let slope = Slope::new(lay, side);
    let mut stones = vec![slope.panel()];
    stones.extend(slope.antefixes());
    stones.extend(slope.crowns());
    stones
}
