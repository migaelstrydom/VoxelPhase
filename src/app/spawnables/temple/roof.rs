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
//! A panel is a few slabs side by side along the ridge, drawn as one until
//! it lands hard and they part at their joints:
//!
//! ```text
//!   ridge ─────────────────────
//!        │     ╱      ╲     ╱  │      joints: slanting, each meeting the
//!        │    ╱        ╲   ╱   │      eave between two antefixes
//!   eave ─♣──♣──♣──♣──♣──♣──♣──
//! ```
//!
//! The tiles rise out of the slabs and sink into them by less than a collider
//! may stray from its look. Each palmette is a stone bonded to the slab it
//! stands on.

use std::f32::consts::FRAC_PI_2;

use nalgebra::{Isometry3, Matrix3, Rotation3, UnitQuaternion, Vector2, Vector3};

use super::entablature::{PAINTED, RELIEF};
use super::layout::{TempleLayout, ROOF_SLOPE};
use super::paint::{OCHRE, PAN};
use super::palmette::{palmette, Foot};
use super::piece::bare;
use crate::app::spawnables::masonry::{Joint, Solid, Stone};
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

/// The fewest slabs a panel is made of, where there is room for as many. Few:
/// each is one more loose thing on the pile once the roof is down.
pub(super) const SLABS: usize = 4;
/// Longest a slab may be, in thicknesses, give or take where its joints find
/// room. A hull's least is 1% of its longest side.
const SLAB_LENGTH: f32 = 80.0;
/// How far the joints run along the ridge on their way up the slope, in slab
/// lengths, one after another and round again. Uneven, so the roof looks
/// broken and not taken apart.
const SLANTS: [f32; 3] = [0.21, -0.14, 0.26];
/// How far apart the slabs collide, m: two that touched as they came apart
/// would hold each other where they are.
const JOINT_GAP: f32 = 0.01;

/// Lengths as shares of the columns' height: a course of pans down the
/// slope, half a cover's width, half the ridge cap's.
const COURSE: f32 = 0.11;
/// How far a pan reaches up under the course above, as a share of a course.
/// Two that met at a corner would be taken for one where a joint cuts them.
const LAP: f32 = 0.1;
const COVER: f32 = 0.013;
const RIDGE_CAP: f32 = 0.022;
/// Heights of the palmettes, likewise.
const CROWN: f32 = 0.12;
const CORNER: f32 = 0.075;
const ANTEFIX: f32 = 0.065;

/// A line up a panel, from its eave to its ridge, that two slabs part along.
#[derive(Clone, Copy)]
struct Line {
    /// How far along the ridge it would meet the middle of the temple.
    at: f32,
    /// How far it runs along the ridge for each metre in x.
    slant: f32,
}

impl Line {
    /// How far along the ridge it is over `x`.
    fn along(&self, x: f32) -> f32 {
        self.at + self.slant * x
    }

    /// The same line `by` further along the ridge.
    fn moved(self, by: f32) -> Self {
        Self {
            at: self.at + by,
            ..self
        }
    }
}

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

    /// The panel's section, `down` to its top, its upright face `from` the
    /// ridge.
    fn section(&self, from: f32, down: f32) -> [Vector2<f32>; 4] {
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
        profile.map(|p| Vector2::new(self.side * p.x, p.y))
    }

    /// How many antefixes there are, but for the last: the gaps between them.
    fn antefix_gaps(&self) -> usize {
        (2.0 * self.lay.half_l / self.antefix_gap()).round() as usize
    }

    /// From one antefix to the next, m.
    fn antefix_gap(&self) -> f32 {
        0.5 * self.lay.spacing
    }

    /// How far down the slope the antefixes stand, m.
    fn antefix_line(&self) -> f32 {
        self.length - 0.15 * ANTEFIX * self.lay.col_height
    }

    /// How many slabs the panel is made of: a joint has a gap between
    /// antefixes to itself.
    fn slabs(&self) -> usize {
        let least = (2.0 * self.half / (SLAB_LENGTH * self.lay.roof_t)).ceil() as usize;
        least.max(SLABS).min(self.antefix_gaps() + 1)
    }

    /// Where its slabs part.
    fn joints(&self) -> Vec<Line> {
        let slabs = self.slabs();
        let gaps = self.antefix_gaps();
        let eave = self.point(self.antefix_line(), 0.0).x;
        let slab = 2.0 * self.half / slabs as f32;
        // The two panels' joints slant differently.
        let first = usize::from(self.side < 0.0);
        (1..slabs)
            .zip(SLANTS.iter().cycle().skip(first))
            .map(|(joint, share)| {
                let between = (joint * gaps / slabs) as f32 + 0.5;
                let slant = -share * slab / eave;
                Line {
                    at: between * self.antefix_gap() - self.lay.half_l - slant * eave,
                    slant,
                }
            })
            .collect()
    }

    /// Which of the slabs that part at `joints` a point of the top is on.
    fn slab_at(&self, joints: &[Line], point: Vector3<f32>) -> usize {
        let before = |joint: &&Line| joint.along(point.x) < point.z;
        joints.iter().filter(before).count()
    }

    /// The joint along `line`, for a blow to be felt about a slab from it.
    fn joint(&self, line: Line) -> Joint {
        let square = Vector3::new(-line.slant, 0.0, 1.0);
        let middle = self.point(0.5 * self.length, 0.0);
        Joint {
            normal: square.normalize(),
            offset: line.at / square.norm(),
            middle: Vector3::new(middle.x, middle.y, line.along(middle.x)),
            reach: 2.0 * self.half / self.slabs() as f32,
        }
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

    /// A cover down the slope, a low gable in section, `along` the ridge. Its
    /// end stands a hair out of the pans', which are of another colour.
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
        Solid::prism(&section, 0.0, self.length + PAINTED)
            .turned(frame.rotation)
            .moved(frame.translation.vector + Vector3::z() * along)
    }

    /// This panel's half of the cap along the ridge, its ends out of the
    /// pans' as a cover's is.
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
        let half = self.half + PAINTED;
        Solid::prism(&section, -half, half)
    }

    /// The panel, tiled: its slabs, parting at `joints`, the first of which
    /// is dressed for all.
    fn panel(&self, joints: &[Line]) -> Vec<Stone> {
        let end = |at| Line { at, slant: 0.0 };
        let backs = [end(-self.half)]
            .into_iter()
            .chain(joints.iter().map(|line| line.moved(0.5 * JOINT_GAP)));
        let fronts = joints
            .iter()
            .map(|line| line.moved(-0.5 * JOINT_GAP))
            .chain([end(self.half)]);
        let section = self.section(RIDGE_GAP, 0.0);
        let mut slabs = backs.zip(fronts).map(|(back, front)| {
            bare(&Solid::prism_between(
                &section,
                |p| back.along(p.x),
                |p| front.along(p.x),
            ))
        });
        let first = slabs.next().map(|slab| self.tiled(slab));
        let rest = slabs
            .zip(joints)
            .map(|(slab, line)| slab.past(self.joint(*line)));
        first.into_iter().chain(rest).collect()
    }

    /// `slab` with the whole panel's tiles drawn.
    fn tiled(&self, slab: Stone) -> Stone {
        let courses = (self.length / (COURSE * self.lay.col_height))
            .round()
            .max(1.0);
        let edge = |course: f32| self.length * course / courses;
        let pans = (0..courses as usize).map(|i| {
            let top = (i as f32 - LAP).max(0.0);
            self.course(edge(top), edge(i as f32 + 1.0))
        });
        let pans = pans.map(|pan| (pan, PAN));
        let covers = self.covers().into_iter().map(|along| self.cover(along));
        let covers = covers
            .chain([self.cap()])
            .map(|cover| (cover, Colour::WHITE));
        let under = Solid::prism(&self.section(0.0, RELIEF), -self.half, self.half);
        pans.chain(covers)
            .fold(slab.drawn(&under, Colour::WHITE), |panel, (tile, paint)| {
                panel.drawn(&tile, paint)
            })
    }

    /// The palmettes over the triglyphs, facing out over the eave, on the
    /// slabs that part at `joints`.
    fn antefixes(&self, joints: &[Line]) -> Vec<Stone> {
        let height = ANTEFIX * self.lay.col_height;
        let foot = Foot {
            half: 0.2 * height,
            sunk: [RELIEF; 2],
        };
        let facing = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), self.side * FRAC_PI_2);
        (0..=self.antefix_gaps())
            .map(|i| {
                let along = i as f32 * self.antefix_gap() - self.lay.half_l;
                let at = self.point(self.antefix_line(), along);
                palmette(
                    height,
                    foot,
                    Colour::WHITE,
                    Isometry3::from_parts(at.into(), facing),
                )
                .on(self.slab_at(joints, at))
            })
            .collect()
    }

    /// The ochre palmettes facing out over the ends: one on each corner of the
    /// eave, and the two on the ridge, which are the panel's to the east. They
    /// stand on the slabs that part at `joints`.
    fn crowns(&self, joints: &[Line]) -> Vec<Stone> {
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
                .on(self.slab_at(joints, at))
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
/// gables' slopes and meets the other in an upright joint. It is far too thin
/// for its length to be cut as one hull, so it parts at joints of its own.
pub(super) fn panel(lay: &TempleLayout, side: f32) -> Vec<Stone> {
    let slope = Slope::new(lay, side);
    let joints = slope.joints();
    let mut stones = slope.panel(&joints);
    stones.extend(slope.antefixes(&joints));
    stones.extend(slope.crowns(&joints));
    stones
}
