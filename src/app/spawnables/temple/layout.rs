//! The temple's proportions: every length, worked out from the height of
//! its columns and how many there are.

use nalgebra::Vector2;

use super::def::TempleDef;
use super::entablature::Run;
use super::stylobate::Stylobate;

pub(super) const PHI: f32 = 1.618034;

/// How steeply the roof rises: its height over its run. A Doric gable is
/// shallow, the Parthenon's about 13.5°, which this is.
///
/// The roof's panels are held by friction alone, so raising it raises the
/// friction every marble joint needs; see [`MARBLE`](super::MARBLE).
pub(super) const ROOF_SLOPE: f32 = 0.24;

/// A column's radius at its head, as a share of its foot's, and how far it
/// swells out of a straight taper, as a share of its height: as the
/// Parthenon's narrows, and swelled three times as far, to be seen.
const HEAD: f32 = 0.78;
const ENTASIS: f32 = 0.0043;
/// The capital, as shares of the column's height: the abacus's thickness and
/// half its width, and the height of the echinus and its collar and the
/// radius it spreads to.
const ABACUS: f32 = 0.036;
const ABACUS_HALF: f32 = 0.088;
const ECHINUS: f32 = 0.042;
const ECHINUS_R: f32 = 0.085;

/// The entablature's layers, as shares of the columns' height: together a
/// little under a third of it, as the Parthenon's are.
const ARCHITRAVE: f32 = 0.12;
const FRIEZE: f32 = 0.13;
const CORNICE: f32 = 0.055;
/// How far the cornice stands out past the frieze, as a share of the
/// columns' height.
const CORNICE_OUT: f32 = 0.055;
/// Half a beam's thickness, in radii of a column's foot.
const BEAM_DEPTH: f32 = 1.3;
/// A triglyph's width, in radii of a column's foot.
const TRIGLYPH: f32 = 1.0;
/// How thick the raking cornice is, plumb, as a share of the columns'
/// height, and how far its face is behind the edge of the cornice under it.
const RAKING: f32 = 0.032;
const RAKING_BACK: f32 = 0.006;
/// How far the roof stands out past the cornice, over the ends and at the
/// eaves, as a share of the columns' height.
const ROOF_OUT: f32 = 0.012;

/// All measurements of a temple, m.
pub(super) struct TempleLayout {
    pub col_base_r: f32,
    pub col_top_r: f32,
    /// The column's height, its capital's included, and its shaft's.
    pub col_height: f32,
    pub shaft_h: f32,
    pub entasis: f32,
    pub abacus_h: f32,
    pub abacus_half: f32,
    pub echinus_r: f32,
    pub spacing: f32,
    front_columns: u32,
    side_columns: u32,

    /// Half the way between the corner columns' axes, across and along.
    pub half_w: f32,
    pub half_l: f32,

    pub num_steps: u32,
    pub step_h: f32,
    pub step_margin: f32,
    pub stylobate_top: f32,

    /// How far a beam reaches each side of its columns' axes.
    pub beam_depth: f32,
    pub architrave_h: f32,
    pub frieze_h: f32,
    pub cornice_h: f32,
    pub cornice_out: f32,
    pub triglyph_w: f32,
    pub entab_base_y: f32,

    pub pediment_h: f32,
    pub pediment_base_y: f32,
    pub raking_h: f32,
    pub roof_t: f32,
    pub roof_out: f32,
}

impl TempleLayout {
    pub fn from_def(def: &TempleDef) -> Self {
        let ch = def.column_height;

        let col_base_r = ch / 12.0;
        let spacing = ch / PHI.powi(2);
        let half_w = (def.front_columns - 1) as f32 * spacing / 2.0;
        let half_l = (def.side_columns - 1) as f32 * spacing / 2.0;

        let num_steps = 3_u32;
        let step_h = ch / 24.0;
        let stylobate_top = def.pos.1 + num_steps as f32 * step_h;

        let beam_depth = BEAM_DEPTH * col_base_r;
        let entab_base_y = stylobate_top + ch;
        let entab_h = (ARCHITRAVE + FRIEZE + CORNICE) * ch;
        let cornice_out = CORNICE_OUT * ch;

        Self {
            col_base_r,
            col_top_r: HEAD * col_base_r,
            col_height: ch,
            shaft_h: (1.0 - ABACUS - ECHINUS) * ch,
            entasis: ENTASIS * ch,
            abacus_h: ABACUS * ch,
            abacus_half: ABACUS_HALF * ch,
            echinus_r: ECHINUS_R * ch,
            spacing,
            front_columns: def.front_columns,
            side_columns: def.side_columns,
            half_w,
            half_l,
            num_steps,
            step_h,
            step_margin: spacing * 0.12,
            stylobate_top,
            beam_depth,
            architrave_h: ARCHITRAVE * ch,
            frieze_h: FRIEZE * ch,
            cornice_h: CORNICE * ch,
            cornice_out,
            triglyph_w: TRIGLYPH * col_base_r,
            entab_base_y,
            pediment_h: ROOF_SLOPE * (half_w + beam_depth + cornice_out),
            pediment_base_y: entab_base_y + entab_h,
            raking_h: RAKING * ch,
            roof_t: ch / 40.0,
            roof_out: ROOF_OUT * ch,
        }
    }

    /// The stepped floor, its blocks half as far apart as the columns: each
    /// column stands on one block alone, and a block is small enough to drop
    /// into the crater a grenade leaves under it, about 3 m across.
    pub fn stylobate(&self) -> Stylobate {
        let past = self.col_base_r + self.step_margin;
        let between = |half: f32| {
            let paving = 0.5 * self.spacing;
            let joints = (2.0 * half / paving).round() as usize;
            (0..joints)
                .map(|joint| (joint as f32 + 0.5) * paving - half)
                .collect()
        };
        Stylobate {
            half: Vector2::new(self.half_w + past, self.half_l + past),
            steps: self.num_steps,
            rise: self.step_h,
            tread: self.step_margin,
            joints: [between(self.half_w), between(self.half_l)],
        }
    }

    /// How many gaps there are between the front columns.
    pub fn front_gaps(&self) -> u32 {
        self.front_columns - 1
    }

    /// The beam across an end, from corner to corner: a triglyph for each
    /// column and one between each two.
    pub fn end_run(&self) -> Run {
        Run {
            half: self.half_w + self.beam_depth,
            triglyphs: 2 * self.front_columns - 1,
            corners: true,
        }
    }

    /// The beam along a side, between the two across the ends: the corner
    /// triglyphs are theirs.
    pub fn side_run(&self) -> Run {
        Run {
            half: self.half_l - self.beam_depth,
            triglyphs: 2 * self.side_columns - 3,
            corners: false,
        }
    }

    /// From the middle of a gable to its tips, at the edge of the cornice.
    pub fn eave_dist(&self) -> f32 {
        self.half_w + self.beam_depth + self.cornice_out
    }

    /// How far out from its columns' axes the face of a gable is.
    pub fn gable_front(&self) -> f32 {
        self.beam_depth + self.cornice_out - RAKING_BACK * self.col_height
    }
}
