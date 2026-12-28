//! A form in clay: the lumps pressed together, the relief raised on them, and
//! what is hollowed and carved out, as one distance field.

use nalgebra::Vector3;

use super::region::{Region, Span};
use super::{Lump, Relief};
use crate::model::Detail;
use crate::utils::sdf::smooth_min;

/// How far over the surface a lump's colour carries into its neighbour's, as
/// a multiple of the blend between them.
const COLOUR_CARRY: f32 = 0.6;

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
    /// The spacing of the grid its skin is cut from, m, as a shape: unset
    /// for a form only skinned by hand.
    grain: Option<f32>,
    /// How much coarser than its grain the grid its skin is cut from is,
    /// as a shape: the finest unless it is a coarser level of itself.
    pub(super) coarser: Detail,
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
            coarser: Detail::FINEST,
        }
    }

    /// As a shape, skinned from a grid of `spacing` metres: finer is
    /// smoother and carries more painted detail, at four times the
    /// triangles for half the spacing.
    pub fn grain(mut self, spacing: f32) -> Self {
        self.grain = Some(spacing);
        self
    }

    /// As a shape, skinned from a grid `detail` coarser than its grain,
    /// but shaded, and rid of specks, as at its grain: a coarser level of
    /// it, for a shape that makes its own ([`ByDetail`](crate::shape::ByDetail)).
    pub fn coarsened(mut self, detail: Detail) -> Self {
        self.coarser = detail;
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

    /// The form as `region` has it, and the distances it is at there.
    pub(super) fn near(&self, region: &Region) -> (Nearby, Span) {
        let mut lumps: Vec<Pressed> = Vec::new();
        let mut span = Span::NOWHERE;
        for pressed in &self.lumps {
            let lump = pressed.lump.over(region);
            if span.hides(lump, pressed.blend) {
                continue;
            }
            if lump.hides(span, pressed.blend) {
                lumps.clear();
            }
            span = span.joined(lump, pressed.blend);
            lumps.push(*pressed);
        }
        span = span.widened(self.relief.iter().map(Relief::reach).sum());
        if let Some(thickness) = self.shell {
            span = span.hollowed(thickness);
        }
        let mut cuts = Vec::new();
        for (cut, blend) in &self.cuts {
            let (left, taken) = (span.inverted(), cut.over(region));
            if !left.hides(taken, *blend) {
                span = left.joined(taken, *blend).inverted();
                cuts.push((*cut, *blend));
            }
        }
        let mut within = Vec::new();
        for keep in &self.within {
            let kept = keep.over(region);
            if kept.high > span.low {
                span = span.intersected(kept);
                within.push(*keep);
            }
        }
        let near = Nearby(Self {
            lumps,
            cuts,
            within,
            relief: self.relief.clone(),
            ..*self
        });
        (near, span)
    }

    /// The colour of the surface at `p`: each lump's, weighed by how near
    /// its own surface is.
    pub(super) fn colour(&self, p: Vector3<f32>) -> Vector3<f32> {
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
    pub fn bounds(&self) -> (Vector3<f32>, Vector3<f32>) {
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

    /// The spacing of the grid its skin is cut from, as a shape, m.
    pub(super) fn spacing(&self) -> f32 {
        self.grain
            .expect("clay as a shape is given a grain: Clay::grain")
    }
}

/// A form as a region of space has it: without the lumps, cuts and keeps that
/// make no difference to its distance at any point there, which is the same to
/// the last bit. Its distance is all it can be asked, as the rest (its colours,
/// its bounds) every lump has a share in.
pub(super) struct Nearby(Clay);

impl Nearby {
    /// How far outside the form `p`, a point of the region, is; negative
    /// inside.
    pub fn distance(&self, p: Vector3<f32>) -> f32 {
        self.0.distance(p)
    }

    /// The form as `region`, which lies within this one's, has it, and the
    /// distances it is at there.
    pub fn near(&self, region: &Region) -> (Self, Span) {
        self.0.near(region)
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::shape::Ellipsoid;

    /// A form with some of everything clay can do: a string of beads, long
    /// and flat lumps turned about, limbs, one of them all one end, relief,
    /// a hollow, cuts and a keep.
    pub fn knotted() -> Clay {
        const WHITE: (f32, f32, f32) = (1.0, 1.0, 1.0);
        let flat = Ellipsoid::new((0.3, 0.02, 0.12), (0.1, 0.2, 0.0));
        let long = Ellipsoid::new((0.03, 0.4, 0.05), (-0.2, 0.1, 0.1));
        let mut clay = Clay::new(0.03)
            .add(Lump::Ball(flat.yawed(0.7).pitched(0.4)), WHITE)
            .add(Lump::Ball(long.rolled(0.9)), WHITE)
            .smoothing(0.0)
            .add(
                Lump::limb((0.0, -0.3, 0.0), (0.3, 0.1, 0.2), (0.1, 0.02)),
                WHITE,
            )
            .smoothing(0.06)
            .add(
                Lump::limb((0.3, 0.3, 0.0), (0.31, 0.3, 0.0), (0.08, 0.02)),
                WHITE,
            );
        for bead in 0..24 {
            let round = 0.26 * bead as f32;
            let centre = (0.45 * round.cos(), 0.02 * bead as f32, 0.45 * round.sin());
            clay = clay.add(Lump::ball(0.05, centre), WHITE);
        }
        clay.relief(Relief::Folds {
            along: Vector3::y(),
            frequency: 9.0,
            depth: 0.006,
            seed: 7,
        })
        .hollow(0.03)
        .cut(Lump::ball(0.1, (0.45, 0.0, 0.0)), 0.02)
        .cut(Lump::ball(0.08, (0.0, -0.3, 0.05)), 0.0)
        .within(Lump::ball(0.5, (0.05, 0.1, 0.0)))
    }

    /// `clay` with nothing left out, as all of space has it.
    pub fn everywhere(clay: Clay) -> Nearby {
        Nearby(clay)
    }

    #[test]
    fn near_a_region_a_form_is_the_same_with_only_what_counts_there() {
        let clay = knotted();
        // Points strewn evenly through a cube, by three irrational strides.
        let strewn = |k: usize| {
            Vector3::new(0.819_172_5, 0.671_043_6, 0.549_700_5)
                .map(|stride: f32| 2.0 * (k as f32 * stride).fract() - 1.0)
        };
        let (mut asked, mut clear) = (0, 0);
        for at in 0..600 {
            let region = Region {
                centre: 0.7 * strewn(at),
                radius: [0.01, 0.05, 0.2][at % 3],
            };
            let (near, span) = clay.near(&region);
            asked += near.0.lumps.len();
            clear += usize::from(span.solid().is_some());
            for k in 0..60 {
                let p = region.centre + strewn(k) * (region.radius / 3.0f32.sqrt());
                let d = clay.distance(p);
                assert_eq!(near.distance(p).to_bits(), d.to_bits(), "at {p:?}");
                assert!(span.low <= d && d <= span.high, "{d} at {p:?}: {span:?}");
            }
        }
        assert!(
            asked < 600 * clay.lumps.len() / 2,
            "{asked} lumps kept in all"
        );
        assert!(clear > 200, "only {clear} regions known to be clear");
    }
}
