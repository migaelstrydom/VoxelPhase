//! The falls as they are drawn, and where the curtain of one runs on into the
//! next.

use crate::water::field::{beside, Fall, WaterField};

use super::water::DrawnWater;

/// How far under its cell's surface a fall's lip may lie for the fall to be
/// that surface going over an edge, m. Lower, it leaves by an opening in
/// the water's side.
const SUNK_LIP: f64 = 0.3;

/// A fall, as it is drawn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DrawnFall {
    pub fall: Fall,
    /// Whether it is its cell's surface going over an edge, and not water
    /// leaving by an opening down in its side: a slot at the foot of a lake,
    /// whose lip lies far under the lake's surface.
    pub off_the_top: bool,
    /// When on the water's clock it began and, once it is spent, when it
    /// stopped pouring, s.
    pub began: f32,
    pub stopped: Option<f32>,
}

impl DrawnFall {
    /// `fall` of `field` as it stands `clock` seconds in.
    pub(super) fn of(field: &WaterField, fall: &Fall, clock: f32) -> Self {
        // Water that bursts out of a hole without filling it draws down to
        // its jet from its own surface, however far over the jet that is.
        let draws_down = fall.driven && !fall.fills;
        let sunk = field.cells().surface(fall.from) - fall.lip.y as f64;
        Self {
            fall: *fall,
            off_the_top: draws_down || sunk <= SUNK_LIP,
            began: clock - fall.age,
            stopped: fall.spent.map(|spent| clock - spent),
        }
    }

    /// Whether `now` is the same fall over the same edge, shaping the
    /// surface it leaves as this one does.
    pub(super) fn shapes_alike(&self, now: &Self) -> bool {
        let key = |f: &Self| {
            (
                f.fall.from,
                f.fall.direction,
                f.fall.driven,
                f.fall.drowned,
                f.fall.spent.is_some(),
                f.fall.into_void,
                f.off_the_top,
            )
        };
        key(self) == key(now)
    }
}

impl DrawnWater {
    /// The fall whose lip runs on from `fall`'s at its end `end`, both as they
    /// are drawn, and which of that fall's ends meets it there.
    pub fn beside(&self, field: &WaterField, fall: &Fall, end: usize) -> Option<(&Fall, usize)> {
        beside(
            field.graph(),
            field.cells(),
            fall,
            end,
            |from, direction| self.fall(from, direction).map(|drawn| &drawn.fall),
        )
    }
}
