//! One fall: water going over one edge of a cell, and what is seen of it.

use nalgebra::{Point3, Vector2};

use crate::water::falling::fall_time;
use crate::water::geometry::{SpanIndex, Step, ORTHOGONAL};

/// Water going over one edge of a cell into the air.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fall {
    /// The cell its water leaves.
    pub from: SpanIndex,
    /// Which of the cell's edges it goes over, as an index into
    /// `ORTHOGONAL`.
    pub direction: u8,
    /// The middle of its lip, on top of the water going over it: out past
    /// the cell's own edge where the column below carries the ledge on.
    pub lip: Point3<f32>,
    /// How far past the cell's edge the ledge runs at each end of the edge
    /// (`edge_ends`), in columns.
    pub reach: [f32; 2],
    /// Its level velocity as it leaves, m/s.
    pub velocity: Vector2<f32>,
    /// How thick the water is as it leaves, m.
    pub depth: f32,
    /// How much of the opening it leaves by it fills behind its mouth, m:
    /// the whole height of a hole run full, however thin its jet flies.
    /// Its depth, for water going over a lip, or out of a hole it does not
    /// fill.
    pub opening: f32,
    /// Whether the water behind its mouth stands against the opening's
    /// roof, so that it fills its hole there (`opening`).
    pub fills: bool,
    /// What it carries over each metre of its lip, m²/s.
    pub pour: f32,
    /// Whether it bursts out of a hole, driven by open water standing over
    /// the hole's roof behind it, rather than running over a lip.
    pub driven: bool,
    /// Whether it comes out under the water outside, with the top of the
    /// hole it fills still standing clear of that water. None of it flies:
    /// its water runs on into the water outside as over any face. It is
    /// kept to be seen, filling the hole's mouth over the water.
    pub drowned: bool,
    /// Where the top of its water would come down, flying free: the end of
    /// its arc. Behind a wall, where one stands in its way.
    pub foot: Point3<f32>,
    /// Where its water meets the world: its foot, or where it strikes a
    /// wall on the way there.
    pub landing: Point3<f32>,
    /// The cell it lands in; none where it leaves the world.
    pub into: Option<SpanIndex>,
    /// Whether it falls off the world into the void, where nothing catches
    /// it: followed down until it has broken up in the air (`VOID_DROP`),
    /// it lands nowhere.
    pub into_void: bool,
    /// How long its water has been going over, s: its water has fallen no
    /// further than that lets it.
    pub age: f32,
    /// How long it has been kept on as it was, its water going over
    /// without meeting the lines a fall is judged by (`GRACE`), s.
    pub lapsed: f32,
    /// How long ago its water stopped going over, s, while the last of it
    /// is still in the air. None while it pours.
    pub spent: Option<f32>,
    /// The water it has in the air, m³.
    pub aloft: f64,
    /// How long the water it has in the air takes to come down, s: its
    /// flight time, but where its landing comes suddenly nearer, shrinking
    /// no faster than time passes, since the water already past there is
    /// still on its way down.
    pub settling: f32,
}

impl Fall {
    /// The step across the edge it goes over.
    pub fn step(&self) -> Step {
        ORTHOGONAL[self.direction as usize]
    }

    /// The way its edge faces, level.
    pub fn face(&self) -> Vector2<f32> {
        let step = self.step();
        Vector2::new(step.di as f32, step.dk as f32)
    }

    /// The top of its water at the mouth of the opening it leaves by: over
    /// its own top by half of what the opening is taller than it is thick,
    /// since a jet leaves from the opening's middle.
    pub fn roof(&self) -> f32 {
        self.lip.y + 0.5 * (self.opening - self.depth).max(0.0)
    }

    /// How far its top falls, m.
    pub fn height(&self) -> f32 {
        (self.lip.y - self.foot.y).max(0.0)
    }

    /// How far out from its lip its top lands, level.
    pub fn throw(&self) -> Vector2<f32> {
        Vector2::new(self.foot.x - self.lip.x, self.foot.z - self.lip.z)
    }

    /// How long its water takes from its lip to its foot, s.
    pub fn flight_time(&self) -> f32 {
        fall_time(self.height())
    }

    /// The stretch of its fall that holds water, as seconds since the water
    /// there left the lip: from the last of it, at the lip while it pours,
    /// to the first of it, at the foot once it has had time to get there.
    pub fn flying(&self) -> (f32, f32) {
        (self.spent.unwrap_or(0.0), self.age.min(self.flight_time()))
    }

    /// How long after it leaves the lip the last of the water it has in
    /// the air is down, s.
    pub(super) fn coming_down(&self) -> f32 {
        self.flight_time().max(self.settling)
    }

    /// Whether its water flies: it pours, and does not come out drowned.
    pub fn flies(&self) -> bool {
        self.spent.is_none() && !self.drowned
    }

    /// Whether its water is coming down at its foot.
    pub fn lands(&self) -> bool {
        self.age >= self.flight_time()
    }

    /// How much of the water it has in the air comes down over the next
    /// `dt` seconds, m³: none until the first of it has reached its foot;
    /// then, while it pours, what it holds in the air over the time that
    /// takes to come down (`settling`), and once spent, what is left evenly
    /// until the last of it is down.
    pub(super) fn due(&self, dt: f32) -> f64 {
        let flight = self.flight_time();
        if self.age < flight {
            return 0.0;
        }
        let left = self.coming_down() - self.spent.unwrap_or(0.0);
        if left <= dt {
            self.aloft
        } else {
            self.aloft * (dt / left) as f64
        }
    }

    /// Whether this fall is drawn as `earlier`, the same fall as it was
    /// drawn before, still is: the same water over the same edge, to within
    /// what can be seen, begun and ended when that was.
    pub fn drawn_alike(&self, earlier: &Fall) -> bool {
        let other = earlier;
        const NEAR: f32 = 0.02;
        const SHARE: f32 = 0.05;
        let close = |a: f32, b: f32| (a - b).abs() <= NEAR + SHARE * a.abs().max(b.abs());
        self.from == other.from
            && self.direction == other.direction
            && self.driven == other.driven
            && self.drowned == other.drowned
            && self.spent.is_some() == other.spent.is_some()
            && self.age >= other.age
            && self.into.is_some() == other.into.is_some()
            && (self.lip - other.lip).norm() <= NEAR
            && (self.foot - other.foot).norm() <= NEAR + SHARE * self.height()
            && close(self.depth, other.depth)
            && close(self.opening, other.opening)
            && close(self.pour, other.pour)
    }
}
