//! One mark on the ground: a tapered capsule lying in a plane, from a head
//! to a tail.
//!
//! ```text
//!      head (start, start_radius)          tail (end, end_radius)
//!        ___________________________________
//!       (                                   )   ← lies in the plane of `normal`
//!        ‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾
//! ```
//!
//! A dab is a stroke of no length; a splat from a slanted impact is one
//! drawn out along the travel; a trail is a run of them.

use nalgebra::{Point3, Unit, Vector3};

use super::kind::StainKind;

/// Speed at which a splat's radius has grown by √2 over a gentle drop's.
const SPLAT_SPEED: f32 = 6.0;

/// A splat's tail radius, as a fraction of its head's.
const SPLAT_TAIL: f32 = 0.15;

/// Speed below which a splat is gentle, and the span over which it grows
/// violent, m/s.
const GENTLE_SPEED: f32 = 3.0;
const VIOLENT_SPAN: f32 = 12.0;

/// The most a spine reaches, against its kind's amplitude: the shader's
/// violence and lead ahead of a drawn-out splat at their greatest.
const MAX_SPINE_REACH: f32 = 3.0;

/// The most a droplet reaches, against its kind's reach: the shader's
/// violence at its greatest.
const MAX_DROPLET_REACH: f32 = 1.6;

/// The longest a splat draws out, in head radii: a near-grazing impact
/// smears rather than drawing an ellipse without end.
const SPLAT_MAX_ELONGATION: f32 = 6.0;

#[derive(Debug, Clone, PartialEq)]
pub struct Stroke {
    /// Centre of the head.
    pub start: Point3<f32>,
    /// Centre of the tail.
    pub end: Point3<f32>,
    /// Radius at the head, m.
    pub start_radius: f32,
    /// Radius at the tail, m.
    pub end_radius: f32,
    /// The ground's outward normal where it lies.
    pub normal: Unit<Vector3<f32>>,
    pub kind: StainKind,
    /// How much pulp lies at its head, 0..1: a burst's splat has it, a drip
    /// from a leak has none.
    pub pulp: f32,
    /// What is left of it, 1 when laid; washing takes it to 0.
    pub strength: f32,
    /// Seconds since it was laid: how far it has spread.
    pub age: f32,
    /// Seconds since it was last wet, by being laid or by water over it:
    /// how dry it is.
    pub drying: f32,
    /// How hard it was thrown down, 0..1: a violent splat is spikier,
    /// throws more droplets further, and lies thinner.
    pub violence: f32,
    /// Whether it was pressed or wiped onto the ground rather than thrown
    /// at it: no spines, no droplets, its edge streaked along its length.
    pub pressed: bool,
    /// Picks its edge, droplets and specks, so no two look alike.
    pub seed: f32,
}

impl Stroke {
    /// A round mark of `radius` at `at`.
    pub fn dab(
        at: Point3<f32>,
        normal: Unit<Vector3<f32>>,
        radius: f32,
        kind: StainKind,
        seed: f32,
    ) -> Self {
        Self {
            start: at,
            end: at,
            start_radius: radius,
            end_radius: radius,
            normal,
            kind,
            pulp: 0.0,
            strength: 1.0,
            age: 0.0,
            drying: 0.0,
            violence: 0.0,
            pressed: false,
            seed,
        }
    }

    /// What juice leaves striking the ground at `at` with `velocity`: wider
    /// the faster it came, and drawn out along its travel the more it
    /// glanced. A drop striking at angle α to the ground leaves an ellipse
    /// whose width over length is sin α, the rule bloodstain analysis reads
    /// impacts by. `radius` is what a gentle drop of it would cover.
    pub fn splat(
        at: Point3<f32>,
        normal: Unit<Vector3<f32>>,
        velocity: Vector3<f32>,
        radius: f32,
        kind: StainKind,
        seed: f32,
    ) -> Self {
        let into = (-velocity.dot(&normal)).max(0.0);
        let along = velocity - normal.into_inner() * velocity.dot(&normal);
        let speed = velocity.norm();
        let head = radius * (1.0 + speed / SPLAT_SPEED).sqrt();
        let tail = head * SPLAT_TAIL;

        let glance = along.norm();
        let sin_angle = if speed > 1e-4 {
            (into / speed).max(1.0 / SPLAT_MAX_ELONGATION)
        } else {
            1.0
        };
        let length = 2.0 * head / sin_angle;
        // Straight down, it has no way to be drawn out.
        let reach = if glance > 1e-4 {
            (length - head - tail).max(0.0)
        } else {
            0.0
        };
        let end = if reach > 0.0 {
            at + along / glance * reach
        } else {
            at
        };

        Self {
            start: at,
            end,
            start_radius: head,
            end_radius: if reach > 0.0 { tail } else { head },
            violence: ((speed - GENTLE_SPEED) / VIOLENT_SPAN).clamp(0.0, 1.0),
            ..Self::dab(at, normal, head, kind, seed)
        }
    }

    /// This stroke, pressed or wiped on rather than thrown.
    pub fn pressed(mut self) -> Self {
        self.pressed = true;
        self
    }

    pub fn with_pulp(mut self, pulp: f32) -> Self {
        self.pulp = pulp.clamp(0.0, 1.0);
        self
    }

    /// Whether every number in it is finite.
    pub fn is_finite(&self) -> bool {
        let points = [self.start, self.end]
            .iter()
            .all(|p| p.coords.iter().all(|c| c.is_finite()));
        let normal = self.normal.iter().all(|c| c.is_finite());
        let scalars = [
            self.start_radius,
            self.end_radius,
            self.pulp,
            self.strength,
            self.age,
            self.drying,
            self.violence,
            self.seed,
        ]
        .iter()
        .all(|c| c.is_finite());
        points && normal && scalars
    }

    /// From head to tail, m.
    pub fn length(&self) -> f32 {
        (self.end - self.start).norm()
    }

    /// How far anything of it can lie from its axis, m: its widest radius
    /// as its ragged edge and spines draw it out, plus how far its kind
    /// throws droplets at its most violent. What `shader/stain.glsl` draws
    /// must stay inside this, or it is cut off where the bins end.
    pub fn reach(&self) -> f32 {
        let look = self.kind.look();
        let widest = self.start_radius.max(self.end_radius);
        let edge = (1.0 + look.edge_amplitude) * (1.0 + MAX_SPINE_REACH * look.spike_amplitude);
        widest * (edge + MAX_DROPLET_REACH * look.droplet_reach)
    }

    /// How wet it still is, 1 when laid falling to 0 as it dries.
    pub fn wetness(&self) -> f32 {
        (-self.drying / self.kind.look().dry_time).exp()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn up() -> Unit<Vector3<f32>> {
        Vector3::y_axis()
    }

    #[test]
    fn a_drop_straight_down_leaves_a_round_mark() {
        let s = Stroke::splat(
            Point3::origin(),
            up(),
            Vector3::new(0.0, -5.0, 0.0),
            0.5,
            StainKind::Cherry,
            0.0,
        );
        assert!(s.length() < 1e-4);
        assert_eq!(s.start_radius, s.end_radius);
    }

    #[test]
    fn a_glancing_drop_draws_out_along_its_travel() {
        let steep = Stroke::splat(
            Point3::origin(),
            up(),
            Vector3::new(2.0, -5.0, 0.0),
            0.5,
            StainKind::Cherry,
            0.0,
        );
        let glancing = Stroke::splat(
            Point3::origin(),
            up(),
            Vector3::new(5.0, -2.0, 0.0),
            0.5,
            StainKind::Cherry,
            0.0,
        );
        assert!(glancing.length() > steep.length());
        assert!(glancing.end.x > 0.0, "it points the way the juice went");
        assert!(glancing.end.y.abs() < 1e-5, "it lies on the ground");
    }

    #[test]
    fn a_harder_drop_spreads_wider() {
        let soft = Stroke::splat(
            Point3::origin(),
            up(),
            Vector3::new(0.0, -2.0, 0.0),
            0.5,
            StainKind::Cherry,
            0.0,
        );
        let hard = Stroke::splat(
            Point3::origin(),
            up(),
            Vector3::new(0.0, -12.0, 0.0),
            0.5,
            StainKind::Cherry,
            0.0,
        );
        assert!(hard.start_radius > soft.start_radius);
    }

    #[test]
    fn a_grazing_drop_smears_but_not_without_end() {
        let s = Stroke::splat(
            Point3::origin(),
            up(),
            Vector3::new(10.0, -0.01, 0.0),
            0.5,
            StainKind::Cherry,
            0.0,
        );
        assert!(s.length() <= SPLAT_MAX_ELONGATION * 2.0 * s.start_radius);
    }
}
