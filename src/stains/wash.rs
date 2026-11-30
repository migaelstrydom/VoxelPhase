//! Water taking stains away: standing water dissolves them slowly, running
//! water strips them faster the faster and deeper it runs, and a fall
//! pouring onto one scours it fastest of all. A stain under water is wet
//! again at once. Stains form only on dry ground: one laid under water is
//! taken away the frame it is laid.

use nalgebra::{Point3, Vector3};

use super::store::Stains;
use super::stroke::Stroke;
use crate::water::buoyancy::WaterSurface;

/// Strength a stroke under standing water loses a second.
const STILL_RATE: f32 = 1.0 / 90.0;

/// Strength it loses a second for each m/s of current over it, in water
/// deep enough to carry it: a brook at 1 m/s takes a stain in about ten
/// seconds.
const FLOW_RATE: f32 = 0.09;

/// The depth at which running water carries half what deep water does, m:
/// a thin fast sheet down a slope still scours.
const CARRYING_DEPTH: f32 = 0.01;

/// Strength it loses a second for each m/s of falling water striking it.
const FALL_RATE: f32 = 0.08;

/// How deep water must be over a stroke to touch it, m.
const WET_DEPTH: f32 = 0.005;

/// Below this strength a stroke is gone.
const GONE: f32 = 0.03;

/// Where across a stroke it is sampled for water, in its radius there.
const ACROSS: [f32; 3] = [0.0, 0.7, -0.7];

/// Where along a stroke it is sampled, from head to tail: water lapping
/// over one end of a long splat touches it, and over half of a wide one
/// washes it half as fast.
const ALONG: [f32; 3] = [0.0, 0.5, 1.0];

/// How far past its head and tail it is sampled, in its radius there.
const PAST_ENDS: f32 = 0.7;

impl Stains {
    /// Take away the strokes laid since the last [`Stains::age`] that lie
    /// under `water`, wholly or in part: a stain forms only on dry ground.
    pub fn drown_fresh(&mut self, water: &dyn WaterSurface) {
        self.retain_mut(|stroke| stroke.age > 0.0 || !under_water(stroke, water));
    }

    /// Let `dt` seconds of `water` wash over every stroke, taking away
    /// those it has washed out.
    pub fn wash(&mut self, water: &dyn WaterSurface, dt: f32) {
        self.retain_mut(|stroke| {
            let washing = Washing::of(stroke, water);
            stroke.strength -= washing.rate * dt;
            // Under water it is wet, and dries again from wet once the
            // water leaves.
            if washing.submerged {
                stroke.drying = 0.0;
            }
            stroke.strength > GONE
        });
    }
}

/// Whether any of `stroke` lies under `water`.
pub fn under_water(stroke: &Stroke, water: &dyn WaterSurface) -> bool {
    Washing::of(stroke, water).submerged
}

/// What water is doing over a stroke.
struct Washing {
    /// Strength it takes a second.
    rate: f32,
    /// Whether any of the stroke is under water.
    submerged: bool,
}

impl Washing {
    fn of(stroke: &Stroke, water: &dyn WaterSurface) -> Self {
        let normal = stroke.normal.into_inner();
        let along = (stroke.end - stroke.start)
            .try_normalize(1e-6)
            .unwrap_or_else(|| {
                normal
                    .cross(&Vector3::x())
                    .try_normalize(1e-6)
                    .unwrap_or(Vector3::z())
            });
        let across = normal.cross(&along);
        let at = |t: f32| {
            let centre = stroke.start + (stroke.end - stroke.start) * t;
            let radius = stroke.start_radius + (stroke.end_radius - stroke.start_radius) * t;
            (centre, radius)
        };
        let mut points: Vec<(Point3<f32>, f32)> =
            Vec::with_capacity(ALONG.len() * ACROSS.len() + 2);
        for t in ALONG {
            let (centre, radius) = at(t);
            points.extend(
                ACROSS
                    .iter()
                    .map(|&b| (centre + across * b * radius, radius)),
            );
        }
        let (head, head_radius) = at(0.0);
        let (tail, tail_radius) = at(1.0);
        points.push((head - along * PAST_ENDS * head_radius, head_radius));
        points.push((tail + along * PAST_ENDS * tail_radius, tail_radius));

        let mut rate = 0.0;
        let mut wet = 0;
        for &(point, radius) in &points {
            if let Some(sample) = water.sample(point) {
                let depth = sample.surface_level - point.y;
                if depth > WET_DEPTH {
                    let speed = sample.velocity.norm();
                    rate += STILL_RATE + FLOW_RATE * speed * depth / (depth + CARRYING_DEPTH);
                    wet += 1;
                }
            }
            rate += water
                .falling(point, radius)
                .iter()
                .map(|strike| FALL_RATE * strike.velocity.norm())
                .sum::<f32>();
        }
        Self {
            rate: rate / points.len() as f32,
            submerged: wet > 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Vector3;

    use super::*;
    use crate::stains::StainKind;
    use crate::water::buoyancy::{StillWater, WaterSample};

    fn dab(y: f32) -> Stroke {
        Stroke::dab(
            Point3::new(0.0, y, 0.0),
            Vector3::y_axis(),
            0.4,
            StainKind::Cherry,
            0.0,
        )
    }

    /// Water at 0.5 m running at `speed` m/s along x.
    struct Brook(f32);

    impl WaterSurface for Brook {
        fn sample(&self, _: Point3<f32>) -> Option<WaterSample> {
            Some(WaterSample {
                surface_level: 0.5,
                floor_level: 0.0,
                velocity: Vector3::x() * self.0,
                surface_rise: 0.0,
            })
        }
    }

    /// How many seconds of `water` a fresh stroke at height `y` lasts, at
    /// most `limit`.
    fn lasts(water: &dyn WaterSurface, y: f32, limit: f32) -> f32 {
        let mut stains = Stains::default();
        stains.add(dab(y));
        let dt = 0.1;
        let mut t = 0.0;
        while !stains.is_empty() && t < limit {
            stains.wash(water, dt);
            t += dt;
        }
        t
    }

    #[test]
    fn dry_ground_keeps_its_stains() {
        let pool = StillWater {
            surface: 0.5,
            floor: 0.0,
        };
        assert!(
            lasts(&pool, 2.0, 600.0) >= 600.0,
            "above the water, it stays"
        );
    }

    #[test]
    fn under_water_it_is_wet_again() {
        let mut stains = Stains::default();
        let mut stroke = dab(0.0);
        stroke.age = 600.0;
        stroke.drying = 600.0;
        stains.add(stroke);
        stains.wash(&Brook(0.0), 0.1);
        assert_eq!(stains.iter().next().unwrap().wetness(), 1.0);
    }

    #[test]
    fn under_water_it_keeps_spreading_as_it_was() {
        let mut stains = Stains::default();
        let mut stroke = dab(0.0);
        stroke.age = 5.0;
        stains.add(stroke);
        stains.wash(&Brook(0.0), 0.1);
        assert_eq!(
            stains.iter().next().unwrap().age,
            5.0,
            "rewetting does not lay it again"
        );
    }

    #[test]
    fn a_stain_laid_under_water_never_forms() {
        let mut stains = Stains::default();
        stains.add(dab(0.0));
        stains.add(dab(2.0));
        stains.drown_fresh(&Brook(0.0));
        let left: Vec<f32> = stains.iter().map(|s| s.start.y).collect();
        assert_eq!(left, vec![2.0], "only the one above the water");
    }

    /// Water at 0.5 m for x < 0, none beyond.
    struct Shore;

    impl WaterSurface for Shore {
        fn sample(&self, point: Point3<f32>) -> Option<WaterSample> {
            (point.x < 0.0).then_some(WaterSample {
                surface_level: 0.5,
                floor_level: 0.0,
                velocity: Vector3::zeros(),
                surface_rise: 0.0,
            })
        }
    }

    #[test]
    fn a_long_splat_with_only_its_head_in_the_water_never_forms() {
        let mut stains = Stains::default();
        let mut stroke = dab(0.0);
        stroke.start = Point3::new(-0.5, 0.0, 0.0);
        stroke.end = Point3::new(5.0, 0.0, 0.0);
        stains.add(stroke);
        stains.drown_fresh(&Shore);
        assert!(stains.is_empty());
    }

    #[test]
    fn water_rising_over_a_laid_stain_washes_it_rather_than_taking_it() {
        let mut stains = Stains::default();
        stains.add(dab(0.0));
        stains.age(0.1);
        stains.drown_fresh(&Brook(0.0));
        assert_eq!(stains.len(), 1);
    }

    #[test]
    fn running_water_washes_faster_than_standing() {
        let still = lasts(&Brook(0.0), 0.0, 600.0);
        let brook = lasts(&Brook(1.0), 0.0, 600.0);
        let torrent = lasts(&Brook(3.0), 0.0, 600.0);
        assert!(still > 60.0, "standing water takes {still} s");
        assert!(brook < 15.0, "a brook takes {brook} s");
        assert!(torrent < brook);
    }
}
