//! Water taking stains away: standing water dissolves them slowly, running
//! water strips them faster the faster and deeper it runs, and a fall
//! pouring onto one scours it fastest of all. A stain under water is wet
//! again at once, and a current draws it out downstream as it goes.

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

/// Slowest current that draws a stain out, m/s.
const DRAGGING_SPEED: f32 = 0.1;

/// How far a current draws a stain out a second, in its radii for each m/s.
const DRAG_RATE: f32 = 0.15;

/// The longest a current draws a stain out, head to tail, in its radii.
const DRAG_LIMIT: f32 = 3.0;

/// The thinnest a drawn-out tail narrows to, against the head.
const DRAGGED_TAIL: f32 = 0.5;

/// Below this strength a stroke is gone.
const GONE: f32 = 0.03;

/// Where a stroke is sampled for water, across its head as well as along
/// it, in its head radius: water lapping over half of a wide splat washes
/// half as fast.
const SAMPLES: [(f32, f32); 5] = [(0.0, 0.0), (0.7, 0.0), (-0.7, 0.0), (0.0, 0.7), (0.0, -0.7)];

impl Stains {
    /// Let `dt` seconds of `water` wash over every stroke, taking away
    /// those it has washed out.
    pub fn wash(&mut self, water: &dyn WaterSurface, dt: f32) {
        self.retain_mut(|stroke| {
            let washing = Washing::of(stroke, water);
            stroke.strength -= washing.rate * dt;
            // Under water it is wet, and dries again from wet once the
            // water leaves.
            if washing.submerged {
                stroke.age = 0.0;
            }
            drag(stroke, washing.flow, dt);
            stroke.strength > GONE
        });
    }
}

/// What water is doing over a stroke.
struct Washing {
    /// Strength it takes a second.
    rate: f32,
    /// Whether any of the stroke is under water.
    submerged: bool,
    /// The current over it, averaged over where it is wet, m/s.
    flow: Vector3<f32>,
}

impl Washing {
    fn of(stroke: &Stroke, water: &dyn WaterSurface) -> Self {
        let head = stroke.start_radius;
        let middle = Point3::from((stroke.start.coords + stroke.end.coords) * 0.5);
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

        let mut rate = 0.0;
        let mut wet = 0;
        let mut flow = Vector3::zeros();
        for (a, b) in SAMPLES {
            let point = middle + (along * a + across * b) * head;
            if let Some(sample) = water.sample(point) {
                let depth = sample.surface_level - point.y;
                if depth > WET_DEPTH {
                    let speed = sample.velocity.norm();
                    rate += STILL_RATE + FLOW_RATE * speed * depth / (depth + CARRYING_DEPTH);
                    flow += sample.velocity;
                    wet += 1;
                }
            }
            rate += water
                .falling(point, head)
                .iter()
                .map(|strike| FALL_RATE * strike.velocity.norm())
                .sum::<f32>();
        }
        Self {
            rate: rate / SAMPLES.len() as f32,
            submerged: wet > 0,
            flow: if wet > 0 { flow / wet as f32 } else { flow },
        }
    }
}

/// Draw `stroke` out along `flow` for `dt` seconds, tapering its tail, up
/// to a limit.
fn drag(stroke: &mut Stroke, flow: Vector3<f32>, dt: f32) {
    let normal = stroke.normal.into_inner();
    let along_ground = flow - normal * flow.dot(&normal);
    let speed = along_ground.norm();
    if speed < DRAGGING_SPEED {
        return;
    }
    let head = stroke.start_radius;
    if stroke.length() >= DRAG_LIMIT * head {
        return;
    }
    stroke.end += along_ground / speed * DRAG_RATE * speed * dt * head;
    stroke.end_radius = (stroke.end_radius - DRAG_RATE * dt * head).max(DRAGGED_TAIL * head);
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
        stains.add(stroke);
        stains.wash(&Brook(0.0), 0.1);
        assert_eq!(stains.iter().next().unwrap().wetness(), 1.0);
    }

    #[test]
    fn a_current_draws_it_out_downstream() {
        let mut stains = Stains::default();
        stains.add(dab(0.0));
        for _ in 0..20 {
            stains.wash(&Brook(1.0), 0.1);
        }
        let stroke = stains.iter().next().unwrap();
        assert!(stroke.end.x > stroke.start.x, "drawn out along +x");
        assert!(stroke.end_radius < stroke.start_radius, "its tail tapers");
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
