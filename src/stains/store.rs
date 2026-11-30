//! Every stain in the world: the ECS resource that whatever leaves a mark
//! writes to, and the renderer reads.

use std::collections::VecDeque;

use nalgebra::Point3;

use super::stroke::Stroke;
use crate::sensing::ProbeTarget;

/// The most strokes kept. The oldest goes when a new one would pass it;
/// the GPU table is sized to match (`rendering::stain_buffer`).
pub const STAIN_CAPACITY: usize = 2048;

/// How far the ground under a stroke may have moved and still be the
/// ground it was laid on, m.
pub const SCRAPE_TOLERANCE: f32 = 0.2;

/// Names a stroke for as long as it lasts, so a trail can draw its last
/// stroke on as it goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct StrokeId(u64);

/// The strokes laid so far, oldest first.
#[derive(Debug, Default)]
pub struct Stains {
    strokes: VecDeque<(StrokeId, Stroke)>,
    next_id: u64,
}

impl Stains {
    /// Lay a stroke, letting the oldest go if there is no room. A stroke
    /// that is not finite is refused: the shader would find no edge to it
    /// and paint every cell it is listed in.
    pub fn add(&mut self, stroke: Stroke) -> Option<StrokeId> {
        if !stroke.is_finite() {
            log::warn!("refused a stain stroke that is not finite: {stroke:?}");
            return None;
        }
        if self.strokes.len() >= STAIN_CAPACITY {
            self.strokes.pop_front();
        }
        let id = StrokeId(self.next_id);
        self.next_id += 1;
        self.strokes.push_back((id, stroke));
        Some(id)
    }

    /// A stroke still lying, by its id. Searched from the newest, which is
    /// where a trail's last stroke is.
    pub fn stroke_mut(&mut self, id: StrokeId) -> Option<&mut Stroke> {
        self.strokes
            .iter_mut()
            .rev()
            .find(|(each, _)| *each == id)
            .map(|(_, stroke)| stroke)
    }

    /// A stroke still lying, by its id.
    pub fn stroke(&self, id: StrokeId) -> Option<&Stroke> {
        self.strokes
            .iter()
            .rev()
            .find(|(each, _)| *each == id)
            .map(|(_, stroke)| stroke)
    }

    /// Strokes, oldest first.
    pub fn iter(&self) -> impl DoubleEndedIterator<Item = &Stroke> + ExactSizeIterator {
        self.strokes.iter().map(|(_, stroke)| stroke)
    }

    pub fn len(&self) -> usize {
        self.strokes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.strokes.is_empty()
    }

    /// Let `dt` seconds pass: everything dries a little.
    pub fn age(&mut self, dt: f32) {
        for (_, stroke) in &mut self.strokes {
            stroke.age += dt;
            stroke.drying += dt;
        }
    }

    /// Visit every stroke, dropping those `keep` returns false for.
    pub fn retain_mut(&mut self, mut keep: impl FnMut(&mut Stroke) -> bool) {
        self.strokes.retain_mut(|(_, stroke)| keep(stroke));
    }

    /// Take away the strokes within `radius` of `centre` whose ground is no
    /// longer there: what a blast carved out from under them. A stroke is
    /// kept while `ground` still has a surface within [`SCRAPE_TOLERANCE`]
    /// of where it lies.
    pub fn scrape(&mut self, centre: Point3<f32>, radius: f32, ground: &dyn ProbeTarget) {
        self.strokes.retain(|(_, stroke)| {
            if (stroke.start - centre).norm() > radius + stroke.reach() {
                return true;
            }
            let normal = stroke.normal.into_inner();
            let from = stroke.start + normal * SCRAPE_TOLERANCE;
            ground
                .raycast(from, -normal, 2.0 * SCRAPE_TOLERANCE)
                .is_some()
        });
    }

    pub fn clear(&mut self) {
        self.strokes.clear();
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::{Point3, Vector3};

    use super::*;
    use crate::stains::StainKind;

    fn dab(x: f32) -> Stroke {
        Stroke::dab(
            Point3::new(x, 0.0, 0.0),
            Vector3::y_axis(),
            0.3,
            StainKind::Cherry,
            0.0,
        )
    }

    #[test]
    fn the_oldest_goes_when_full() {
        let mut stains = Stains::default();
        let first = stains.add(dab(0.0)).unwrap();
        for i in 1..=STAIN_CAPACITY {
            stains.add(dab(i as f32));
        }
        assert_eq!(stains.len(), STAIN_CAPACITY);
        assert!(stains.stroke_mut(first).is_none());
        assert_eq!(stains.iter().next().unwrap().start.x, 1.0);
    }

    #[test]
    fn a_stroke_with_no_normal_is_refused() {
        let mut stains = Stains::default();
        let mut stroke = dab(0.0);
        stroke.normal = nalgebra::Unit::new_unchecked(Vector3::new(f32::NAN, 0.0, 0.0));
        assert!(stains.add(stroke).is_none());
        assert!(stains.is_empty());
    }

    /// Flat ground at y = 0 everywhere but a pit of radius 2 at the origin.
    struct Pitted;

    impl ProbeTarget for Pitted {
        fn raycast(
            &self,
            origin: Point3<f32>,
            direction: Vector3<f32>,
            length: f32,
        ) -> Option<crate::sensing::ProbeHit> {
            let floor = if origin.x.abs() < 2.0 { -2.0 } else { 0.0 };
            let t = (origin.y - floor) / -direction.y;
            (t >= 0.0 && t <= length).then(|| crate::sensing::ProbeHit {
                t: t / length,
                point: origin + direction * t,
                normal: Vector3::y(),
            })
        }
    }

    #[test]
    fn a_blast_scrapes_away_the_stains_it_carved_out() {
        let mut stains = Stains::default();
        stains.add(dab(0.5));
        stains.add(dab(3.0));
        stains.add(dab(30.0));
        stains.scrape(Point3::origin(), 3.0, &Pitted);
        let left: Vec<f32> = stains.iter().map(|s| s.start.x).collect();
        assert_eq!(left, vec![3.0, 30.0]);
    }

    #[test]
    fn a_stroke_is_found_by_its_id() {
        let mut stains = Stains::default();
        stains.add(dab(0.0));
        let id = stains.add(dab(5.0)).unwrap();
        stains.add(dab(9.0));
        assert_eq!(stains.stroke_mut(id).unwrap().start.x, 5.0);
    }
}
