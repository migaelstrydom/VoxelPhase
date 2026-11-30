//! Every stain in the world: the ECS resource that whatever leaves a mark
//! writes to, and the renderer reads.

use std::collections::VecDeque;

use super::stroke::Stroke;

/// The most strokes kept. The oldest goes when a new one would pass it;
/// the GPU table is sized to match (`rendering::stain_buffer`).
pub const STAIN_CAPACITY: usize = 2048;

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
        }
    }

    /// Visit every stroke, dropping those `keep` returns false for.
    pub fn retain_mut(&mut self, mut keep: impl FnMut(&mut Stroke) -> bool) {
        self.strokes.retain_mut(|(_, stroke)| keep(stroke));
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

    #[test]
    fn a_stroke_is_found_by_its_id() {
        let mut stains = Stains::default();
        stains.add(dab(0.0));
        let id = stains.add(dab(5.0)).unwrap();
        stains.add(dab(9.0));
        assert_eq!(stains.stroke_mut(id).unwrap().start.x, 5.0);
    }
}
