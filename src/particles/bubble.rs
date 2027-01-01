//! A bubble rising through water.

use nalgebra::{Point3, Vector3, Vector4};

use super::particle::Particle;
use super::ramp::{ColourRamp, ColourStop};

/// How many times its first size a bubble is when it comes up: it swells as
/// the water over it thins.
const SWELLING: f32 = 1.5;

/// A bubble of `size` let go at `at`, `surface` being the height of the water
/// over it. It rises at `rise` m/s, going the way of `drift` as it does, and
/// is gone when it meets the surface.
///
/// Pale and half clear, so that the water's own colour shows through it and
/// between it and the next, and not so bright as to bloom.
pub fn bubble(
    at: Point3<f32>,
    surface: f32,
    rise: f32,
    drift: Vector3<f32>,
    size: f32,
) -> Particle {
    let ramp = ColourRamp::new(&[
        ColourStop::new(0.0, Vector4::new(0.68, 0.72, 0.72, 0.5)),
        ColourStop::new(0.8, Vector4::new(0.72, 0.75, 0.75, 0.45)),
        ColourStop::new(1.0, Vector4::new(0.74, 0.76, 0.76, 0.2)),
    ]);
    let seconds = (surface - at.y).max(0.0) / rise;
    let mut bubble = Particle::new(at.coords, drift + Vector3::y() * rise, size, seconds, ramp)
        .with_dynamics(0.0, 0.0);
    bubble.growth = SWELLING;
    bubble
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_bubble_is_gone_when_it_comes_up() {
        let surface = 2.0;
        let mut bubble = bubble(Point3::origin(), surface, 1.5, Vector3::x(), 0.05);
        let mut highest: f32 = 0.0;
        while !bubble.is_dead() {
            bubble.update(1.0 / 60.0, 9.81);
            highest = highest.max(bubble.position.y);
        }
        assert!((highest - surface).abs() < 0.05, "it got to {highest} m");
    }
}
