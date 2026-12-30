//! Small curves and constants shared across the crate.

/// The golden angle, radians: turned by it from each to the next, no two of a
/// row of things set round a middle ever line up.
pub const GOLDEN_ANGLE: f32 = 2.399_963;

/// 0 below `from`, 1 above `to`, and a Hermite ease between them with no
/// slope at either end (GLSL's `smoothstep`).
pub fn smoothstep(from: f32, to: f32, x: f32) -> f32 {
    let t = ((x - from) / (to - from)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_eases_from_nothing_to_whole_with_no_slope_at_either_end() {
        assert_eq!(smoothstep(1.0, 3.0, 0.0), 0.0);
        assert_eq!(smoothstep(1.0, 3.0, 2.0), 0.5);
        assert_eq!(smoothstep(1.0, 3.0, 5.0), 1.0);
        let slope = (smoothstep(1.0, 3.0, 1.001) - smoothstep(1.0, 3.0, 1.0)) / 0.001;
        assert!(slope.abs() < 0.01);
    }
}
