//! Checks on a level's heightfield ground: swells too steep to walk up.

use traversal_planner::GaitParams;

use crate::level::Level;
use crate::terrain::generation::{height_at, swells};

use super::report::Report;

/// Warns of each swell whose steepest flank is steeper than the traversal
/// planner will walk: a hill meant to be rolled over that stands as a wall.
pub fn check_swells(level: &Level, report: &mut Report) {
    let limit = GaitParams::default()
        .body
        .max_ground_slope_degrees
        .to_radians()
        .tan();
    for segment in &level.segments {
        let terrain = &segment.terrain;
        for swell in swells(terrain) {
            let (slope, (x, z)) = swell.steepest_flank(|x, z| height_at(x, z, terrain));
            if slope > limit {
                report.warn(
                    "ground",
                    format!(
                        "the swell from ({x:.1}, {z:.1}) in segment \"{}\" falls at {:.0}°, steeper \
                         than the {:.0}° a body walks up: widen it or lower its crest",
                        segment.name,
                        slope.atan().to_degrees(),
                        limit.atan().to_degrees(),
                    ),
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::level::loader::parse_level;

    /// The warnings for a flat level at 0 with one swell, `crest` high and
    /// `width` wide.
    fn warnings_for(crest: f32, width: f32) -> Vec<String> {
        let level = parse_level(&format!(
            r#"Level(
                name: "Swell",
                segments: [(
                    name: "main",
                    terrain: Terrain(
                        voxel_size: 1.0,
                        bounds: (min: (-32.0, -32.0, -32.0), max: (32.0, 32.0, 32.0)),
                        base_height: 0.0,
                        features: [Swell(spine: [(0.0, {crest}, 0.0)], width: {width})],
                    ),
                )],
                placements: [Root(segment: "main")],
                player_spawn: (-20.0, 2.0, 0.0),
            )"#
        ))
        .expect("swell level should parse");
        let mut report = Report::default();
        check_swells(&level, &mut report);
        report.findings.iter().map(|f| f.message.clone()).collect()
    }

    #[test]
    fn a_swell_too_steep_to_walk_up_is_reported() {
        // 6 m over 6 m: about 57° at its steepest.
        let warnings = warnings_for(6.0, 6.0);
        assert!(
            warnings.iter().any(|w| w.contains("steeper than")),
            "a 57° swell went unreported: {warnings:?}"
        );
    }

    #[test]
    fn a_gentle_swell_is_silent() {
        // 4 m over 12 m: about 27°.
        assert!(warnings_for(4.0, 12.0).is_empty());
    }
}
