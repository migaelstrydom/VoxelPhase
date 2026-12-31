//! What no frame of a level's water may show, whatever was done to it.

use crate::rendering::water::{indexed_within, worst_stray, RiverMesh};
use crate::terrain::TerrainWorld;
use crate::water::geometry::{Span, SpanRasteriser};
use crate::water::WaterWorld;

/// Deepest below zero a cell may stand, m: rounding, as the field's own
/// tests allow.
const NEGATIVE_DEPTH: f64 = -1.0e-9;

/// Most a ledger may be out by, as a share of the water held.
const LEDGER_TOLERANCE: f64 = 1.0e-6;

/// Fastest water any level could make, m/s: a fall of some twenty metres.
const MAX_SPEED: f32 = 20.0;

/// Furthest a cell's water may stand over its roof, m, and a fall's water
/// come down above its lip, m. Either reads as water where none can be: a
/// level far over a slab, a landing on the ground above a hole.
const OVER_ROOF: f64 = 0.05;
const LANDED_ABOVE: f32 = 0.05;

/// Furthest a floor or roof may be from where a fresh look at the terrain
/// finds it, m.
const SAME_GROUND: f32 = 1.0e-3;

/// What is wrong with the field: depths, ledger, speeds, roofs, landings.
pub fn field_faults(water: &WaterWorld) -> Vec<String> {
    let field = water.field();
    let mut faults = Vec::new();
    let (shallowest, finite) = field.health();
    if !finite {
        faults.push("a depth or discharge is not finite".to_string());
    }
    if shallowest < NEGATIVE_DEPTH {
        faults.push(format!("a cell holds {shallowest:.3e} m"));
    }
    let volume = water.volume();
    let error = field.ledger().error(volume);
    if error.abs() > LEDGER_TOLERANCE * volume.max(1.0) {
        faults.push(format!(
            "the ledger is out by {error:+.3e} m³ of {volume:.1}"
        ));
    }
    let speed = field.max_speed();
    if speed > MAX_SPEED {
        faults.push(format!("water runs at {speed:.1} m/s"));
    }
    let over = field.over_roof();
    if over > OVER_ROOF {
        faults.push(format!("a cell stands {over:.2} m over its roof"));
    }
    let rise = field.highest_landing();
    if rise > LANDED_ABOVE {
        faults.push(format!("a fall lands {rise:.2} m above its lip"));
    }
    faults
}

/// What is wrong with `mesh`, `water`'s as drawn: a triangle of vertices it
/// has not got, or water drawn where there is none. Every vertex is asked
/// about, which is slow.
pub fn mesh_faults(mesh: &RiverMesh, water: &WaterWorld) -> Vec<String> {
    if !indexed_within(mesh) {
        return vec!["the drawn mesh has a triangle of vertices it has not got".to_string()];
    }
    let stray = worst_stray(mesh, water).map(|stray| {
        format!(
            "a {:?} vertex at ({:.1}, {:.1}, {:.1}) is drawn {:.2} m over its water",
            stray.drawn, stray.at.x, stray.at.y, stray.at.z, stray.over
        )
    });
    stray.into_iter().collect()
}

/// Where the water, once it has followed every blast, still stands on or under
/// ground that has been blown away: the columns that a fresh look at `terrain`
/// finds dug deeper or opened higher. The other way round is no fault: the
/// water holds a floor down where a pocket opened under a ledge
/// (`SpanRasteriser`). Looks at the whole level, so it is for the end of a
/// run, not for a frame.
pub fn ground_faults(water: &WaterWorld, terrain: &TerrainWorld) -> Vec<String> {
    let kept = water.field().graph();
    let (_, fresh) = SpanRasteriser::build(terrain);
    let left = |kept: &[Span], fresh: &[Span]| {
        if kept.len() != fresh.len() {
            return f32::INFINITY;
        }
        let spans = kept.iter().zip(fresh);
        spans
            .map(|(kept, fresh)| {
                let roof = if kept.ceiling < fresh.ceiling {
                    fresh.ceiling - kept.ceiling
                } else {
                    0.0
                };
                (kept.bed - fresh.bed)
                    .max(kept.floor_c - fresh.floor_c)
                    .max(roof)
            })
            .fold(0.0, f32::max)
    };
    let columns = fresh.chunk_coords().flat_map(|chunk| chunk.columns());
    let wrong: Vec<_> = columns
        .map(|column| (left(kept.spans(column), fresh.spans(column)), column))
        .filter(|(most, _)| *most > SAME_GROUND)
        .collect();
    let worst = wrong.iter().max_by(|a, b| a.0.total_cmp(&b.0));
    let fault = worst.map(|(most, column)| {
        let (x, z) = column.centre();
        format!(
            "the water stands on ground that is gone in {} columns, most at ({x:.1}, {z:.1}): {}",
            wrong.len(),
            if most.is_finite() {
                format!("{most:.2} m")
            } else {
                "a whole opening".to_string()
            }
        )
    });
    fault.into_iter().collect()
}
