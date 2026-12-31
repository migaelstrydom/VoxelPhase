//! Where each authored body of water actually ends up.
//!
//! A `Pool` is a seed and a surface level. The field fills its hollow from
//! the seed, but never above where the hollow spills: water above that would
//! run off, so the level opens with the pool at its lip instead. Nothing else
//! in the pipeline says so, so it is reported here, with where each pool
//! stands once the level has opened.
//!
//! A pool a spring feeds comes to rest a head over its lip, at a level only
//! the water running can tell. Authored there it opens at rest; anywhere else
//! it drains or fills in play. So the water is run on until it rests, and the
//! level each pool came to is reported, to be copied into the level.

use nalgebra::Point3;

use crate::level::{Level, WaterBody};
use crate::terrain::TerrainWorld;
use crate::water::field::{pool_seed, SpillLevels, WET_DEPTH};
use crate::water::geometry::SpanIndex;
use crate::water::WaterWorld;

use super::report::{Report, Section};

/// Farthest below its authored surface a pool may open, and farthest from
/// where it opens it may come to rest, m.
const POOL_TOLERANCE: f32 = 0.05;

/// Frame the water is run on at to find where it rests, s: the longest it
/// takes in one go.
const REST_FRAME: f32 = 0.1;

/// Frames a pool's level is averaged over, 30 s: waves cross it all the while.
const REST_WINDOW: usize = 300;

/// Windows the water is run on for at most: a wide lake opened far off its
/// level takes a quarter of an hour to drain to it.
const REST_WINDOWS: usize = 30;

/// Least a pool's level moves from one window to the next while it is still
/// draining or filling, m.
const REST_CREEP: f32 = 0.001;

/// Place every body and report where each went.
///
/// Returns `None` for a level without water, so the section is simply absent
/// rather than empty.
pub fn check_water(level: &Level, terrain: &TerrainWorld, report: &mut Report) -> Option<Section> {
    let config = level.water.as_ref()?;
    let mut section = Section::new("Water");

    if let Some(ocean) = &config.ocean {
        section.row(
            "Ocean",
            format!(
                "sea level {:.1}, open to {:?}",
                ocean.level, ocean.open_edges
            ),
        );
    }

    let mut world = WaterWorld::from_config(config, terrain);
    let field = world.field();
    let (graph, cells) = (field.graph(), field.cells());
    let spill = SpillLevels::find(graph, cells, field.sea().as_ref());
    let (settled, took) = world.opened();
    section.row(
        "Opening",
        format!(
            "{:.0} m³ after {:.0} s settled, in {:.2} s",
            world.volume(),
            settled.seconds,
            took.as_secs_f64()
        ),
    );
    if !settled.still {
        report.warn(
            "water",
            format!(
                "the water did not come to rest in {:.0} s; the level opens still settling",
                settled.seconds
            ),
        );
    }

    let pools = config.bodies.iter().filter_map(|body| match body {
        WaterBody::Pool {
            seed,
            surface_level,
        } => Some((*seed, *surface_level)),
        _ => None,
    });
    let mut pooled = Vec::new();
    for (i, ((x, z), authored)) in pools.enumerate() {
        let name = format!("Pool {i}");
        let Some(span) = pool_seed(graph, x, z, authored) else {
            report.error(
                "water",
                format!("pool at ({x:.1}, {z:.1}) has no ground under {authored:.2} to fill"),
            );
            section.row(name, "no ground to fill".to_string());
            continue;
        };
        let spills = spill.at(cells, graph, span);
        let at = cells
            .index(graph, span.column, span.ordinal)
            .filter(|&at| cells.depth(at) > WET_DEPTH);
        let stands = at.map(|at| cells.surface(at) as f32);
        let spill_text = if spills.is_finite() {
            format!("spills at {spills:.2}")
        } else {
            "sealed".to_string()
        };
        let stands_text = stands.map_or("dry".to_string(), |s| format!("stands at {s:.2}"));
        section.row(
            name,
            format!("authored {authored:.2} at ({x:.1}, {z:.1}) · {spill_text} · {stands_text}"),
        );
        if stands.is_none_or(|s| s < authored - POOL_TOLERANCE) {
            report.error(
                "water",
                format!(
                    "pool at ({x:.1}, {z:.1}): authored at {authored:.2}, opens {stands_text} \
                     ({spill_text}). Raise the lip or lower the surface."
                ),
            );
        }
        if let (Some(at), Some(stands)) = (at, stands) {
            pooled.push(PoolCell { at, x, z, stands });
        }
    }

    for (i, source) in field.sources().iter().enumerate() {
        let p = source.origin;
        let name = format!("Source {i}");
        let lands = source.landing.first().map(|&at| {
            let (lx, lz) = cells.span(at).column.centre();
            Point3::new(lx, cells.bed(at), lz)
        });
        let text = match lands {
            Some(at) => format!(
                "{:.2} m³/s from ({:.1}, {:.1}, {:.1}), lands at ({:.1}, {:.1}, {:.1})",
                source.discharge, p.x, p.y, p.z, at.x, at.y, at.z
            ),
            None => {
                report.warn(
                    "water",
                    format!(
                        "source at ({:.1}, {:.1}, {:.1}) falls out of the world",
                        p.x, p.y, p.z
                    ),
                );
                format!(
                    "{:.2} m³/s from ({:.1}, {:.1}, {:.1}), lands nowhere",
                    source.discharge, p.x, p.y, p.z
                )
            }
        };
        section.row(name, text);
    }

    let repaired: Vec<_> = field.repaired_columns().collect();
    if let Some(first) = repaired.first() {
        let (x, z) = first.centre();
        report.error(
            "water",
            format!(
                "{} columns needed a parity repair, the first at ({x:.2}, {z:.2}): the terrain mesh \
                 has an open edge there",
                repaired.len()
            ),
        );
    }

    let volume = world.volume();
    let error = field.ledger().error(volume);
    if error.abs() > 1.0e-6 * volume.max(1.0) {
        report.error(
            "water",
            format!("the water ledger is out by {error:+.3e} m³ at load"),
        );
    }

    // Water nothing feeds already rests.
    if !field.sources().is_empty() {
        check_rest_levels(&mut world, &pooled, report, &mut section);
    }

    section.note(
        "Each pool fills its hollow from its seed, no higher than where the hollow spills; \
         the level then settles as it opens. A pool authored above its spill opens at it, \
         unless a spring feeds it: then it opens as authored.",
    );
    Some(section)
}

/// The cell a pool is seeded in, and where the level opens with it.
struct PoolCell {
    at: SpanIndex,
    /// The seed, as authored.
    x: f32,
    z: f32,
    /// Its surface as the level opens, m.
    stands: f32,
}

/// Report the level each pool comes to rest at, and warn of those that open
/// off it.
fn check_rest_levels(
    world: &mut WaterWorld,
    pools: &[PoolCell],
    report: &mut Report,
    section: &mut Section,
) {
    let rests = rest_levels(world, pools);
    for (pool, rest) in pools.iter().zip(rests) {
        let PoolCell { x, z, stands, .. } = pool;
        let off = rest - stands;
        section.row(
            format!("Rest at ({x:.1}, {z:.1})"),
            format!("{rest:.2}, {off:+.2} from where it opens"),
        );
        if off.abs() > POOL_TOLERANCE {
            report.warn(
                "water",
                format!(
                    "pool at ({x:.1}, {z:.1}) opens at {stands:.2} and comes to rest at \
                     {rest:.2} in play. Author its surface at {rest:.2}."
                ),
            );
        }
    }
}

/// Run the water on until no pool creeps, or for `REST_WINDOWS`, and read the
/// level of each.
fn rest_levels(world: &mut WaterWorld, pools: &[PoolCell]) -> Vec<f32> {
    let mut levels: Vec<f32> = pools.iter().map(|pool| pool.stands).collect();
    for _ in 0..REST_WINDOWS {
        let mut sums = vec![0.0; pools.len()];
        for _ in 0..REST_WINDOW {
            world.step(REST_FRAME);
            let cells = world.field().cells();
            for (sum, pool) in sums.iter_mut().zip(pools) {
                *sum += cells.surface(pool.at);
            }
        }
        let now = sums.iter().map(|sum| (sum / REST_WINDOW as f64) as f32);
        let before = std::mem::replace(&mut levels, now.collect());
        let mut moved = levels.iter().zip(&before).map(|(now, before)| now - before);
        if moved.all(|by| by.abs() < REST_CREEP) {
            break;
        }
    }
    levels
}

#[cfg(all(test, feature = "level_scenarios"))]
mod tests {
    use super::*;
    use crate::level::load_level;
    use crate::level::loader::shipped_levels;
    use crate::level_check::build_terrain;

    /// Every pool a spring feeds is authored where it comes to rest.
    #[test]
    fn fed_pools_open_where_they_rest() {
        let mut fed = 0;
        for path in shipped_levels() {
            let level = load_level(&path).expect("shipped level should load");
            let bodies = level.water.iter().flat_map(|water| &water.bodies);
            let has = |of: fn(&WaterBody) -> bool| bodies.clone().any(of);
            let springs =
                has(|body| matches!(body, WaterBody::Spring { .. } | WaterBody::SkySource { .. }));
            if !springs || !has(|body| matches!(body, WaterBody::Pool { .. })) {
                continue;
            }
            fed += 1;
            let mut report = Report::default();
            check_water(&level, &build_terrain(&level), &mut report);
            let off: Vec<_> = (report.findings.iter())
                .filter(|finding| finding.message.contains("comes to rest"))
                .collect();
            assert!(off.is_empty(), "{}: {off:?}", path.display());
        }
        assert!(fed > 0, "no shipped level has a pool a spring feeds");
    }
}
