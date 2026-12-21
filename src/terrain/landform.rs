//! Landforms: heightfield shapes with natural outlines.
//!
//! Each shape is set in absolute heights and moves the ground one way only: a
//! [`Landmass`] raises it, a [`Channel`] or [`Basin`] lowers it. Order in the
//! feature list then reads like union and carve, and a later shape never
//! undoes an earlier one by accident:
//!
//! ```text
//!   Landmass (low, wide)  ── beaches and lowland
//!   Landmass (high, small) ── a massif standing on it, cliffs where `rise` is short
//!   Basin                 ── a tarn in its top
//!   Channel               ── the stream out of the tarn, falling where its bed steps
//! ```
//!
//! A [`Swell`] raises the ground too, but smoothly to a crest and back down
//! to the ground at its foot, with no edge anywhere: rolling ground, where a
//! landmass is land and its coast.
//!
//! A [`Keel`] is the same kind of shape from below: the underside a floating
//! island hangs on, which `terrain::underside` reads column by column.
//!
//! Outlines are kept from looking drawn by a domain warp: the sample point is
//! moved by smooth noise before its distance to the outline is measured, so a
//! straight edge wanders by up to `warp` metres.

use super::generation::point_to_segment_projection;
use crate::utils::noise::fbm_2d_periodic;

/// Wavelength of the warp's coarsest octave, in metres.
const WARP_WAVELENGTH: f32 = 12.0;
/// Wavelength of a landmass's relief's coarsest octave, in metres.
const RELIEF_WAVELENGTH: f32 = 16.0;
/// Seed offset between the two warp axes, so they move independently.
const WARP_AXIS_SEED: u32 = 101;
/// Seed offset of the relief from the warp.
const RELIEF_SEED: u32 = 211;
/// Wavelength of a keel's crags' coarsest octave, in metres.
const CRAG_WAVELENGTH: f32 = 7.0;
/// Seed offset of a keel's crags from its warp.
const CRAG_SEED: u32 = 307;
/// Seed offset of a keel's ribs from its warp.
const RIB_SEED: u32 = 409;
/// Share of a swell's width over which its spine's segments blend at a
/// bend, so the hill has no crease along the inside of the bend.
const SPINE_BLEND: f32 = 0.3;
/// The share of a swell's lean that may shorten its reach: a lean of full
/// length would stand the swell up as a wall.
const MAX_LEAN: f32 = 0.85;
/// The steepest slope of a swell's profile, `(1 − t²)²`, in rise per run
/// of `rise / reach`: at `t = 1/√3`.
pub const SWELL_STEEPEST: f32 = 1.5396;

/// Land rising inside an outline. See `TerrainFeature::Landmass`.
pub struct Landmass<'a> {
    pub outline: &'a [(f32, f32)],
    pub shore_height: f32,
    pub height: f32,
    pub rise: f32,
    pub skirt: f32,
    pub warp: f32,
    pub relief: f32,
    pub seed: u32,
}

impl Landmass<'_> {
    /// Height to add at (x, z) over the ground so far, never negative.
    pub fn contribute(&self, x: f32, z: f32, current: f32) -> f32 {
        let (wx, wz) = warp(x, z, self.warp, self.seed);
        let inland = signed_distance_to_outline(wx, wz, self.outline);
        let (target, weight) = if inland >= 0.0 {
            let risen = ramp(inland, self.rise);
            let relief = if self.relief > 0.0 {
                let f = 1.0 / RELIEF_WAVELENGTH;
                let n = fbm_2d_periodic(x * f, z * f, 4, 0.5, 2.0, self.seed + RELIEF_SEED, None);
                (n - 0.5) * 2.0 * self.relief * risen
            } else {
                0.0
            };
            (
                self.shore_height + (self.height - self.shore_height) * risen + relief,
                1.0,
            )
        } else if self.skirt > 0.0 {
            (self.shore_height, 1.0 - ramp(-inland, self.skirt))
        } else {
            return 0.0;
        };
        (weight * (target - current)).max(0.0)
    }
}

/// A watercourse cut along a polyline. See `TerrainFeature::Channel`.
pub struct Channel<'a> {
    pub points: &'a [(f32, f32, f32)],
    pub width: f32,
    pub bank: f32,
    pub warp: f32,
    pub seed: u32,
}

impl Channel<'_> {
    /// Height to add at (x, z) over the ground so far, never positive.
    pub fn contribute(&self, x: f32, z: f32, current: f32) -> f32 {
        let (wx, wz) = warp(x, z, self.warp, self.seed);
        let Some((distance, bed)) = self.nearest_bed(wx, wz) else {
            return 0.0;
        };
        let weight = 1.0 - ramp(distance - self.width * 0.5, self.bank);
        (weight * (bed - current)).min(0.0)
    }

    /// Distance to the centreline and the bed's height at its nearest point.
    fn nearest_bed(&self, x: f32, z: f32) -> Option<(f32, f32)> {
        self.points
            .windows(2)
            .map(|pair| {
                let ((ax, ay, az), (bx, by, bz)) = (pair[0], pair[1]);
                let (t, distance) = point_to_segment_projection(x, z, ax, az, bx, bz);
                (distance, ay + (by - ay) * t)
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
    }
}

/// Ground rising smoothly to a crest along a spine. See `TerrainFeature::Swell`.
pub struct Swell<'a> {
    pub spine: &'a [(f32, f32, f32)],
    pub width: f32,
    pub lean: Option<(f32, f32)>,
    pub warp: f32,
    pub seed: u32,
}

/// Where a swell's spine is nearest a point, blended across its segments.
struct SpineReach {
    /// Distance from the spine, m.
    distance: f32,
    /// Absolute height of the crest there.
    crest: f32,
    /// Unit direction in plan from the spine to the point; zero on it.
    away: (f32, f32),
}

impl Swell<'_> {
    /// Height to add at (x, z) over the ground so far, never negative.
    pub fn contribute(&self, x: f32, z: f32, current: f32) -> f32 {
        if self.width <= 0.0 {
            return 0.0;
        }
        let (wx, wz) = warp(x, z, self.warp, self.seed);
        let Some(near) = self.nearest(wx, wz) else {
            return 0.0;
        };
        let t = near.distance / self.reach(near.away);
        if t >= 1.0 {
            return 0.0;
        }
        let bump = (1.0 - t * t) * (1.0 - t * t);
        ((near.crest - current) * bump).max(0.0)
    }

    /// How far from the spine the swell reaches its foot, on the side
    /// `away` points to: `width`, shortened smoothly round toward the lean.
    pub fn reach(&self, away: (f32, f32)) -> f32 {
        let Some((lx, lz)) = self.lean else {
            return self.width;
        };
        let length = lx.hypot(lz).min(MAX_LEAN);
        if length <= 0.0 {
            return self.width;
        }
        let facing = (away.0 * lx + away.1 * lz) / lx.hypot(lz);
        self.width * (1.0 - length * (1.0 + facing) * 0.5)
    }

    /// Its steepest flank, in rise over run, and the spine point it falls
    /// from: each crest's rise over the lowest `ground` round its foot, on
    /// the profile's own steepness (`SWELL_STEEPEST`).
    pub fn steepest_flank(&self, ground: impl Fn(f32, f32) -> f32) -> (f32, (f32, f32)) {
        const BEARINGS: usize = 16;
        let mut steepest = (0.0, (0.0, 0.0));
        for &(x, crest, z) in self.spine {
            for i in 0..BEARINGS {
                let angle = i as f32 / BEARINGS as f32 * std::f32::consts::TAU;
                let away = (angle.cos(), angle.sin());
                let reach = self.reach(away);
                let foot = ground(x + away.0 * reach, z + away.1 * reach);
                let slope = SWELL_STEEPEST * (crest - foot).max(0.0) / reach.max(1e-3);
                if slope > steepest.0 {
                    steepest = (slope, (x, z));
                }
            }
        }
        steepest
    }

    /// The spine nearest (x, z). Segments meet by a smooth minimum of their
    /// distances, so the distance has no crease where the nearest segment
    /// changes, and the crest and direction are blended alike.
    fn nearest(&self, x: f32, z: f32) -> Option<SpineReach> {
        // A spine of one point is a segment of no length: a dome.
        let lone;
        let points = match self.spine {
            [point] => {
                lone = [*point; 2];
                &lone[..]
            }
            points => points,
        };
        let blend = (self.width * SPINE_BLEND).max(1e-3);
        points
            .windows(2)
            .map(|pair| {
                let ((ax, ay, az), (bx, by, bz)) = (pair[0], pair[1]);
                let (t, distance) = point_to_segment_projection(x, z, ax, az, bx, bz);
                let (cx, cz) = (ax + (bx - ax) * t, az + (bz - az) * t);
                let away = if distance > 1e-6 {
                    ((x - cx) / distance, (z - cz) / distance)
                } else {
                    (0.0, 0.0)
                };
                SpineReach {
                    distance,
                    crest: ay + (by - ay) * t,
                    away,
                }
            })
            .reduce(|a, b| {
                // Polynomial smooth minimum; `h` is how far it favours `a`.
                let h = (0.5 + 0.5 * (b.distance - a.distance) / blend).clamp(0.0, 1.0);
                let mix = |p: f32, q: f32| q + (p - q) * h;
                SpineReach {
                    distance: mix(a.distance, b.distance) - blend * h * (1.0 - h),
                    crest: mix(a.crest, b.crest),
                    away: (mix(a.away.0, b.away.0), mix(a.away.1, b.away.1)),
                }
            })
    }
}

/// A hollow with a level floor and an irregular rim. See `TerrainFeature::Basin`.
pub struct Basin {
    pub center: (f32, f32),
    pub radius: f32,
    pub floor: f32,
    pub warp: f32,
    pub seed: u32,
}

impl Basin {
    /// Height to add at (x, z) over the ground so far, never positive.
    pub fn contribute(&self, x: f32, z: f32, current: f32) -> f32 {
        let (wx, wz) = warp(x, z, self.warp, self.seed);
        let distance = (wx - self.center.0).hypot(wz - self.center.1);
        let half = self.radius * 0.5;
        let weight = 1.0 - ramp(distance - half, half);
        (weight * (self.floor - current)).min(0.0)
    }
}

/// The rock an island hangs on, inside an outline. See
/// `UndersideFeature::Keel`.
pub struct Keel<'a> {
    pub outline: &'a [(f32, f32)],
    pub rim: f32,
    pub bottom: f32,
    pub taper: f32,
    pub warp: f32,
    pub roughness: f32,
    /// Radius of the lip where the surface rolls over into the side, m.
    pub shoulder: f32,
    pub seed: u32,
}

/// A keel over one point (x, z).
#[derive(Debug, Clone, Copy)]
pub struct KeelSample {
    /// Height of the underside: `rim` on the outline and beyond it.
    pub underside: f32,
    /// Distance inside the (warped) outline, m; negative outside it.
    pub inland: f32,
}

impl Keel<'_> {
    /// The underside and the edge over (x, z).
    ///
    /// The underside falls from `rim` to `bottom` along a parabola of the
    /// distance inland, steepest at the outline and level at `taper`, so the
    /// belly leans in under the rim like a mountain upside down:
    ///
    /// ```text
    ///   rim    ─┐
    ///            ╲
    ///             ╲_
    ///   bottom      ╲____________
    ///           0         taper     inland
    /// ```
    ///
    /// Roughness moves the belly both ways. Inwards and outwards, it is ribs
    /// and gullies down the steep flanks under the rim, where a move up or
    /// down would hardly show; up and down, crags under the flat of the
    /// belly. Neither moves the outline, so the coast stays where the outline
    /// puts it, and a gully under it leaves the rim overhanging.
    pub fn sample(&self, x: f32, z: f32) -> KeelSample {
        let (wx, wz) = warp(x, z, self.warp, self.seed);
        let inland = signed_distance_to_outline(wx, wz, self.outline);
        let (ribs, crags) = if self.roughness > 0.0 {
            let f = 1.0 / CRAG_WAVELENGTH;
            let noise = |seed| (fbm_2d_periodic(x * f, z * f, 4, 0.5, 2.0, seed, None) - 0.5) * 2.0;
            (
                noise(self.seed + RIB_SEED) * self.roughness,
                noise(self.seed + CRAG_SEED) * self.roughness,
            )
        } else {
            (0.0, 0.0)
        };
        let reach = inland + ribs;
        let along = if self.taper <= 0.0 {
            if reach > 0.0 {
                1.0
            } else {
                0.0
            }
        } else {
            (reach / self.taper).clamp(0.0, 1.0)
        };
        let hang = 1.0 - (1.0 - along) * (1.0 - along);
        KeelSample {
            underside: self.rim + (self.bottom - self.rim + crags) * hang,
            inland,
        }
    }
}

/// The point (x, z) moved by smooth noise up to `amplitude` on each axis.
pub(super) fn warp(x: f32, z: f32, amplitude: f32, seed: u32) -> (f32, f32) {
    if amplitude <= 0.0 {
        return (x, z);
    }
    let f = 1.0 / WARP_WAVELENGTH;
    let along = |seed| (fbm_2d_periodic(x * f, z * f, 3, 0.5, 2.0, seed, None) - 0.5) * 2.0;
    (
        x + along(seed) * amplitude,
        z + along(seed + WARP_AXIS_SEED) * amplitude,
    )
}

/// Smoothstep of `distance / span`: 0 at or before zero, 1 at or past `span`.
/// A span of zero is a step.
fn ramp(distance: f32, span: f32) -> f32 {
    if span <= 0.0 {
        return if distance > 0.0 { 1.0 } else { 0.0 };
    }
    let t = (distance / span).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Distance from (x, z) to a closed outline: positive inside, negative outside.
pub(super) fn signed_distance_to_outline(x: f32, z: f32, outline: &[(f32, f32)]) -> f32 {
    let mut nearest = f32::INFINITY;
    let mut inside = false;
    for (i, &(ax, az)) in outline.iter().enumerate() {
        let (bx, bz) = outline[(i + 1) % outline.len()];
        nearest = nearest.min(point_to_segment_projection(x, z, ax, az, bx, bz).1);
        // Even-odd rule: count the edges a ray towards +x crosses.
        if (az > z) != (bz > z) && x < ax + (z - az) * (bx - ax) / (bz - az) {
            inside = !inside;
        }
    }
    if inside {
        nearest
    } else {
        -nearest
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SQUARE: [(f32, f32); 4] = [(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)];

    fn plain_landmass(skirt: f32) -> Landmass<'static> {
        Landmass {
            outline: &SQUARE,
            shore_height: 1.0,
            height: 9.0,
            rise: 4.0,
            skirt,
            warp: 0.0,
            relief: 0.0,
            seed: 0,
        }
    }

    const RIDGE: [(f32, f32, f32); 3] = [(-12.0, 5.0, 0.0), (0.0, 6.0, 0.0), (8.0, 4.0, 9.0)];

    fn plain_swell(spine: &[(f32, f32, f32)], lean: Option<(f32, f32)>) -> Swell<'_> {
        Swell {
            spine,
            width: 10.0,
            lean,
            warp: 0.0,
            seed: 0,
        }
    }

    /// The ground's height at (x, z) with the swell on flat ground at 1.
    fn swelled(swell: &Swell, x: f32, z: f32) -> f32 {
        1.0 + swell.contribute(x, z, 1.0)
    }

    /// Slope along +x at (x, z), by central differences.
    fn slope_x(swell: &Swell, x: f32, z: f32, step: f32) -> f32 {
        (swelled(swell, x + step, z) - swelled(swell, x - step, z)) / (2.0 * step)
    }

    #[test]
    fn a_dome_reaches_its_crest_on_its_spine_and_the_ground_at_its_foot() {
        let dome = [(0.0, 5.0, 0.0)];
        let swell = plain_swell(&dome, None);
        assert!((swelled(&swell, 0.0, 0.0) - 5.0).abs() < 1e-4);
        assert_eq!(swell.contribute(10.0, 0.0, 1.0), 0.0, "at its foot");
        assert_eq!(swell.contribute(0.0, -14.0, 1.0), 0.0, "past its foot");
    }

    #[test]
    fn a_swell_is_level_on_its_crest_and_at_its_foot() {
        // A crease on the crest or a kink at the foot is a slope that
        // jumps: a fine difference on either side of each would disagree.
        let dome = [(0.0, 5.0, 0.0)];
        let swell = plain_swell(&dome, None);
        for x in [0.0, 10.0, -10.0] {
            assert!(
                slope_x(&swell, x, 0.0, 0.01).abs() < 0.01,
                "slope {} at x {x}",
                slope_x(&swell, x, 0.0, 0.01)
            );
        }
    }

    #[test]
    fn a_ridge_has_no_crease_where_its_spine_bends() {
        // Across the inside of the bend the nearest segment changes; the
        // slope across that line must not jump.
        let swell = plain_swell(&RIDGE, None);
        let mut worst: f32 = 0.0;
        for i in 0..200 {
            let x = -2.0 + i as f32 * 0.02;
            let (a, b) = (
                slope_x(&swell, x, -4.0, 0.01),
                slope_x(&swell, x + 0.02, -4.0, 0.01),
            );
            worst = worst.max((a - b).abs());
        }
        assert!(worst < 0.02, "the slope jumps by {worst} over 2 cm");
    }

    #[test]
    fn its_steepest_flank_is_the_profiles_known_steepness() {
        let dome = [(0.0, 5.0, 0.0)];
        let swell = plain_swell(&dome, None);
        let steepest = (0..1000)
            .map(|i| slope_x(&swell, i as f32 * 0.01, 0.0, 0.005).abs())
            .fold(0.0, f32::max);
        let expected = SWELL_STEEPEST * 4.0 / 10.0;
        assert!(
            (steepest - expected).abs() < 0.01,
            "{steepest} against {expected}"
        );
    }

    #[test]
    fn a_lean_shortens_the_flank_it_points_to_and_keeps_the_other() {
        let dome = [(0.0, 5.0, 0.0)];
        let swell = plain_swell(&dome, Some((0.5, 0.0)));
        assert!((swell.reach((1.0, 0.0)) - 5.0).abs() < 1e-4);
        assert!((swell.reach((-1.0, 0.0)) - 10.0).abs() < 1e-4);
        let (steepest, _) = swell.steepest_flank(|_, _| 1.0);
        assert!(
            (steepest - SWELL_STEEPEST * 4.0 / 5.0).abs() < 1e-3,
            "{steepest}"
        );
        assert_eq!(swell.contribute(5.5, 0.0, 1.0), 0.0, "past the short foot");
        assert!(
            swell.contribute(-5.5, 0.0, 1.0) > 0.0,
            "inside the long one"
        );
    }

    #[test]
    fn a_swell_never_lowers_the_ground() {
        let swell = plain_swell(&RIDGE, Some((0.3, 0.4)));
        for i in 0..40 {
            for j in 0..40 {
                let (x, z) = (-20.0 + i as f32, -15.0 + j as f32);
                assert!(swell.contribute(x, z, 5.5) >= 0.0);
                assert_eq!(
                    swell.contribute(x, z, 7.0),
                    0.0,
                    "higher ground than its crest"
                );
            }
        }
    }

    #[test]
    fn two_swells_side_by_side_meet_in_a_saddle_below_their_crests() {
        let (west, east) = ([(-6.0, 5.0, 0.0)], [(6.0, 5.0, 0.0)]);
        let (west, east) = (plain_swell(&west, None), plain_swell(&east, None));
        let ground = |x: f32| {
            let h = 1.0 + west.contribute(x, 0.0, 1.0);
            h + east.contribute(x, 0.0, h)
        };
        let saddle = ground(0.0);
        assert!(saddle > 1.0 && saddle < 5.0, "saddle at {saddle}");
        assert!((ground(-6.0) - 5.0).abs() < 0.01 && (ground(6.0) - 5.0).abs() < 0.01);
    }

    #[test]
    fn a_landmass_stands_at_its_shore_on_the_outline_and_its_height_inland() {
        let land = plain_landmass(3.0);
        assert!((land.contribute(10.0, 0.0, -5.0) - 6.0).abs() < 1e-4);
        assert!((land.contribute(0.0, 0.0, -5.0) - 14.0).abs() < 1e-4);
        assert_eq!(land.contribute(14.0, 0.0, -5.0), 0.0, "past the skirt");
    }

    #[test]
    fn a_landmass_never_lowers_the_ground() {
        let land = plain_landmass(3.0);
        assert_eq!(land.contribute(0.0, 0.0, 20.0), 0.0);
    }

    #[test]
    fn a_channel_cuts_to_its_bed_and_steps_where_its_points_do() {
        // A fall from 5 m to 1 m over half a metre, at x = 10.
        let points = [
            (0.0, 5.0, 0.0),
            (10.0, 5.0, 0.0),
            (10.5, 1.0, 0.0),
            (20.0, 1.0, 0.0),
        ];
        let channel = Channel {
            points: &points,
            width: 2.0,
            bank: 1.0,
            warp: 0.0,
            seed: 0,
        };
        let ground = 8.0;
        assert!((ground + channel.contribute(5.0, 0.0, ground) - 5.0).abs() < 1e-4);
        assert!((ground + channel.contribute(15.0, 0.5, ground) - 1.0).abs() < 1e-4);
        assert_eq!(channel.contribute(5.0, 3.0, ground), 0.0, "past the bank");
        assert_eq!(
            channel.contribute(5.0, 0.0, 2.0),
            0.0,
            "below the bed it is left alone"
        );
    }

    #[test]
    fn a_keel_hangs_from_its_rim_on_the_outline_to_its_bottom_past_its_taper() {
        let keel = Keel {
            outline: &SQUARE,
            rim: 2.0,
            bottom: -10.0,
            taper: 6.0,
            warp: 0.0,
            roughness: 0.0,
            shoulder: 0.0,
            seed: 0,
        };
        let edge = keel.sample(10.0, 0.0);
        assert!(edge.inland.abs() < 1e-4);
        assert!((edge.underside - 2.0).abs() < 1e-4);
        assert!((keel.sample(0.0, 0.0).underside + 10.0).abs() < 1e-4);
        let outside = keel.sample(12.0, 0.0);
        assert!((outside.inland + 2.0).abs() < 1e-4);
        assert!((outside.underside - 2.0).abs() < 1e-4);
        // Steepest at the rim, level at the end: the first quarter of the
        // taper falls seven times as far as the last.
        let fallen = |inland: f32| 2.0 - keel.sample(10.0 - inland, 0.0).underside;
        let (first, last) = (fallen(1.5), fallen(6.0) - fallen(4.5));
        assert!((first / last - 7.0).abs() < 1e-3, "{first} then {last}");
    }

    #[test]
    fn a_basin_is_level_over_its_inner_half() {
        let basin = Basin {
            center: (0.0, 0.0),
            radius: 6.0,
            floor: -2.0,
            warp: 0.0,
            seed: 0,
        };
        assert!((basin.contribute(2.9, 0.0, 3.0) + 5.0).abs() < 1e-4);
        assert_eq!(basin.contribute(6.0, 0.0, 3.0), 0.0);
    }
}
