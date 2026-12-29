//! How well the character got across a station: speed lost, snags, bounce,
//! foot slip, and whether it got across at all.
//!
//! ```text
//!   Station (where, along which way) ─┐
//!                                     ├─▶ summarise ─▶ TraversalSummary ─▶ row
//!   FrameRecord per frame ────────────┘                    │
//!                     several, from staggered starts ──────┴─▶ TraversalSpread ─▶ row
//! ```
//!
//! Everything is read off the recorded frames: the summary is a pure function
//! of a take, so a run can be judged again with different thresholds without
//! running the game again.

use nalgebra::{Point3, Vector3};

use super::record::FrameRecord;

/// A stretch of route a traversal scenario measures the character across.
///
/// Positions are distances along `axis` from the world origin, so a station on
/// a lane running along +x is just the x range of its obstacle.
#[derive(Clone, Copy, Debug)]
pub struct Station {
    /// Horizontal unit direction the character crosses the station in.
    pub axis: Vector3<f32>,
    /// Where the station begins: the lip's face, the bridge's first beam end.
    pub enter: f32,
    /// Where it ends: past this, the character has got across.
    pub leave: f32,
}

impl Station {
    /// A station across `enter..leave` of a lane running along +x.
    pub fn along_x(enter: f32, leave: f32) -> Self {
        Self {
            axis: Vector3::x(),
            enter,
            leave,
        }
    }

    /// How far along the station's axis `point` is.
    fn along(&self, point: &Point3<f32>) -> f32 {
        point.coords.dot(&self.axis)
    }

    /// Whether `along` lies in the window the summary judges: the station and
    /// a margin either side for the approach and the recovery.
    fn in_window(&self, along: f32) -> bool {
        along >= self.enter - WINDOW_MARGIN && along <= self.leave + WINDOW_MARGIN
    }
}

/// Distance before and after a station that still counts towards it, in
/// metres: a body brakes before a lip it hits and recovers after it.
const WINDOW_MARGIN: f32 = 1.0;

/// Fraction of the commanded speed a frame may fall short by before it counts
/// as a snag.
const SNAG_SHORTFALL: f32 = 0.2;

/// Planar distance a plant may move between frames and still be the same
/// plant, in metres: the placer settles an anchor onto the ground it probes.
const POP_DISTANCE: f32 = 0.05;

/// How far above or below the floor under it a foot may plant and still be
/// on it, in metres: past this it stands on nothing, as over a gap.
const OFF_FOOTING: f32 = 0.05;

/// How far a swinging foot's planned footfall may move between frames and
/// not count as the plan changing its mind under it, in metres: a cell of
/// the planner's lattice and the settling of a footfall onto it.
const LATE_MOVE: f32 = 0.05;

/// Where the feet landed across a station: on footing or not, and how far
/// from where the traversal plan had them land; and how often the plan moved
/// a footfall a foot was already swinging to.
#[derive(Clone, Copy, Debug, Default)]
pub struct FootfallSummary {
    /// Plants made: a foot coming down after a step.
    pub plants: usize,
    /// Plants not on the floor under them: over a gap, or held off it.
    pub off_footing: usize,
    /// Plants made with a plan landing that foot, the frame before.
    pub planned: usize,
    /// Summed planar distance of those plants from the plan's footfall, in m.
    pub total_miss: f32,
    /// Largest such distance, in m.
    pub worst_miss: f32,
    /// Frames on which a swinging foot's planned footfall moved further than
    /// `LATE_MOVE` from where the frame before had it.
    pub late_moves: usize,
    /// Largest such move, in m.
    pub worst_move: f32,
    /// Those of `late_moves` made on a frame whose plan dropped the last
    /// one's commitment.
    pub moves_diverged: usize,
}

impl FootfallSummary {
    /// Each foot's plants among `frames`, each judged against the frame
    /// before it.
    pub(super) fn of<'a>(frames: impl Iterator<Item = (&'a FrameRecord, &'a FrameRecord)>) -> Self {
        let mut summary = Self::default();
        for (frame, previous) in frames {
            for (now, before) in frame.feet.iter().zip(&previous.feet) {
                if let (false, false, Some(planned), Some(was)) =
                    (now.planted, before.planted, now.planned, before.planned)
                {
                    let moved = planar_distance(&planned, &was);
                    if moved > LATE_MOVE {
                        summary.late_moves += 1;
                        summary.moves_diverged += usize::from(frame.plan_diverged);
                        summary.worst_move = summary.worst_move.max(moved);
                    }
                }
                if !now.planted || before.planted {
                    continue;
                }
                summary.plants += 1;
                if now
                    .ground
                    .is_none_or(|ground| (now.anchor.y - ground).abs() > OFF_FOOTING)
                {
                    summary.off_footing += 1;
                }
                if let Some(planned) = before.planned {
                    let miss = planar_distance(&now.anchor, &planned);
                    summary.planned += 1;
                    summary.total_miss += miss;
                    summary.worst_miss = summary.worst_miss.max(miss);
                }
            }
        }
        summary
    }

    /// Both summaries together.
    pub(super) fn merged(self, other: Self) -> Self {
        Self {
            plants: self.plants + other.plants,
            off_footing: self.off_footing + other.off_footing,
            planned: self.planned + other.planned,
            total_miss: self.total_miss + other.total_miss,
            worst_miss: self.worst_miss.max(other.worst_miss),
            late_moves: self.late_moves + other.late_moves,
            worst_move: self.worst_move.max(other.worst_move),
            moves_diverged: self.moves_diverged + other.moves_diverged,
        }
    }

    /// Column headings for `columns`.
    pub(super) fn header() -> String {
        format!(
            "{:>7} {:>5} {:>8} {:>7} {:>8}",
            "off", "miss", "miss_max", "moved", "move_max"
        )
    }

    pub(super) fn columns(&self) -> String {
        let off = format!("{}/{}", self.off_footing, self.plants);
        let moved = format!("{}/{}", self.late_moves, self.moves_diverged);
        if self.planned == 0 {
            return format!("{off:>7} {:>5} {:>8} {:>7} {:>8}", "-", "-", "-", "-");
        }
        format!(
            "{off:>7} {:5.2} {:8.2} {moved:>7} {:8.2}",
            self.total_miss / self.planned as f32,
            self.worst_miss,
            self.worst_move
        )
    }
}

/// How the character fared across one station.
#[derive(Clone, Copy, Debug)]
pub struct TraversalSummary {
    /// Whether the body ended the run past the station's far end.
    pub crossed: bool,
    /// Planar speed the intent asked for while crossing, in m/s.
    pub asked: f32,
    /// Lowest planar speed the body travelled at in the window while the
    /// intent pushed, in m/s.
    pub min_speed: f32,
    /// Seconds from the body reaching the station to leaving it, if it did.
    pub crossing_time: Option<f32>,
    /// Seconds the crossing takes at the asked speed.
    pub ideal_time: f32,
    /// Frames in the window where the intent pushed and the body travelled
    /// more than `SNAG_SHORTFALL` slower than it asked.
    pub snag_frames: usize,
    /// Runs of consecutive snag frames: how many separate times it caught.
    pub snags: usize,
    /// Frames in the window the Support Set was not holding the body up.
    pub airborne_frames: usize,
    /// Largest upward body speed in the window, in m/s: the hop a lip throws.
    pub peak_rise: f32,
    /// Largest downward body speed in the window, in m/s.
    pub peak_drop: f32,
    /// RMS of the body's vertical acceleration in the window, in m/s²: bounce
    /// and jitter. Steady climbing on an even slope contributes nothing.
    pub rms_vertical_accel: f32,
    /// Largest horizontal distance a drawn foot moved in one frame while
    /// holding the same plant on a grounded body, in m.
    pub worst_foot_slip: f32,
    /// Total horizontal distance drawn feet slid off their plants in the
    /// window, in m.
    pub total_foot_slip: f32,
    /// Times a foot's plant moved without a step: planted on both frames, but
    /// anchored somewhere else. The drawn foot jumps with it.
    pub foot_pops: usize,
    /// Frames the summary judged.
    pub window_frames: usize,
    /// Where the feet landed.
    pub footfalls: FootfallSummary,
}

/// Judge `frames` across `station`.
pub fn summarise(frames: &[FrameRecord], station: &Station) -> TraversalSummary {
    let crossed = frames
        .last()
        .is_some_and(|f| station.along(&f.body) >= station.leave);
    let reached = |line: f32| {
        frames
            .iter()
            .find(|f| station.along(&f.body) >= line)
            .map(|f| f.time)
    };
    let crossing_time = reached(station.enter)
        .zip(reached(station.leave))
        .map(|(enter, leave)| leave - enter);

    // The window ends at the first frame past its far edge, so a body that
    // gets across is not judged on the run-out.
    let window: Vec<(usize, &FrameRecord)> = frames
        .iter()
        .enumerate()
        .skip_while(|(_, f)| station.along(&f.body) < station.enter - WINDOW_MARGIN)
        .take_while(|(_, f)| station.in_window(station.along(&f.body)))
        .collect();

    let asked = window
        .iter()
        .map(|(_, f)| f.asked_speed)
        .fold(0.0, f32::max);
    let pushing = |f: &FrameRecord| f.asked_speed > 0.0;

    let min_speed = window
        .iter()
        .filter(|(_, f)| pushing(f))
        .map(|&(i, _)| travel_speed(frames, i))
        .fold(f32::INFINITY, f32::min);

    let snagged = |i: usize| {
        let f = &frames[i];
        pushing(f) && travel_speed(frames, i) < f.asked_speed * (1.0 - SNAG_SHORTFALL)
    };
    let snag_frames = window.iter().filter(|&&(i, _)| snagged(i)).count();
    let snags = window
        .iter()
        .filter(|&&(i, _)| snagged(i) && (i == 0 || !snagged(i - 1)))
        .count();

    let airborne_frames = window.iter().filter(|(_, f)| !f.grounded).count();
    let peak_rise = window.iter().map(|(_, f)| f.velocity.y).fold(0.0, f32::max);
    let peak_drop = window
        .iter()
        .map(|(_, f)| -f.velocity.y)
        .fold(0.0, f32::max);

    let mut accel_squares = 0.0;
    let mut accel_samples = 0;
    let mut worst_foot_slip: f32 = 0.0;
    let mut total_foot_slip = 0.0;
    let mut foot_pops = 0;
    for &(i, frame) in window.iter().filter(|(i, _)| *i > 0) {
        let previous = &frames[i - 1];
        let dt = frame.time - previous.time;
        if dt > 0.0 {
            let accel = (frame.velocity.y - previous.velocity.y) / dt;
            accel_squares += accel * accel;
            accel_samples += 1;
        }
        for (now, before) in frame.feet.iter().zip(&previous.feet) {
            if !(now.planted && before.planted) {
                continue;
            }
            if planar_distance(&now.anchor, &before.anchor) > POP_DISTANCE {
                foot_pops += 1;
            } else if frame.grounded && previous.grounded {
                let slip = planar_distance(&now.position, &before.position);
                worst_foot_slip = worst_foot_slip.max(slip);
                total_foot_slip += slip;
            }
        }
    }
    let footfalls = FootfallSummary::of(
        window
            .iter()
            .filter(|(i, _)| *i > 0)
            .map(|&(i, frame)| (frame, &frames[i - 1])),
    );
    let rms_vertical_accel = if accel_samples > 0 {
        (accel_squares / accel_samples as f32).sqrt()
    } else {
        0.0
    };

    TraversalSummary {
        crossed,
        asked,
        min_speed: if min_speed.is_finite() {
            min_speed
        } else {
            0.0
        },
        crossing_time,
        ideal_time: if asked > 0.0 {
            (station.leave - station.enter) / asked
        } else {
            0.0
        },
        snag_frames,
        snags,
        airborne_frames,
        peak_rise,
        peak_drop,
        rms_vertical_accel,
        worst_foot_slip,
        total_foot_slip,
        foot_pops,
        window_frames: window.len(),
        footfalls,
    }
}

/// Planar speed of the body over the frame ending at `frames[i]`, from how far
/// it moved rather than the velocity the solver left it with: a body wedged
/// against a contact can keep a velocity it never travels at.
fn travel_speed(frames: &[FrameRecord], i: usize) -> f32 {
    let frame = &frames[i];
    let Some(previous) = i.checked_sub(1).map(|p| &frames[p]) else {
        return frame.planar_speed();
    };
    let dt = frame.time - previous.time;
    if dt > 0.0 {
        planar_distance(&frame.body, &previous.body) / dt
    } else {
        frame.planar_speed()
    }
}

/// Distance between two points in the horizontal plane.
fn planar_distance(a: &Point3<f32>, b: &Point3<f32>) -> f32 {
    let d = a - b;
    Vector3::new(d.x, 0.0, d.z).magnitude()
}

impl TraversalSummary {
    /// Column headings for `row`.
    pub fn header() -> String {
        format!(
            "{:18} {:>5} {:>5} {:>5} {:>11} {:>8} {:>7} {:>5} {:>5} {:>6} {:>5} {:>8} {:>4}",
            "scenario",
            "cross",
            "asked",
            "min",
            "time/ideal",
            "snags",
            "air",
            "rise",
            "drop",
            "rms_ay",
            "slip",
            "slip_sum",
            "pops"
        )
    }

    /// Column headings for `row`, where the feet landed included.
    pub fn header_with_feet() -> String {
        format!("{} {}", Self::header(), FootfallSummary::header())
    }

    /// One line of the summary table, for the scenario `name`.
    pub fn row(&self, name: &str) -> String {
        format!(
            "{} {}",
            self.row_crossed(name, if self.crossed { "yes" } else { "NO" }),
            self.footfalls.columns()
        )
    }

    fn row_crossed(&self, name: &str, crossed: &str) -> String {
        let time = self
            .crossing_time
            .map(|t| format!("{t:5.2}/{:5.2}", self.ideal_time))
            .unwrap_or_else(|| format!("    -/{:5.2}", self.ideal_time));
        format!(
            "{:18} {:>5} {:5.2} {:5.2} {:>11} {:>3}({:>2}) {:>3}/{:<3} {:5.2} {:5.2} {:6.1} {:5.3} {:8.3} {:>4}",
            name,
            crossed,
            self.asked,
            self.min_speed,
            time,
            self.snag_frames,
            self.snags,
            self.airborne_frames,
            self.window_frames,
            self.peak_rise,
            self.peak_drop,
            self.rms_vertical_accel,
            self.worst_foot_slip,
            self.total_foot_slip,
            self.foot_pops
        )
    }
}

/// One station crossed several times, from starts staggered along the way
/// in: how many got across, the worst crossing, and how fast the best one's
/// slowest moment was. A single crossing turns on the phase of the frames and
/// the stride at the station, so a change judged on one may only have moved
/// that phase.
#[derive(Clone, Debug)]
pub struct TraversalSpread {
    /// The crossing whose slowest moment was slowest.
    pub worst: TraversalSummary,
    pub crossed: usize,
    pub runs: usize,
    /// The highest of the crossings' slowest speeds, in m/s.
    pub best_min_speed: f32,
    /// Where the feet landed, over every crossing.
    pub footfalls: FootfallSummary,
}

impl TraversalSpread {
    /// The spread of `summaries`, `None` if there are none.
    pub fn of(summaries: &[TraversalSummary]) -> Option<Self> {
        let worst = summaries
            .iter()
            .min_by(|a, b| a.min_speed.total_cmp(&b.min_speed))?
            .clone();
        Some(Self {
            worst,
            crossed: summaries.iter().filter(|summary| summary.crossed).count(),
            runs: summaries.len(),
            best_min_speed: summaries
                .iter()
                .map(|summary| summary.min_speed)
                .fold(f32::MIN, f32::max),
            footfalls: summaries
                .iter()
                .fold(FootfallSummary::default(), |all, summary| {
                    all.merged(summary.footfalls)
                }),
        })
    }

    /// Column headings for `row`: the worst crossing's, how many crossed,
    /// and the best slowest speed.
    pub fn header() -> String {
        format!(
            "{} {:>5} {}",
            TraversalSummary::header(),
            "best",
            FootfallSummary::header()
        )
    }

    /// One line of the table, for the scenario `name`.
    pub fn row(&self, name: &str) -> String {
        let crossed = if self.runs == 1 {
            (if self.crossed == 1 { "yes" } else { "NO" }).to_string()
        } else {
            format!("{}/{}", self.crossed, self.runs)
        };
        format!(
            "{} {:5.2} {}",
            self.worst.row_crossed(name, &crossed),
            self.best_min_speed,
            self.footfalls.columns()
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::character_viewer::{FootRecord, Standing};

    const DT: f32 = 1.0 / 30.0;

    /// A frame of a body at `x` on a lane along +x, moving at `speed` while
    /// the intent asks for `asked`.
    fn frame(index: usize, x: f32, speed: f32, vy: f32, asked: f32) -> FrameRecord {
        let foot = FootRecord {
            planted: true,
            anchor: Point3::origin(),
            position: Point3::origin(),
            asked: Point3::origin(),
            hip: Point3::origin(),
            ground: Some(0.0),
            planned: None,
        };
        FrameRecord {
            index,
            time: index as f32 * DT,
            beat: "run",
            locomotion: String::new(),
            pose: "",
            upper: String::new(),
            harm: String::new(),
            held: false,
            objective: Standing::Left(0),
            body: Point3::new(x, 0.75, 0.0),
            velocity: Vector3::new(speed, vy, 0.0),
            body_pitch: 0.0,
            pitch_asked: 0.0,
            grounded: true,
            surface: None,
            level: None,
            floor: None,
            pelvis: Point3::origin(),
            head: Point3::origin(),
            bottom: 0.25,
            ride_floor: Some(0.25),
            ride_floor_behind: Some(0.25),
            asked_speed: asked,
            plan_forward: None,
            plan_offset: None,
            path_laid: false,
            plan_diverged: false,
            others: (0.0, 0.0),
            feet: [foot, foot],
            leg_length: 0.5,
            facing: Vector3::z(),
        }
    }

    /// A run at `speed` from x = 0, with `slow` replacing the speed while the
    /// body is inside `slow_at`.
    fn run(speed: f32, slow: f32, slow_at: std::ops::Range<f32>, until: f32) -> Vec<FrameRecord> {
        let mut frames = Vec::new();
        let mut x = 0.0;
        while x < until {
            let v = if slow_at.contains(&x) { slow } else { speed };
            frames.push(frame(frames.len(), x, v, 0.0, speed));
            x += v * DT;
        }
        frames
    }

    #[test]
    fn a_clean_crossing_has_no_snags_and_takes_the_ideal_time() {
        let station = Station::along_x(5.0, 7.0);
        let summary = summarise(&run(5.0, 5.0, 0.0..0.0, 12.0), &station);
        assert!(summary.crossed);
        assert_eq!(summary.snags, 0);
        assert!((summary.min_speed - 5.0).abs() < 1e-4);
        let time = summary.crossing_time.unwrap();
        assert!((time - summary.ideal_time).abs() < 2.0 * DT, "{time}");
    }

    #[test]
    fn a_slowdown_inside_the_station_is_one_snag() {
        let station = Station::along_x(5.0, 7.0);
        let summary = summarise(&run(5.0, 2.0, 5.5..6.5, 12.0), &station);
        assert!(summary.crossed);
        assert_eq!(summary.snags, 1);
        assert!(summary.snag_frames > 1);
        assert!((summary.min_speed - 2.0).abs() < 1e-4);
        assert!(summary.crossing_time.unwrap() > summary.ideal_time + 0.1);
    }

    #[test]
    fn a_wedged_body_is_judged_by_where_it_goes_not_its_velocity() {
        let station = Station::along_x(5.0, 7.0);
        let mut frames = run(5.0, 5.0, 0.0..0.0, 5.5);
        let wedged = frames.last().unwrap().body;
        for _ in 0..30 {
            let mut f = frame(frames.len(), wedged.x, 1.5, 0.0, 5.0);
            f.body = wedged;
            frames.push(f);
        }
        let summary = summarise(&frames, &station);
        assert!(!summary.crossed);
        assert_eq!(summary.min_speed, 0.0);
        assert_eq!(summary.snags, 1);
        assert!(summary.snag_frames >= 30);
    }

    #[test]
    fn a_slowdown_outside_the_window_is_not_judged() {
        let station = Station::along_x(5.0, 7.0);
        let summary = summarise(&run(5.0, 2.0, 1.0..2.0, 12.0), &station);
        assert_eq!(summary.snags, 0);
    }

    #[test]
    fn a_body_that_stops_short_has_not_crossed() {
        let station = Station::along_x(5.0, 7.0);
        let summary = summarise(&run(5.0, 5.0, 0.0..0.0, 5.5), &station);
        assert!(!summary.crossed);
        assert!(summary.crossing_time.is_none());
    }

    #[test]
    fn a_hop_shows_as_rise_and_vertical_acceleration() {
        let station = Station::along_x(5.0, 7.0);
        let mut frames = run(5.0, 5.0, 0.0..0.0, 12.0);
        let flat = summarise(&frames, &station);
        let hop = frames.iter().position(|f| f.body.x >= 5.5).unwrap();
        frames[hop].velocity.y = 1.5;
        let hopped = summarise(&frames, &station);
        assert_eq!(flat.rms_vertical_accel, 0.0);
        assert!((hopped.peak_rise - 1.5).abs() < 1e-4);
        assert!(hopped.rms_vertical_accel > 1.0);
    }

    #[test]
    fn a_footfall_moved_under_a_swinging_foot_is_a_late_move() {
        let swinging = |planned: Point3<f32>| FootRecord {
            planted: false,
            planned: Some(planned),
            ..frame(0, 0.0, 5.0, 0.0, 5.0).feet[0]
        };
        let mut frames = vec![frame(0, 0.0, 5.0, 0.0, 5.0), frame(1, 0.1, 5.0, 0.0, 5.0)];
        frames[0].feet[0] = swinging(Point3::new(1.0, 0.0, 0.0));
        frames[1].feet[0] = swinging(Point3::new(1.0, 0.0, 0.3));
        let summary = FootfallSummary::of(frames[1..].iter().zip(&frames));
        assert_eq!(summary.late_moves, 1);
        assert!((summary.worst_move - 0.3).abs() < 1e-5);

        frames[1].feet[0] = swinging(Point3::new(1.0, 0.0, 0.04));
        let settled = FootfallSummary::of(frames[1..].iter().zip(&frames));
        assert_eq!(settled.late_moves, 0);
    }

    #[test]
    fn a_planted_foot_drawn_off_its_plant_is_slip() {
        let station = Station::along_x(5.0, 7.0);
        let mut frames = run(5.0, 5.0, 0.0..0.0, 12.0);
        for frame in &mut frames {
            for foot in &mut frame.feet {
                foot.position = Point3::new(0.1 * frame.body.x, 0.0, 0.0);
            }
        }
        let summary = summarise(&frames, &station);
        assert!((summary.worst_foot_slip - 0.1 * 5.0 * DT).abs() < 1e-4);
        assert!(summary.total_foot_slip > 2.0 * 0.1 * 3.0);
        assert_eq!(summary.foot_pops, 0);
    }

    #[test]
    fn a_plant_that_moves_without_a_step_is_a_pop_not_slip() {
        let station = Station::along_x(5.0, 7.0);
        let mut frames = run(5.0, 5.0, 0.0..0.0, 12.0);
        for frame in &mut frames {
            for foot in &mut frame.feet {
                foot.anchor = Point3::new(frame.body.x.floor(), 0.0, 0.0);
                foot.position = foot.anchor;
            }
        }
        let summary = summarise(&frames, &station);
        // The window spans x 4..8: the plants jump at 5, 6, 7 and 8.
        assert_eq!(summary.foot_pops, 2 * 4);
        assert_eq!(summary.total_foot_slip, 0.0);
    }
}
