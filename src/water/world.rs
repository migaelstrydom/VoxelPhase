//! The water façade: the single ECS resource, and the one thing physics,
//! rendering and gameplay hold.
//!
//! ```text
//!   WaterWorld
//!     field     WaterField       depths in cells, discharges on faces
//!     waves     SurfaceWaves     ripples and the sea's swell, over the field
//!     drawn     DrawnWater       what its surface shows, chunk by chunk, with versions
//!     falling   FallingWater     the streams in the air this frame
//!     clock     f64              seconds simulated: the shaders' and swell's clock
//! ```
//!
//! Each frame: follow any terrain edit, a little behind it, step the field, find
//! its falling water, stir the ripples where it lands, then step the ripples.

use std::time::{Duration, Instant};

use nalgebra::Point3;

use crate::debug::DebugLog;
use crate::level::{Settle, WaterConfig};
use crate::terrain::{TerrainChange, TerrainWorld, TrailingChange};

use super::coupling::{Disturbance, Disturbances};
use super::drawn::DrawnWater;
use super::falling::FallingWater;
use super::field::{PumpId, PumpPlacement, WaterField};
use super::query::WaterQuery;
use super::waves::SurfaceWaves;

/// Step the field takes while the level opens steady, s: the solver takes
/// as many substeps within it as its water needs.
const SETTLE_STEP: f32 = 0.1;

/// Longest the opening settle runs, simulated s. The fill before it has
/// already wet the channels and raised each fed lake to a guess at its
/// head, so by then lakes stand within centimetres of steady and settle the
/// rest of the way in play.
const SETTLE_LIMIT: f32 = 30.0;

/// Longest frame the field steps in one go, s: a hitch is not a flood.
const LONGEST_FRAME: f32 = 0.1;

/// Frames the water follows a terrain edit behind. Following one takes a good
/// part of a frame, and the frame after a crater appears is taken by what the
/// shove breaks.
const TERRAIN_LAG: u32 = 2;

/// The least power a fall must land with to stir the water it lands in,
/// m³/s · (m/s)², and the power at which it stirs it hardest.
const STIR_LEAST_POWER: f32 = 2.0;
const STIR_FULL_POWER: f32 = 200.0;

/// The hardest a landing fall kicks the surface up or down in a frame, m/s,
/// and how far past its ends its kick reaches, m.
const STIR_SPEED: f32 = 0.8;
const STIR_MARGIN: f32 = 0.3;

/// All of a level's water.
pub struct WaterWorld {
    field: WaterField,
    waves: SurfaceWaves,
    /// What its surface shows, for the renderer.
    drawn: DrawnWater,
    /// The field's falling water, as it stood after the last step or edit.
    falling: FallingWater,
    /// The terrain edits it has yet to follow.
    behind: TrailingChange,
    /// The state of the generator that draws each landing's kick.
    stir: u32,
    /// Seconds simulated: the clock the drawn currents run on.
    clock: f64,
    /// Simulated seconds the level's opening settle ran, and what it cost.
    opened: (f32, Duration),
}

impl WaterWorld {
    /// A level's water, laid over its terrain and filled as authored, then
    /// run until it is steady if the level asks for that.
    pub fn from_config(config: &WaterConfig, terrain: &TerrainWorld) -> Self {
        let started = Instant::now();
        let mut field = WaterField::build(config, terrain);
        let settled = match config.settle {
            Settle::Steady => field.settle(SETTLE_STEP, SETTLE_LIMIT),
            Settle::AsAuthored => 0.0,
        };
        Self {
            drawn: DrawnWater::new(&field),
            falling: FallingWater::build(&field),
            waves: SurfaceWaves::new(config, &field),
            behind: TrailingChange::new(TERRAIN_LAG),
            stir: 0x9E37_79B9,
            field,
            clock: 0.0,
            opened: (settled, started.elapsed()),
        }
    }

    /// Follow the terrain as the game does, for calling once a frame after
    /// its update: an edit is carried `TERRAIN_LAG` frames after it shows.
    pub fn follow(&mut self, terrain: &TerrainWorld) {
        if let Some(change) = self.behind.follow(TerrainChange::latest(terrain)) {
            self.catch_up(terrain, &change);
        }
    }

    /// Whether the terrain shows an edit the water has yet to follow.
    pub fn is_behind(&self) -> bool {
        self.behind.is_behind()
    }

    /// Carry the water over the terrain's most recent update at once: for
    /// tools and tests that are not about the frames in between.
    pub fn on_terrain_update(&mut self, terrain: &TerrainWorld) {
        self.catch_up(terrain, &TerrainChange::latest(terrain));
    }

    /// Carry the water over `change`, which `terrain` already shows.
    fn catch_up(&mut self, terrain: &TerrainWorld, change: &TerrainChange) {
        if change.is_empty() {
            return;
        }
        self.field.catch_up(terrain, change);
        self.drawn.update_all(&self.field, self.clock());
        self.falling = FallingWater::build(&self.field);
    }

    /// Advance by one frame.
    pub fn step(&mut self, frame_dt: f32) {
        let dt = frame_dt.min(LONGEST_FRAME);
        let mut moving: Vec<usize> = self.field.cells().awake_slots().collect();
        self.field.step(dt);
        self.clock += dt as f64;
        moving.extend(self.field.cells().awake_slots());
        self.drawn.update(&self.field, self.clock(), moving);
        self.falling = FallingWater::build(&self.field);
        self.stir_landings();
        self.waves.step(&self.field, dt);
    }

    /// Stand pump `id` at `placement`: a new pump if the water holds none
    /// by that name, the same one moved or working differently if it does.
    pub fn set_pump(&mut self, id: PumpId, placement: PumpPlacement) {
        self.field.set_pump(id, placement);
    }

    /// Take out every pump `keep` does not want.
    pub fn retain_pumps(&mut self, keep: impl FnMut(PumpId) -> bool) {
        self.field.retain_pumps(keep);
    }

    /// Stir the ripples where falls land in water that stays: each landing
    /// kicks the surface up or down at random, harder the more power it
    /// lands with, so rings run out from under a fall for as long as it
    /// falls. The kicks are drawn from the world's own generator, so a run
    /// repeats.
    fn stir_landings(&mut self) {
        let mut pending = Vec::new();
        for landing in self.falling.landings().filter(|landing| !landing.onward) {
            let power = landing.discharge * landing.velocity.norm_squared();
            if power < STIR_LEAST_POWER {
                continue;
            }
            // Xorshift: enough for a splash.
            self.stir ^= self.stir << 13;
            self.stir ^= self.stir >> 17;
            self.stir ^= self.stir << 5;
            let unit = (self.stir >> 8) as f32 / (1u32 << 23) as f32 - 1.0;
            let kick = unit * STIR_SPEED * (power / STIR_FULL_POWER).min(1.0).sqrt();
            let radius = landing.half_length + STIR_MARGIN;
            pending.push((landing.at, radius, Disturbance::Velocity(kick)));
        }
        if !pending.is_empty() {
            self.waves.apply(&self.field, &Disturbances { pending });
        }
    }

    /// Stir the ripples with every disturbance the coupler collected.
    pub fn apply(&mut self, disturbances: &Disturbances) {
        self.waves.apply(&self.field, disturbances);
    }

    /// Where the camera is, for ranking ripple tiles against their budget.
    pub fn set_focus(&mut self, focus: Option<Point3<f32>>) {
        self.waves.set_focus(focus);
    }

    /// Point queries against the water: buoyancy, currents, the player.
    pub fn query(&self) -> WaterQuery<'_> {
        WaterQuery::new(&self.field, &self.waves, &self.falling, self.clock())
    }

    /// The field's falling water this frame.
    pub fn falling(&self) -> &FallingWater {
        &self.falling
    }

    pub fn waves(&self) -> &SurfaceWaves {
        &self.waves
    }

    pub fn field(&self) -> &WaterField {
        &self.field
    }

    /// What its surface shows, chunk by chunk.
    pub fn drawn(&self) -> &DrawnWater {
        &self.drawn
    }

    /// Seconds simulated.
    pub fn clock(&self) -> f32 {
        self.clock as f32
    }

    /// Water held, m³.
    pub fn volume(&self) -> f64 {
        self.field.volume()
    }

    /// Simulated seconds the opening settle ran, and the wall time it and
    /// the build took.
    pub fn opened(&self) -> (f32, Duration) {
        self.opened
    }

    /// Whether the opening settle ran to its limit, so the level opens still
    /// settling.
    pub fn still_settling(&self) -> bool {
        self.opened.0 >= SETTLE_LIMIT
    }

    /// Write the F3 statistics.
    pub fn debug_log(&self, log: &mut DebugLog) {
        let ledger = self.field.ledger();
        let volume = self.field.volume();
        let frame = self.field.frame();
        log.add("Water/Ledger/Held", format!("{volume:.3} m³"));
        log.add(
            "Water/Ledger/Error",
            format!("{:+.3e} m³", ledger.error(volume)),
        );
        log.add("Water/Ledger/Sourced", format!("{:.3}", ledger.sourced));
        log.add("Water/Ledger/Sunk", format!("{:.3}", ledger.sunk));
        log.add("Water/Ledger/Lost", format!("{:.3}", ledger.lost));
        log.add(
            "Water/Field/Awake",
            format!(
                "{} of {} chunks, {} substeps",
                frame.awake,
                self.field.cells().len(),
                frame.stats.substeps
            ),
        );
        log.add(
            "Water/Ripples",
            format!("{} tiles awake", self.waves.ripples().active_count()),
        );
        log.add(
            "Water/Time/Step",
            format!("{:.3} ms", frame.step_time.as_secs_f64() * 1000.0),
        );
        if let Some(edit) = frame.edit_time {
            log.add(
                "Water/Time/LastEdit",
                format!("{:.3} ms", edit.as_secs_f64() * 1000.0),
            );
        }
        let (settled, took) = self.opened;
        log.add(
            "Water/Time/Opening",
            format!("{:.3} s ({settled:.0} s settled)", took.as_secs_f64()),
        );
    }
}
