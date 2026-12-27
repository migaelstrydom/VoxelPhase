use super::blow::Band;
use crate::explosion::grenade_pressure;
use crate::physics::HARD_GIVE;

/// How far a blow to a body of flesh, the player's or a creature's, squeezes
/// it before it is stopped, m. Set on its collider, so every hit on it
/// carries it.
pub const FLESH_GIVE: f32 = 0.03;

/// The bands harm judges blows in, and how it reads them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HarmConfig {
    /// A sudden change of speed, m/s, from which a blow knocks the body down.
    /// Below the player's jump takeoff, so a blast that throws them higher
    /// than they can jump also knocks them down.
    pub heavy: f32,
    /// A sudden change of speed, m/s, from which a blow kills.
    pub deadly: f32,
    /// The worst band a shove (a blast's) falls in, however sudden. Heavy,
    /// since a blast does not kill directly (`docs/GAME_DESIGN.md` *Harm*):
    /// it knocks the body down, and kills it only by what it throws it
    /// into, judged as any other hit.
    pub shove_at_worst: Band,
    /// How hard a blast strikes a body, N·s/m² (`Shove::pressure`), from which
    /// it knocks it down, however little that moves it. Judged apart from
    /// the speed it throws the body at, which is next to nothing for a heavy
    /// body and levels off near the centre for a light one. Unbounded for
    /// the player.
    pub blast_fells: f32,
    /// How hard a blast strikes a body, N·s/m², from which it kills it.
    /// Unbounded for the player: a blast does not kill them directly.
    pub blast_kills: f32,
    /// The give the bands are stated for, m: the body struck against
    /// something hard. A blow spread over more is judged as the sudden one
    /// that stops as hard (`Blow::sudden`).
    pub sudden_give: f32,
    /// What bracing adds to a blow's give, m: the legs bending under a
    /// landing, the arms against a wall. A tuning value, not a measured one:
    /// a real knee bend would let a body land on its feet from any height.
    pub brace_give: f32,
    /// Seconds a blow that only just knocks the body down keeps it down, at
    /// least.
    pub least_down: f32,
    /// Seconds the hardest blows keep the body down, at least: any as
    /// sudden as `deadly` or more. Between the two, the time grows with how
    /// sudden the blow was (`time_down`).
    pub most_down: f32,
    /// A sudden change of speed, m/s, from which a light blow the body was
    /// not braced for makes it stagger.
    pub staggers: f32,
    /// Seconds a stagger lasts: its feet slide on the ground's own friction,
    /// so that the blow carries it.
    pub stagger: f32,
    /// Seconds between a deadly blow and what it ends in (`Harm::death`):
    /// the beat in which the player sees what killed them. None for a body
    /// nothing knocks down, which would go on as if alive through it.
    pub death_beat: f32,
}

impl Default for HarmConfig {
    fn default() -> Self {
        Self {
            heavy: 5.0,
            deadly: 8.0,
            shove_at_worst: Band::Heavy,
            blast_fells: f32::INFINITY,
            blast_kills: f32::INFINITY,
            sudden_give: FLESH_GIVE + HARD_GIVE,
            brace_give: 0.1,
            least_down: 2.0,
            most_down: 5.0,
            staggers: 2.0,
            stagger: 0.25,
            death_beat: 1.0,
        }
    }
}

impl HarmConfig {
    /// The band of a blow as sudden as `sudden`, m/s.
    pub fn band(&self, sudden: f32) -> Band {
        if sudden >= self.deadly {
            Band::Deadly
        } else if sudden >= self.heavy {
            Band::Heavy
        } else {
            Band::Light
        }
    }

    /// The band of a blast that struck as hard as `pressure`, N·s/m².
    pub fn blast_band(&self, pressure: f32) -> Band {
        if pressure >= self.blast_kills {
            Band::Deadly
        } else if pressure >= self.blast_fells {
            Band::Heavy
        } else {
            Band::Light
        }
    }

    /// These, for a body a grenade kills within `kills` m of it and knocks
    /// down within `fells`.
    pub fn blasted_within(self, kills: f32, fells: f32) -> Self {
        Self {
            blast_kills: grenade_pressure(kills),
            blast_fells: grenade_pressure(fells),
            ..self
        }
    }

    /// Seconds a blow as sudden as `sudden`, m/s, keeps the body down, at
    /// least, if it knocks it down: from `least_down` at `heavy` to
    /// `most_down` at `deadly`, in proportion, and no more past it.
    pub fn time_down(&self, sudden: f32) -> f32 {
        let past_heavy = (sudden - self.heavy) / (self.deadly - self.heavy);
        self.least_down + (self.most_down - self.least_down) * past_heavy.clamp(0.0, 1.0)
    }
}
