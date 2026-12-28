//! How a run stands with its level's objective, and the verdict on it.

use std::fmt;

use crate::objective::LevelProgress;

use super::record::Take;
use super::scenario::Judged;

/// How the level's objective stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Standing {
    /// Neither won nor lost, this many solids still to take.
    Left(u32),
    Won,
    /// It can no longer be won: every goal is ruined.
    Lost,
}

impl Standing {
    pub fn of(progress: &LevelProgress) -> Self {
        if progress.lost {
            Self::Lost
        } else if progress.is_complete() {
            Self::Won
        } else {
            Self::Left(progress.solids_outstanding())
        }
    }
}

impl fmt::Display for Standing {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Left(solids) => write!(f, "{solids} left"),
            Self::Won => write!(f, "won"),
            Self::Lost => write!(f, "lost"),
        }
    }
}

/// What a run judged by the objective made of it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Verdict {
    /// Won, this many seconds in.
    Won { at: f32 },
    /// Not won by the end of the run, and how it stood then.
    NotWon(Standing),
}

impl Verdict {
    /// The verdict on `take`, if its scenario is judged by the objective.
    pub fn of(take: &Take) -> Option<Self> {
        matches!(take.judged, Judged::Objective)
            .then(|| Self::over(take.frames.iter().map(|f| (f.time, f.objective))))
            .flatten()
    }

    /// The verdict on an objective that stood so at each of these times, s;
    /// `None` of a run with no frames.
    fn over(standings: impl Iterator<Item = (f32, Standing)>) -> Option<Self> {
        let mut last = None;
        for (at, standing) in standings {
            if standing == Standing::Won {
                return Some(Self::Won { at });
            }
            last = Some(Self::NotWon(standing));
        }
        last
    }

    pub fn is_won(&self) -> bool {
        matches!(self, Self::Won { .. })
    }
}

impl fmt::Display for Verdict {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Won { at } => write!(f, "won at {at:.1} s"),
            Self::NotWon(standing) => write!(f, "NOT WON, {standing}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn verdict(standings: &[(f32, Standing)]) -> String {
        Verdict::over(standings.iter().copied())
            .expect("a run of some frames has a verdict")
            .to_string()
    }

    #[test]
    fn a_run_is_won_when_the_brazier_lights_and_not_won_as_it_was_left() {
        let start = (0.0, Standing::Left(1));
        let taken = (20.0, Standing::Left(0));
        assert_eq!(
            verdict(&[start, taken, (34.2, Standing::Won), (36.0, Standing::Won)]),
            "won at 34.2 s"
        );
        assert_eq!(verdict(&[start]), "NOT WON, 1 left");
        assert_eq!(verdict(&[start, taken]), "NOT WON, 0 left");
        assert_eq!(verdict(&[start, (9.0, Standing::Lost)]), "NOT WON, lost");
    }
}
