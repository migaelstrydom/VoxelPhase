//! What a death leaves of the objective.

use serde::Deserialize;
use specs::{Join, ReadStorage, System, Write};

use crate::character::CharacterState;
use crate::geometry::PlatonicSolid;
use crate::harm::Harm;
use crate::player::Player;

use super::progress::LevelProgress;

/// What the player still has of the level's solids when it begins again
/// after they died.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
pub enum AfterDeath {
    /// Those they had taken and were safe with. The level around them is as
    /// it began.
    #[default]
    KeepSolids,
    /// None: for a level that is one connected puzzle, where a death would
    /// otherwise give back the ground its solids were paid for with.
    StartOver,
}

impl AfterDeath {
    /// The solids a player who died with `progress` begins again with. None
    /// in a level already lost: it starts over, or a death would mend a
    /// ruined goal.
    pub fn solids_kept(self, progress: &LevelProgress) -> Vec<PlatonicSolid> {
        match self {
            Self::KeepSolids if !progress.lost => progress.solids_kept().to_vec(),
            Self::KeepSolids | Self::StartOver => Vec::new(),
        }
    }
}

/// Counts the solids taken as kept once the player is safe with them: held
/// up by their feet, their hands or the water, and not dying. One snatched
/// on the way to a deadly landing is not kept.
pub struct KeepSolidsSystem;

impl<'a> System<'a> for KeepSolidsSystem {
    type SystemData = (
        ReadStorage<'a, Player>,
        ReadStorage<'a, CharacterState>,
        ReadStorage<'a, Harm>,
        Write<'a, LevelProgress>,
    );

    fn run(&mut self, (players, states, harms, mut progress): Self::SystemData) {
        let safe = (&players, &states, &harms)
            .join()
            .any(|(_, state, harm)| state.locomotion.is_held_up() && harm.dying.is_none());
        if safe {
            progress.keep_solids();
        }
    }
}

#[cfg(test)]
mod tests {
    use specs::{Builder, RunNow, World, WorldExt};

    use super::*;
    use crate::character::locomotion::Fall;
    use crate::character::LocomotionState;

    /// The solids kept by a player who took the cube, in `locomotion`,
    /// `dying` or not.
    fn kept(locomotion: LocomotionState, dying: Option<f32>) -> Vec<PlatonicSolid> {
        let mut world = World::new();
        world.register::<Player>();
        world.register::<CharacterState>();
        world.register::<Harm>();
        let mut progress = LevelProgress::default();
        progress.take_solid(PlatonicSolid::Cube);
        world.insert(progress);
        world
            .create_entity()
            .with(Player)
            .with(CharacterState {
                locomotion,
                ..CharacterState::default()
            })
            .with(Harm {
                dying,
                ..Harm::default()
            })
            .build();
        KeepSolidsSystem.run_now(&world);
        let progress = world.read_resource::<LevelProgress>();
        progress.solids_kept().to_vec()
    }

    #[test]
    fn a_solid_is_kept_once_the_player_is_safe_with_it() {
        let on_foot = LocomotionState::default();
        assert_eq!(kept(on_foot, None), [PlatonicSolid::Cube]);
        assert!(kept(LocomotionState::Fall(Fall), None).is_empty());
        assert!(kept(on_foot, Some(0.5)).is_empty());
    }

    #[test]
    fn a_death_leaves_the_kept_solids_but_not_in_a_lost_level_or_one_that_starts_over() {
        let mut progress = LevelProgress::default();
        progress.take_solid(PlatonicSolid::Cube);
        progress.keep_solids();
        progress.take_solid(PlatonicSolid::Octahedron);

        assert_eq!(
            AfterDeath::KeepSolids.solids_kept(&progress),
            [PlatonicSolid::Cube]
        );
        assert!(AfterDeath::StartOver.solids_kept(&progress).is_empty());
        progress.forfeit();
        assert!(AfterDeath::KeepSolids.solids_kept(&progress).is_empty());
    }
}
