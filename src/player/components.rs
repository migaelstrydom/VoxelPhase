use specs::{Component, DenseVecStorage};

/// Marker component identifying the player entity.
///
/// Purely a selector: it is who the camera follows, creatures notice, solids
/// are taken by and the level is won or lost for. It confers no movement
/// behaviour (that comes from
/// [`CharacterIntent`](crate::character::CharacterIntent) and
/// [`CharacterState`](crate::character::CharacterState), which creatures carry
/// too) and says nothing of who decides it: see [`InputDriven`].
#[derive(Component, Debug, Default)]
#[storage(DenseVecStorage)]
pub struct Player;

/// Marker of a character whose intent the player's own input writes, through
/// `PlayerInputSystem`. A [`Player`] without it is played by something else,
/// such as a script.
#[derive(Component, Debug, Default)]
#[storage(DenseVecStorage)]
pub struct InputDriven;
