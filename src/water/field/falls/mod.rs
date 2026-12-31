//! Falls: where the field's water goes over an edge, and where and when it
//! comes down.
//!
//! ```text
//!   awake chunk ──▶ each face pouring from water that `falls` to what lies
//!                   across it, and each boundary face pouring off the map
//!               ──▶ a Fall: its lip, the velocity it leaves with, and its
//!                   arc followed column by column down to the water or the
//!                   ground it meets
//!               ──▶ the face's Flight: the solver sends its water into the
//!                   air instead of into the cell across
//!               ──▶ the fall brings it down: into the cells its arc lands
//!                   in, once the first of it has had time to get there,
//!                   with the momentum it lands with
//! ```
//!
//! Water leaves a lip at the speed it runs over it. Out of a hole, where
//! open water stands over the hole's roof behind it, it bursts out at the
//! speed that head gives it (Torricelli), from the middle of the opening and
//! thinner than the opening by as much: a jet, though the same `Fall`. So
//! does deep water through a slot down in its side. A jet that comes out
//! under the water outside does not fly, and is kept only to be seen
//! filling its hole while the hole's top stands clear (`Fall::drowned`).
//!
//! Water going over an edge flies. It does not arrive in the cell at the
//! foot of the cliff and run on from there: a breach's torrent lands metres
//! out, a trickle at the cliff's foot, and the ledges an arc clears stay
//! dry. Everything that shows a fall (the drawn curtain, the streams that
//! strike bodies, the spray where it lands) reads the same `Fall`, so the
//! water is seen to come down where it does. Streams flying at each other,
//! as into a hole off all its sides, meet in the air and come down
//! together.
//!
//! A fall has a life. New, its water has only fallen as far as its age lets
//! it, and none has landed. Once its water stops going over, what is
//! already in the air goes on falling: the fall is `spent`, and is kept
//! until the last of it is down. Where the water rocks across a line a fall
//! is judged by, as it does where a torrent bursts out, a fall holds to
//! what it was: it would otherwise be drawn one way and the other on
//! alternate frames.
//!
//! ```text
//!   leaving      how water goes over an edge: a lip's, or a jet's out of a hole
//!   arc          where it goes from there: its arc, what it meets, where it lands
//!   rows         falls whose lips run on into each other, evened out as one
//!   meeting      falls that fly at each other across a gap
//!   coming_down  its water, due and brought down into the cells it lands in
//!   room         how much of it a cave has room for
//!   falls        all of them, found each step and held on to from the last
//! ```

mod arc;
mod coming_down;
mod edge;
mod fall;
mod falls;
mod leaving;
mod meeting;
mod room;
mod rows;
#[cfg(test)]
mod tests;

pub(super) use arc::FOOTPRINT_RISE;
pub(super) use coming_down::set_down;
pub use fall::Fall;
pub use falls::Falls;
pub(super) use leaving::set_off;
pub use rows::beside;
