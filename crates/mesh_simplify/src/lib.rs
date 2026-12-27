//! Mesh simplification: a triangle mesh with per-vertex attributes reduced
//! to fewer triangles by collapsing edges, cheapest first, where cost is
//! quadric error (Garland and Heckbert): how far the surface, and the
//! attributes laid across it, move.
//!
//! ```text
//!   positions, attributes, indices
//!     │ weld: corners at one position are a point; vertices at a point
//!     │       that differ in attributes are its wedges (a seam)
//!     ▼
//!   topology ──quadrics──▶ every edge's collapse, costed, in a heap
//!     │ pop the cheapest; collapse it if it keeps the mesh's topology,
//!     │ seams, borders and facing; recost the edges round it
//!     ▼
//!   indices into the original vertices, and the worst error accepted
//! ```
//!
//! A collapse moves one point onto another (a half-edge collapse), so the
//! result uses only vertices it was given and needs no attributes
//! interpolated. The error it reports is a quadric estimate (a mean squared
//! distance to the planes about each point, rooted), not a bound: a caller
//! that must know how far the result strays measures it.
//!
//! The game keeps what this makes on disk: after a change to what it answers,
//! raise `baked::VERSION` there.

mod collapse;
mod quadric;
mod simplify;
mod topology;

#[cfg(test)]
mod test_meshes;

pub use simplify::{simplify, simplify_to_errors, Mesh, Options, Simplified};
