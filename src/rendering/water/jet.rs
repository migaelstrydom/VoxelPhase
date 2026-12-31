//! A spring's or pump's jet: a tube of water round its path (`FallPath::jet`) from
//! where its water comes out down to the water it lands in, the section the
//! physics sees: carrying the discharge at the speed the water has there,
//! spreading across its flight and flattening as it falls.
//!
//! ```text
//!   origin ●──╮   row 0          each row: a ring of JET_RING vertices round
//!              ╲                 the arc, an ellipse square to the flight;
//!               ╲  row k         the sheet shader sees (drop, fall, 0,
//!                ╲               thickness) as on any falling water
//!   landing ~~~~~~●~~  row JET_ROWS, at the landing cell's surface
//! ```
//!
//! A jet thrown upward rises before it falls, so its `drop` is how far its
//! water has travelled up and down since it came out, not how far below
//! its mouth it is: for one that only falls the two are the same.

use std::f32::consts::TAU;

use nalgebra::{Vector2, Vector3, Vector4};

use crate::water::falling::FallPath;
use crate::water::field::Jet as FieldJet;
use crate::water::ids::SurfaceId;
use crate::water::GRAVITY;

use super::curtain::{fan, strip, PLUNGE_LIFT};
use super::river_mesh::RiverMesh;
use super::vertex::FallVertex;

/// Rows of vertices along a jet's arc, after the first. Fixed, so a jet
/// keeps its shape as the water it lands in rises and falls.
const JET_ROWS: u32 = 20;
/// Vertices round each row.
const JET_RING: u32 = 10;

/// Corners round the foam where a jet lands, and how far out past its
/// edge it reaches, m.
const PLUNGE_CORNERS: u32 = 8;
const PLUNGE_MARGIN: f32 = 0.6;

/// How much air a spring's or pump's jet has taken in as it comes out: it
/// turns white a little sooner than water sliding over a brink.
const JET_AIR: f32 = 0.3;

/// Deepest a jet is drawn, m. A sheet's depth is how much of a curtain it
/// is; a jet's is its own thickness, so a small jet is as solid as a big
/// one.
const MAX_DEPTH: f32 = 0.3;

/// One jet down to a landing surface.
pub(super) struct Jet {
    path: FallPath,
    /// The way it flies, level.
    face: Vector2<f32>,
    /// How fast it rises as it comes out, m/s; negative if thrown down.
    rising: f32,
}

impl Jet {
    /// The vertex halfway along it, on its top, counted from its first.
    const MIDDLE: u32 = JET_ROWS / 2 * JET_RING;

    /// The field's `jet` landing in water at `level`; none if it does not
    /// come out above it.
    pub fn landing(jet: &FieldJet, level: f32) -> Option<Self> {
        let path = FallPath::jet(jet.origin, jet.velocity, jet.discharge, level)?;
        let flow = Vector2::new(jet.velocity.x, jet.velocity.z);
        Some(Self {
            path,
            face: flow.try_normalize(1.0e-4).unwrap_or_else(Vector2::x),
            rising: jet.velocity.y,
        })
    }

    /// How far its water has travelled up and down `time` seconds after
    /// coming out, m: its rise to the top of its arc, then its fall from
    /// there.
    fn travelled(&self, time: f32) -> f32 {
        let top = (self.rising / GRAVITY).max(0.0);
        let height = |t: f32| self.rising * t - 0.5 * GRAVITY * t * t;
        if time <= top {
            height(time)
        } else {
            2.0 * height(top) - height(time)
        }
    }

    /// How far its water travels up and down in all, m.
    fn travel(&self) -> f32 {
        self.travelled(self.path.duration())
    }

    /// The vertex `around` of `JET_RING` round row `row`, from the top of
    /// the jet.
    fn vertex(&self, row: u32, around: u32) -> FallVertex {
        let time = self.path.duration() * row as f32 / JET_ROWS as f32;
        let slab = self.path.at(time);
        let angle = TAU * around as f32 / JET_RING as f32 + 0.25 * TAU;
        let (sin, cos) = angle.sin_cos();
        let offset =
            slab.across * (cos * slab.half_length) + slab.over * (sin * slab.half_thickness);
        let normal = (slab.across * (cos / slab.half_length)
            + slab.over * (sin / slab.half_thickness))
            .normalize();
        let point = slab.centre + offset;
        let origin = self.path.origin();
        let edge = Vector2::new(slab.across.x, slab.across.z);
        FallVertex {
            position: point,
            hung: FallVertex::LOOSE,
            pour: (2.0 * slab.half_thickness).min(MAX_DEPTH),
            // Where its streaks hang from: across its mouth.
            lip: Vector2::new(origin.x, origin.z) + edge * (cos * slab.half_length),
            face: self.face,
            sheet: Vector4::new(
                self.travelled(time),
                self.travel(),
                0.0,
                2.0 * slab.half_thickness,
            ),
            normal,
            fray: 0.0,
            air: JET_AIR,
            life: FallVertex::ALWAYS,
        }
    }

    /// A vertex of the foam where the jet lands, lying on the water: its
    /// middle for `corner` 0, else corner `corner` of `PLUNGE_CORNERS` round
    /// it, as far out as the jet is wide and `PLUNGE_MARGIN` more. Its drop
    /// is its fall and 1 more, and how far out it is as a share of its
    /// reach: past the foot, as a curtain's foam is.
    fn plunge(&self, corner: u32) -> FallVertex {
        let slab = self.path.at(self.path.duration());
        let landed = slab.centre + slab.over * slab.half_thickness;
        let (share, offset) = if corner == 0 {
            (0.0, Vector2::zeros())
        } else {
            let angle = TAU * (corner - 1) as f32 / PLUNGE_CORNERS as f32;
            let (sin, cos) = angle.sin_cos();
            let reach = slab.half_length + PLUNGE_MARGIN;
            let edge = Vector2::new(slab.across.x, slab.across.z);
            (1.0, (edge * cos + self.face * sin) * reach)
        };
        let fall = self.travel();
        FallVertex {
            position: landed + Vector3::new(offset.x, PLUNGE_LIFT, offset.y),
            hung: FallVertex::LOOSE,
            pour: (2.0 * slab.half_thickness).min(MAX_DEPTH),
            lip: Vector2::new(landed.x, landed.z),
            face: self.face,
            sheet: Vector4::new(fall + 1.0 + share, fall, 0.0, 2.0 * slab.half_thickness),
            normal: Vector3::y(),
            fray: 0.0,
            air: JET_AIR,
            life: FallVertex::ALWAYS,
        }
    }

    /// Its vertices: its tube, row by row, then its foam, the middle first.
    fn vertices(&self) -> Vec<FallVertex> {
        let tube = (0..=JET_ROWS).flat_map(|row| (0..JET_RING).map(move |k| (row, k)));
        let foam = 0..=PLUNGE_CORNERS;
        tube.map(|(row, around)| self.vertex(row, around))
            .chain(foam.map(|corner| self.plunge(corner)))
            .collect()
    }

    /// Add it to `mesh`, landing on `surface`.
    pub fn lay(&self, mesh: &mut RiverMesh, surface: SurfaceId) {
        let first = mesh.falls.len() as u32;
        let first_index = mesh.fall_indices.len() as u32;
        mesh.falls.extend(self.vertices());
        Self::join(mesh, first);
        mesh.add_sheet(surface, first_index, first + Self::MIDDLE);
    }

    /// Join the vertices of a jet, already in `mesh` from vertex `first` on,
    /// into its triangles.
    fn join(mesh: &mut RiverMesh, first: u32) {
        let rows: Vec<Vec<u32>> = (0..=JET_ROWS)
            .map(|row| {
                let ring = first + row * JET_RING;
                (0..=JET_RING).map(|k| ring + k % JET_RING).collect()
            })
            .collect();
        strip(mesh, &rows);
        let foam = first + (JET_ROWS + 1) * JET_RING;
        let ring: Vec<u32> = (0..=PLUNGE_CORNERS)
            .map(|k| foam + 1 + k % PLUNGE_CORNERS)
            .collect();
        fan(mesh, foam, &ring);
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Point3;

    use super::*;
    use crate::water::geometry::SpanIndex;

    fn jet(velocity: Vector3<f32>) -> Jet {
        let field_jet = FieldJet {
            origin: Point3::new(0.0, 2.0, 0.0),
            velocity,
            discharge: 0.1,
            landing: SpanIndex { slot: 0, flat: 0 },
        };
        Jet::landing(&field_jet, 0.0).unwrap()
    }

    #[test]
    fn a_jet_that_only_falls_has_travelled_as_far_as_it_has_dropped() {
        let jet = jet(Vector3::new(3.0, 0.0, 0.0));
        for row in 0..=JET_ROWS {
            let time = jet.path.duration() * row as f32 / JET_ROWS as f32;
            let dropped = 2.0 - jet.path.at(time).centre.y;
            assert!((jet.travelled(time) - dropped).abs() < 1.0e-3);
        }
        assert!((jet.travel() - 2.0).abs() < 1.0e-3);
    }

    #[test]
    fn a_jet_thrown_up_travels_further_all_the_way_along() {
        let jet = jet(Vector3::new(1.0, 4.0, 0.0));
        let mut last = 0.0;
        for row in 1..=JET_ROWS {
            let time = jet.path.duration() * row as f32 / JET_ROWS as f32;
            let travelled = jet.travelled(time);
            assert!(travelled > last, "row {row} went back");
            last = travelled;
        }
        // Up 4²/2g, back down that, and 2 m more to the water.
        let rise = 16.0 / (2.0 * GRAVITY);
        assert!((jet.travel() - (2.0 * rise + 2.0)).abs() < 1.0e-3);
    }
}
