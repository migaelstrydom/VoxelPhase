//! A place on the ground, as a level writes it: a map position and, where one
//! ground lies over another, which of them is meant.

use std::fmt;

use nalgebra::Point3;
use serde::de::{Deserialize, Deserializer, Error, SeqAccess, Visitor};

use super::frame::SegmentFrame;
use super::world::TerrainWorld;

/// Where something stands on the ground. A level writes `(x, z)` for the
/// highest ground there, or `(x, y, z)` for the ground nearest the height
/// `y`: a cave's floor, or what lies under an overhang or a floating island.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroundSpot {
    pub x: f32,
    /// About how high the ground meant is, m. `None` is the highest there.
    pub y: Option<f32>,
    pub z: f32,
}

impl GroundSpot {
    /// Its map position.
    pub fn xz(&self) -> (f32, f32) {
        (self.x, self.z)
    }

    /// The height of the ground it names, or `None` where there is none: the
    /// level moved, and the spot went with it.
    pub fn ground(&self, terrain: &TerrainWorld) -> Option<f32> {
        match self.y {
            Some(y) => terrain.mesh_surface_height_near(self.x, y, self.z),
            None => terrain.mesh_surface_height_at(self.x, self.z),
        }
    }

    /// The spot, authored in a segment's coordinates, in the world's.
    pub fn placed_in(&self, frame: &SegmentFrame) -> Self {
        // A segment turns about +Y only, which never mixes y into x or z.
        let at = frame.to_world(Point3::new(self.x, self.y.unwrap_or(0.0), self.z));
        Self {
            x: at.x,
            y: self.y.map(|_| at.y),
            z: at.z,
        }
    }
}

/// The highest ground at a map position.
impl From<(f32, f32)> for GroundSpot {
    fn from((x, z): (f32, f32)) -> Self {
        Self { x, y: None, z }
    }
}

/// The ground nearest a point.
impl From<(f32, f32, f32)> for GroundSpot {
    fn from((x, y, z): (f32, f32, f32)) -> Self {
        Self { x, y: Some(y), z }
    }
}

impl<'de> Deserialize<'de> for GroundSpot {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        deserializer.deserialize_tuple(3, SpotVisitor)
    }
}

/// Reads a [`GroundSpot`] from two numbers or three.
struct SpotVisitor;

impl<'de> Visitor<'de> for SpotVisitor {
    type Value = GroundSpot;

    fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str("a position, (x, z) or (x, y, z)")
    }

    fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<GroundSpot, A::Error> {
        let mut required = |index| {
            seq.next_element::<f32>()?
                .ok_or_else(|| A::Error::invalid_length(index, &self))
        };
        let (first, second) = (required(0)?, required(1)?);
        Ok(match seq.next_element::<f32>()? {
            Some(third) => (first, second, third).into(),
            None => (first, second).into(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_numbers_are_a_map_position_and_three_give_a_height() {
        let read = |text: &str| ron::from_str::<GroundSpot>(text);
        assert_eq!(read("(3, -4.5)").unwrap(), (3.0, -4.5).into());
        assert_eq!(read("(3.0, -8, 4.5,)").unwrap(), (3.0, -8.0, 4.5).into());
        for wrong in ["()", "(1.0)", "(1.0, 2.0, 3.0, 4.0)", "(x: 1.0, z: 2.0)"] {
            assert!(read(wrong).is_err(), "{wrong} was read as a position");
        }
    }

    /// Its height goes with it when its segment is moved and turned, and one
    /// that has none gains none.
    #[test]
    fn a_segment_carries_its_spots_heights() {
        let frame = SegmentFrame::new(Point3::new(100.0, 20.0, 0.0), 1);
        let world = frame.to_world(Point3::new(3.0, -8.0, 4.0));

        let low = GroundSpot::from((3.0, -8.0, 4.0)).placed_in(&frame);
        assert_eq!(low, (world.x, world.y, world.z).into());
        let highest = GroundSpot::from((3.0, 4.0)).placed_in(&frame);
        assert_eq!(highest, (world.x, world.z).into());
    }
}
