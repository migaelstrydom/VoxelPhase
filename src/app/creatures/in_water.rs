//! Where a swimming creature starts: in the water column over an authored
//! bed, at its share of the way down.

use nalgebra::Point3;
use specs::World;

use crate::app::spawnables::shared::ground::named_ground;
use crate::terrain::GroundSpot;
use crate::water::WaterWorld;

/// The point at `depth_share` of the way down the water over `pos` (0 just
/// under the surface, 1 just over the floor), kept `clearance` off both, or
/// `None` where there is no water there deep enough to hold the creature.
pub fn spawn_point_in_water(
    world: &World,
    pos: GroundSpot,
    depth_share: f32,
    clearance: f32,
) -> Option<Point3<f32>> {
    let floor = named_ground(world, pos)?;
    let water = world.try_fetch::<WaterWorld>()?;
    let here = water
        .query()
        .sample(Point3::new(pos.x, floor + clearance, pos.z))?;
    let top = here.surface - clearance;
    let bottom = here.floor + clearance;
    if top <= bottom {
        log::warn!(
            "a swimmer at {:?} needs {:.2} m of water and has {:.2} m: left out",
            pos.xz(),
            2.0 * clearance,
            here.surface - here.floor
        );
        return None;
    }
    Some(Point3::new(
        pos.x,
        top + (bottom - top) * depth_share,
        pos.z,
    ))
}
