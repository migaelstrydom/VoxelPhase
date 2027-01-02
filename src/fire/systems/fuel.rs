//! What of a body can burn, found out when it is first asked.

use nalgebra::{Isometry3, Point3};
use specs::shred::ResourceId;
use specs::{Entity, Read, ReadStorage, SystemData, World};

use crate::components::ModelInstance;
use crate::fire::burn_points::{self, BurnPoint};
use crate::fire::{Kindling, Tinder};
use crate::rendering::material::MaterialManager;
use crate::terrain::TerrainWorld;
use crate::water::WaterWorld;

/// Everything that says what of a body can burn, and how wet it is.
#[derive(SystemData)]
pub struct Fuel<'a> {
    models: ReadStorage<'a, ModelInstance>,
    materials: Option<Read<'a, MaterialManager>>,
    terrain: Option<Read<'a, TerrainWorld>>,
    water: Option<Read<'a, WaterWorld>>,
}

impl Fuel<'_> {
    /// The kindling of `entity`, which stands at `pose`: points over its look,
    /// soaked where they are under water. None if it has no look. Scattering
    /// them is dear, so ask once.
    pub fn of(&self, entity: Entity, pose: &Isometry3<f32>) -> Option<Kindling> {
        let look = &self.models.get(entity)?.model;
        let mut points = burn_points::over(look, Tinder::of(self.materials.as_deref()));
        // Roots and whatever else is in the ground do not burn.
        if let Some(terrain) = &self.terrain {
            points.retain(|point: &BurnPoint| {
                let at = pose * point.position;
                !terrain.is_mesh_solid_at(at.x, at.y, at.z)
            });
        }
        let mut kindling = Kindling::new(points);
        if let Some(water) = &self.water {
            let water = water.query();
            kindling.soak(pose, |at: &Point3<f32>| water.surface_over(*at).is_some());
        }
        Some(kindling)
    }
}
