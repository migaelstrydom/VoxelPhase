//! The flying thistle, a moving platform's deck, in each of its states: as
//! whoever waits for it sees it, from the side as it passes, from above, from
//! under it, and from on it.

use nalgebra::{Point3, Vector3};

use crate::app::spawnables::{thistle_materials, thistle_states};
use crate::core::error::EngineResult;
use crate::rendering::colour::Colour;
use crate::rendering::visual_bench::scene::{
    SceneCamera, SceneContext, SceneEnvironment, SceneShot, VisualScene,
};
use crate::rendering::visual_bench::scenes::placed_model::posed_model;

/// How high over nothing its middle is, m: it is flown over a void.
const MIDDLE: Point3<f32> = Point3::new(0.0, 3.0, 0.0);

/// Where a camera stands from its middle, and what it looks at, also from
/// there.
type View = (&'static str, Vector3<f32>, Vector3<f32>);

/// From eye height on a brink ahead of it, as it comes to be boarded.
const BOARDING: View = (
    "boarding",
    Vector3::new(1.1, 1.75, 4.3),
    Vector3::new(0.0, 0.0, 0.0),
);
const SIDE: View = (
    "side",
    Vector3::new(7.0, 0.7, -0.4),
    Vector3::new(0.0, 0.0, -0.4),
);
const OVERHEAD: View = (
    "overhead",
    Vector3::new(0.01, 7.0, -0.6),
    Vector3::new(0.0, 0.0, -0.4),
);
const UNDER: View = (
    "under",
    Vector3::new(2.6, -2.6, 2.4),
    Vector3::new(0.0, 0.0, -0.2),
);
const ABOARD: View = (
    "aboard",
    Vector3::new(0.3, 1.8, -1.0),
    Vector3::new(0.0, 0.1, 1.2),
);
const CLOSE: View = (
    "close",
    Vector3::new(2.6, 0.9, 1.4),
    Vector3::new(1.3, 0.1, 0.5),
);

/// Which views each state is seen from.
const SEEN: [(&str, &[View]); 5] = [
    ("open", &[BOARDING, OVERHEAD, UNDER, CLOSE]),
    ("flying", &[BOARDING, SIDE, OVERHEAD, UNDER, ABOARD, CLOSE]),
    ("turned_back", &[OVERHEAD]),
    ("climbing", &[SIDE]),
    ("landed_on", &[BOARDING]),
];

pub struct Thistle;

impl VisualScene for Thistle {
    fn name(&self) -> &str {
        "thistle"
    }

    fn description(&self) -> &str {
        "The flying thistle: open, flying, turning back, climbing and landed on, from all sides."
    }

    fn shots(&self, ctx: &SceneContext) -> EngineResult<Vec<SceneShot>> {
        let materials = thistle_materials(ctx.textures)?;
        let states = thistle_states();
        let shots = SEEN.iter().flat_map(|(name, views)| {
            let materials = &materials;
            let posed = states.iter().find(|(state, _)| state == name);
            posed.into_iter().flat_map(move |(_, posed)| {
                views.iter().map(move |(view, eye, at)| {
                    let camera = SceneCamera::looking_at(MIDDLE + eye, MIDDLE + at);
                    SceneShot::new(format!("{name}_{view}"), camera.with_fov(42.0))
                        .with_environment(late_afternoon())
                        .with_meshes(posed_model(
                            &posed.model,
                            &posed.poses,
                            materials,
                            MIDDLE.coords,
                        ))
                })
            })
        });
        Ok(shots.collect())
    }
}

/// A low warm sun, as over the garden.
fn late_afternoon() -> SceneEnvironment {
    SceneEnvironment::default()
        .with_sun(Vector3::new(0.6, 0.62, 0.4))
        .with_sun_colour(Colour::rgb(1.0, 0.82, 0.6))
        .with_ambient(Colour::rgb(0.2, 0.22, 0.28))
}
