//! The sculpture catalogue (`app::sculptures`): every look made as a
//! sculpture, one shot each, its levels of detail side by side from the
//! finest on the left, in plain plaster over its tints, so its shapes and
//! how each level holds up can be judged without its materials.

use nalgebra::{Point3, Vector3};

use crate::app::sculptures;
use crate::core::error::EngineResult;
use crate::model::Mesh;
use crate::rendering::visual_bench::scene::{
    SceneCamera, SceneContext, SceneEnvironment, SceneMesh, SceneShot, VisualScene,
};
use crate::rendering::visual_bench::scenes::flat_ground::ground;
use crate::sculpture::Sculpted;

/// Gap between two levels side by side, as a share of the look's width.
const GAP: f32 = 0.25;

/// The camera's field of view, degrees.
const FOV: f32 = 30.0;

pub struct Sculptures;

/// The least and most corners of everything in `meshes`.
fn bounds<'a>(meshes: impl Iterator<Item = &'a Mesh>) -> (Vector3<f32>, Vector3<f32>) {
    meshes.flat_map(|mesh| &mesh.vertices).fold(
        (Vector3::repeat(f32::MAX), Vector3::repeat(f32::MIN)),
        |(least, most), vertex| (least.inf(&vertex.pos), most.sup(&vertex.pos)),
    )
}

/// Every level of `sculpted` side by side along +X, standing on the ground,
/// and the middle of the row and its width.
fn row(sculpted: &Sculpted) -> (Vec<SceneMesh>, Point3<f32>, f32) {
    let (least, most) = bounds(sculpted.meshes_at(0).map(|(_, _, mesh)| mesh));
    let size = most - least;
    let step = size.x * (1.0 + GAP);
    let levels = sculpted.levels();
    let meshes = (0..levels)
        .flat_map(|level| {
            let at = Vector3::new(
                step * level as f32 - least.x - size.x * 0.5,
                -least.y,
                -least.z - size.z * 0.5,
            );
            sculpted.meshes_at(level).map(move |(_, _, mesh)| {
                SceneMesh::new(mesh.vertices.clone(), mesh.indices.clone()).at(at)
            })
        })
        .collect();
    let width = step * (levels - 1) as f32 + size.x;
    let middle = Point3::new(step * (levels - 1) as f32 * 0.5, size.y * 0.5, 0.0);
    (meshes, middle, width.max(size.y))
}

impl VisualScene for Sculptures {
    fn name(&self) -> &str {
        "sculptures"
    }

    fn description(&self) -> &str {
        "Every look in the sculpture catalogue at each of its levels of detail, in plaster."
    }

    fn shots(&self, _ctx: &SceneContext) -> EngineResult<Vec<SceneShot>> {
        let environment = SceneEnvironment::default().with_sun(Vector3::new(-0.42, 0.68, 0.6));
        Ok(sculptures::all()
            .into_iter()
            .map(|(name, sculpture)| {
                let (mut meshes, middle, width) = row(&sculpture.sculpt());
                meshes.push(ground());
                let distance = width * 0.6 / (FOV.to_radians() * 0.5).tan();
                let eye = middle + Vector3::new(0.0, 0.35, 1.0).normalize() * distance;
                SceneShot::new(name, SceneCamera::looking_at(eye, middle).with_fov(FOV))
                    .with_environment(environment.clone())
                    .with_meshes(meshes)
            })
            .collect())
    }
}
