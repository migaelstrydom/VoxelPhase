//! The oyster shell as the game draws it: lying open, close to, turned over,
//! and with its pearl in it.

use nalgebra::{Isometry3, Point3, Vector3};

use crate::app::spawnables::{OysterShellDef, PearlDef};
use crate::core::error::EngineResult;
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::rendering::visual_bench::scene::{
    SceneCamera, SceneContext, SceneEnvironment, SceneMesh, SceneShot, VisualScene,
};
use crate::rendering::visual_bench::scenes::flat_ground::ground;

/// How high the shell's floor lies over the ground, m.
const FLOOR: f32 = 0.16;

pub struct Oyster;

impl VisualScene for Oyster {
    fn name(&self) -> &str {
        "oyster"
    }

    fn description(&self) -> &str {
        "The oyster shell: lying open, from above, from the side, turned over, and with its pearl."
    }

    fn shots(&self, ctx: &SceneContext) -> EngineResult<Vec<SceneShot>> {
        let materials = OysterShellDef::materials(ctx.textures)?;
        let ids: Vec<MaterialId> = (0..materials.len() as u32).map(MaterialId).collect();
        let model = OysterShellDef::model(&ids);
        let shot = |label: &str, overturned: bool, eye: Point3<f32>| {
            let turned = OysterShellDef {
                pos: (0.0, 0.0, 0.0),
                yaw: 25.0,
                overturned,
            }
            .rotation();
            let primitives = || model.parts().iter().flat_map(|part| part.primitives.iter());
            // Down until the lowest of it meets the ground.
            let lowest = primitives()
                .flat_map(|p| p.vertices.iter())
                .map(|v| (turned * v.pos).y)
                .fold(f32::MAX, f32::min);
            let pose = Isometry3::from_parts((Vector3::y() * -lowest).into(), turned);
            let mut scene = vec![ground()];
            scene.extend(primitives().map(|primitive| {
                let material = &materials[primitive.material.0 as usize];
                let mesh = SceneMesh::new(primitive.vertices.clone(), primitive.indices.clone())
                    .with_transform(pose.to_homogeneous())
                    .with_surface(material.surface_params());
                match &material.diffuse_texture {
                    Some(texture) => mesh.with_texture(texture.clone()),
                    None => mesh,
                }
            }));
            let camera = SceneCamera::looking_at(eye, Point3::new(0.0, 0.2, 0.0));
            SceneShot::new(label, camera.with_fov(42.0))
                .with_environment(
                    SceneEnvironment::default()
                        .with_sun(Vector3::new(0.5, 0.5, 0.7))
                        .with_sun_colour(Colour::new(1.0, 0.82, 0.6, 1.0)),
                )
                .with_meshes(scene)
        };
        // The pearl on the shell's floor, about as low as it rolls.
        let mut with_pearl = shot("pearl", false, Point3::new(0.3, 1.3, 2.2));
        let pearl = PearlDef::material();
        let at = Isometry3::translation(0.0, FLOOR + PearlDef::RADIUS, 0.0);
        let ball = PearlDef::model(&[MaterialId(0)]);
        with_pearl = with_pearl.with_meshes(
            ball.parts()
                .iter()
                .flat_map(|part| part.primitives.iter())
                .map(|p| {
                    SceneMesh::new(p.vertices.clone(), p.indices.clone())
                        .with_transform(at.to_homogeneous())
                        .with_surface(pearl.surface_params())
                }),
        );
        Ok(vec![
            with_pearl,
            shot("open", false, Point3::new(0.6, 1.9, 3.4)),
            shot("above", false, Point3::new(0.0, 4.2, 0.6)),
            shot("side", false, Point3::new(1.2, 0.5, 3.6)),
            shot("overturned", true, Point3::new(0.6, 1.7, 3.4)),
        ])
    }
}
