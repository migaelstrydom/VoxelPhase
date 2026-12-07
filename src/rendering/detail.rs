//! Choosing which of a model's levels of detail to draw: the coarsest whose
//! deviation from the finest would look no larger than a pixel from where
//! the camera stands.
//!
//! ```text
//!   update_scene ──▶ DetailSelector { eye, focal_px }
//!   draw_model ──nearest distance, scale──▶ choose(model) ──▶ the finest,
//!                                                            or a DetailLevel's model
//! ```

use std::sync::Arc;

use nalgebra::{Matrix4, Vector3};

use crate::model::Model;

/// How large a level's deviation from the finest may look on screen, px,
/// for the level to be drawn in its place.
const MOST_DEVIATION_PX: f32 = 1.0;

/// Picks which level of a model to draw, from how large each level's
/// deviation would look from the eye.
#[derive(Clone, Copy, Debug)]
pub struct DetailSelector {
    /// Where the camera is, in world space.
    eye: Vector3<f32>,
    /// Pixels a metre spans, square to the view, a metre from the eye.
    focal_px: f32,
}

impl DetailSelector {
    /// For a view through the perspective `projection` from `eye`, onto a
    /// target `height_px` tall.
    pub fn new(projection: &Matrix4<f32>, eye: Vector3<f32>, height_px: u32) -> Self {
        // The projection scales y by 1 / tan(half the vertical field of
        // view), which carries a metre a metre away to that many half
        // heights of the target.
        Self {
            eye,
            focal_px: projection[(1, 1)].abs() * height_px as f32 * 0.5,
        }
    }

    /// The level of `model` to draw when the nearest of it is `distance`
    /// from the eye and it is drawn at `scale` times its own size: the
    /// coarsest whose deviation looks small enough, or the finest if none
    /// does.
    pub fn choose<'m>(&self, model: &'m Arc<Model>, distance: f32, scale: f32) -> &'m Arc<Model> {
        model
            .coarser()
            .iter()
            .rev()
            .find(|level| self.on_screen(level.deviation * scale, distance) <= MOST_DEVIATION_PX)
            .map_or(model, |level| &level.model)
    }

    /// How far from the eye `centre` is, less `radius`: how near the
    /// nearest of a sphere comes, nothing if the eye is inside it.
    pub fn distance_to(&self, centre: &Vector3<f32>, radius: f32) -> f32 {
        ((centre - self.eye).norm() - radius).max(0.0)
    }

    /// How many pixels across a sphere of `radius` about `centre` looks.
    pub fn pixels_across(&self, centre: &Vector3<f32>, radius: f32) -> f32 {
        self.on_screen(2.0 * radius, self.distance_to(centre, radius))
    }

    /// How many pixels `length` metres spans, square to the view, at
    /// `distance` from the eye.
    fn on_screen(&self, length: f32, distance: f32) -> f32 {
        if distance <= 0.0 {
            return f32::INFINITY;
        }
        length * self.focal_px / distance
    }
}

/// How many times larger than its model `transform` draws it, along the
/// axis it stretches most.
pub fn largest_scale(transform: &Matrix4<f32>) -> f32 {
    (0..3)
        .map(|axis| transform.fixed_view::<3, 1>(0, axis).norm())
        .fold(0.0, f32::max)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Mesh;
    use crate::model::{MeshPrimitive, ModelPart};
    use crate::rendering::material::MaterialId;

    /// A model with coarser levels 1 cm and 4 cm off the finest.
    fn levels() -> Model {
        let parts = || {
            vec![ModelPart::new(vec![MeshPrimitive::new(
                Mesh::default(),
                MaterialId(0),
            )])]
        };
        Model::from_levels(parts(), [(parts(), 0.01), (parts(), 0.04)])
    }

    /// 1000 px to a metre a metre away: a 1080-row target seen through a
    /// field of view of about 57°.
    fn selector() -> DetailSelector {
        let mut projection = Matrix4::identity();
        projection[(1, 1)] = 1000.0 / 540.0;
        DetailSelector::new(&projection, Vector3::zeros(), 1080)
    }

    #[test]
    fn the_coarsest_level_that_looks_a_pixel_off_is_drawn() {
        let model = Arc::new(levels());
        let deviation = |distance: f32, scale: f32| {
            let chosen = selector().choose(&model, distance, scale);
            if Arc::ptr_eq(chosen, &model) {
                0.0
            } else {
                model
                    .coarser()
                    .iter()
                    .find(|level| Arc::ptr_eq(&level.model, chosen))
                    .unwrap()
                    .deviation
            }
        };
        // 1 cm is a pixel at 10 m, 4 cm at 40 m.
        assert_eq!(deviation(5.0, 1.0), 0.0);
        assert_eq!(deviation(10.0, 1.0), 0.01);
        assert_eq!(deviation(39.0, 1.0), 0.01);
        assert_eq!(deviation(40.0, 1.0), 0.04);
        // Drawn twice its size, it looks twice as far off.
        assert_eq!(deviation(20.0, 2.0), 0.01);
        // From inside it, the finest.
        assert_eq!(deviation(0.0, 1.0), 0.0);
    }

    #[test]
    fn a_model_with_no_coarser_levels_is_drawn_as_it_is() {
        let model = Arc::new(Model::single_level(vec![ModelPart::new(Vec::new())]));
        assert!(Arc::ptr_eq(selector().choose(&model, 1000.0, 1.0), &model));
    }

    #[test]
    fn the_largest_scale_is_the_most_stretched_axis() {
        let transform = Matrix4::new_nonuniform_scaling(&Vector3::new(1.0, 3.0, 2.0));
        assert_eq!(largest_scale(&transform), 3.0);
    }

    /// A sphere's size on screen is judged from its nearest point: a metre
    /// across with its near side 10 m off is 100 px, and from inside it,
    /// it fills the view.
    #[test]
    fn a_sphere_looks_its_diameter_across_from_its_near_side() {
        let across = selector().pixels_across(&Vector3::new(0.0, 0.0, -10.5), 0.5);
        assert!((across - 100.0).abs() < 1e-3, "{across}");
        assert!(selector()
            .pixels_across(&Vector3::zeros(), 0.5)
            .is_infinite());
    }
}
