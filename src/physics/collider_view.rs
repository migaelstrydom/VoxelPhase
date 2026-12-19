//! A collider where it stands in the world, for whoever asks what it touches.
//!
//! The two kinds of shape are met by different routines, a convex one whole
//! and a triangle surface triangle by triangle, so a reader of contacts
//! matches on the kind before it can ask anything but bounds.

use nalgebra::{Isometry3, Point3};

use crate::collision::{ShapeView, SurfaceView, AABB};

use super::collider_shape::ColliderShape;

/// A placed collider, by what it touches with.
#[derive(Clone, Copy)]
pub enum ColliderView<'a> {
    Convex(ShapeView<'a>),
    Surface(SurfaceView<'a>),
}

impl<'a> ColliderView<'a> {
    /// `shape` with its frame standing at `pose`.
    #[inline]
    pub fn new(shape: &'a ColliderShape, pose: Isometry3<f32>) -> Self {
        match shape {
            ColliderShape::Convex(shape) => ColliderView::Convex(ShapeView {
                center: Point3::from(pose.translation.vector),
                rotation: pose.rotation,
                shape,
            }),
            ColliderShape::Surface(surface) => ColliderView::Surface(SurfaceView {
                pose,
                triangles: surface.triangles(),
            }),
        }
    }

    /// The world-space AABB of what touches, expanded by `margin`.
    pub fn query_aabb(&self, margin: f32) -> AABB {
        match self {
            ColliderView::Convex(view) => view.query_aabb(margin),
            ColliderView::Surface(view) => view.query_aabb(margin),
        }
    }
}
