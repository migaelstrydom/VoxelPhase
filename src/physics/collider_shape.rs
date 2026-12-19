//! What a collider touches the world with, and the solid that stands for it.
//!
//! ```text
//!   ColliderShape ─┬─ Convex ───────────────▶ touches as itself
//!                  │     └──────────────────┐
//!                  └─ Surface               ├─▶ solid(): what weighs it, and
//!                        ├─ solid ──────────┘    what fluids and blasts see
//!                        └─ triangles ──────▶ touch, where the body is static
//! ```

use std::sync::Arc;

use crate::collision::{ConvexShape, TriangleSurface};

/// How round a box's or a hull's corners and edges are, m, unless its
/// collider says otherwise: nothing made is knife-sharp. See
/// [`ColliderDesc::bluntness`](super::ColliderDesc::bluntness).
pub const CORNER_ROUNDING: f32 = 0.01;

/// Shape of a collider.
#[derive(Debug, Clone)]
pub enum ColliderShape {
    /// A convex solid, which touches as it is.
    Convex(ConvexShape),
    /// Triangles to touch, and a convex solid for everything else.
    Surface(Arc<SolidSurface>),
}

/// A triangle surface and the convex solid that stands for it: the triangles
/// are touched and nothing else, having no volume; the solid is what is
/// weighed and what fluids and blasts see, and is never touched. Both are in
/// the collider's frame.
#[derive(Debug)]
pub struct SolidSurface {
    triangles: Arc<TriangleSurface>,
    solid: ConvexShape,
}

impl SolidSurface {
    /// `triangles` as the skin of `solid`, which should be wrapped round them.
    pub fn new(triangles: Arc<TriangleSurface>, solid: ConvexShape) -> Self {
        Self { triangles, solid }
    }

    /// What is touched.
    pub fn triangles(&self) -> &Arc<TriangleSurface> {
        &self.triangles
    }

    /// What is weighed, and what fluids and blasts see.
    pub fn solid(&self) -> &ConvexShape {
        &self.solid
    }
}

impl From<ConvexShape> for ColliderShape {
    fn from(shape: ConvexShape) -> Self {
        ColliderShape::Convex(shape)
    }
}

impl ColliderShape {
    /// The convex solid the collider is to all but contacts: what weighs it
    /// and what fluids and blasts see, where its bulk does not say otherwise.
    /// A surface's encloses the hollows of its triangles, so nothing that
    /// asks what is touched, or cuts what is struck, may read it.
    pub fn solid(&self) -> &ConvexShape {
        match self {
            ColliderShape::Convex(shape) => shape,
            ColliderShape::Surface(surface) => surface.solid(),
        }
    }

    /// Radius of the shape's sharpest feature, m, if its collider does not
    /// declare one: a ball and a capsule meet things with their own curve, a
    /// box, a hull and triangles with a corner rounded by
    /// [`CORNER_ROUNDING`].
    pub fn default_bluntness(&self) -> f32 {
        match self {
            ColliderShape::Convex(
                ConvexShape::Sphere { radius } | ConvexShape::Capsule { radius, .. },
            ) => *radius,
            ColliderShape::Convex(ConvexShape::Box { .. } | ConvexShape::Hull { .. })
            | ColliderShape::Surface(_) => CORNER_ROUNDING,
        }
    }

    /// Radius of the ball round the collider's origin that holds everything
    /// of it that touches.
    pub fn bounding_radius(&self) -> f32 {
        match self {
            ColliderShape::Convex(shape) => shape.bounding_radius(),
            ColliderShape::Surface(surface) => surface.triangles().reach(),
        }
    }

    /// Radius of the XZ footprint, on a horizontal surface, of what touches.
    pub fn footprint_radius(&self) -> f32 {
        match self {
            ColliderShape::Convex(shape) => shape.footprint_radius(),
            ColliderShape::Surface(surface) => surface.triangles().reach(),
        }
    }

    /// Whether a collider of this shape stops what comes to it, be it a body,
    /// a cast or a ray, on a body that is static or not. A convex shape always
    /// does. A triangle surface does only on a static body, its triangles
    /// taken where they stand with no motion of their own; on any other body
    /// it is passed through.
    pub fn stops_others(&self, body_is_static: bool) -> bool {
        match self {
            ColliderShape::Convex(_) => true,
            ColliderShape::Surface(_) => body_is_static,
        }
    }

    /// Whether this is a triangle surface, which no convex routine takes.
    pub fn is_surface(&self) -> bool {
        matches!(self, ColliderShape::Surface(_))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The narrowphase snapshots every collider's shape each frame, so a
    /// shape stays two words.
    #[test]
    fn a_shape_is_two_words() {
        assert_eq!(std::mem::size_of::<ColliderShape>(), 16);
        assert_eq!(std::mem::size_of::<ConvexShape>(), 16);
    }
}
