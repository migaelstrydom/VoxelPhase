//! Collision detection and spatial math.
//!
//! This module provides:
//! - Core collision types: `ContactPoint`, `ContactManifold`, `FeatureId`
//! - The convex shapes, `ConvexShape`: their volume, inertia, shadow and bounds
//! - Placed shapes: `ShapeView` (convex, what dispatch takes) and `SurfaceView` (triangles)
//! - `ConvexSupport` trait for GJK/EPA/CCD
//! - Segment geometry utilities
//! - Contact reduction (area-maximizing)
//! - AABB for spatial queries
//! - Sphere-triangle intersection tests and the closest point of a triangle
//! - Ray-triangle intersection (Möller–Trumbore)
//! - Triangles in a tree of boxes, for nearest-distance and ray-crossing queries
//! - A triangle surface in a collider's frame, with neighbours and a region index
//! - Continuous collision detection (CCD)
//! - Mesh patch types for terrain queries

mod aabb;
pub mod capsule;
pub mod contact;
pub mod contact_reducer;
pub mod continuous;
pub mod convex_hull;
mod convex_shape;
pub mod coplanar_faces;
pub mod discrete;
pub mod dispatch;
pub mod hull_bevel;
pub mod hull_split;
pub mod mesh;
mod mesh_patch;
pub mod obb;
pub mod ray_triangle;
pub mod sat;
pub mod segment;
pub mod shape_view;
mod solid_inertia;
pub mod sphere_triangle;
pub mod support;
mod surface;
pub mod surface_view;
pub mod triangle;
pub mod triangle_closest;
pub mod triangle_surface;
pub mod triangle_tree;

pub use aabb::AABB;
pub use convex_hull::ConvexHull;
pub use convex_shape::ConvexShape;
pub use mesh_patch::{MeshPatch, PatchTriangle};
pub use ray_triangle::RayHit;
pub use shape_view::ShapeView;
pub use surface::SurfaceId;
pub use surface_view::SurfaceView;
pub use triangle::Triangle;
pub use triangle_surface::{Facet, TriangleSurface};
