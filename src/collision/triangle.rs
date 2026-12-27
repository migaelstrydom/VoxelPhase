//! Triangle primitive for collision detection and spatial queries.

use nalgebra::{Point3, Vector3};

use super::AABB;

/// The least squared length of the edges' cross product that says which way
/// a triangle faces: about 5 mm² of area.
const LEAST_CROSS: f32 = 1e-10;

/// A triangle represented by three vertices.
#[derive(Debug, Clone, Copy)]
pub struct Triangle {
    pub v0: Point3<f32>,
    pub v1: Point3<f32>,
    pub v2: Point3<f32>,
    /// The unit normal it was given, where whoever made it knows better than
    /// its corners do: a sliver is thinner than its corners can be placed,
    /// and which way they say it faces is noise.
    facing: Option<Vector3<f32>>,
}

impl Triangle {
    pub fn new(v0: Point3<f32>, v1: Point3<f32>, v2: Point3<f32>) -> Self {
        Self {
            v0,
            v1,
            v2,
            facing: None,
        }
    }

    /// The same triangle, known to face along the unit vector `normal`
    /// whatever its corners say.
    pub fn facing(self, normal: Vector3<f32>) -> Self {
        Self {
            facing: Some(normal),
            ..self
        }
    }

    /// The unit normal it was [given](Self::facing), if it was.
    pub fn given_normal(&self) -> Option<Vector3<f32>> {
        self.facing
    }

    /// The face normal its corners give, not normalized: twice its area long.
    pub fn normal_unnormalized(&self) -> Vector3<f32> {
        let e1 = self.v1 - self.v0;
        let e2 = self.v2 - self.v0;
        e1.cross(&e2)
    }

    /// The unit face normal: the one it was [given](Self::facing), or its
    /// corners', or up for one too small for them to say.
    pub fn normal(&self) -> Vector3<f32> {
        if let Some(normal) = self.facing {
            return normal;
        }
        let n = self.normal_unnormalized();
        let len_sq = n.magnitude_squared();
        if len_sq > LEAST_CROSS {
            n / len_sq.sqrt()
        } else {
            Vector3::y()
        }
    }

    /// Whether something going along `travel` comes at it from in front.
    pub fn faces(&self, travel: &Vector3<f32>) -> bool {
        let normal = self.facing.unwrap_or_else(|| self.normal_unnormalized());
        normal.dot(travel) < 0.0
    }

    /// Get a vertex by index (0, 1, or 2).
    pub fn vertex(&self, index: usize) -> Point3<f32> {
        match index {
            0 => self.v0,
            1 => self.v1,
            _ => self.v2,
        }
    }

    /// Compute the axis-aligned bounding box of this triangle.
    pub fn aabb(&self) -> AABB {
        AABB::new(
            Point3::new(
                self.v0.x.min(self.v1.x).min(self.v2.x),
                self.v0.y.min(self.v1.y).min(self.v2.y),
                self.v0.z.min(self.v1.z).min(self.v2.z),
            ),
            Point3::new(
                self.v0.x.max(self.v1.x).max(self.v2.x),
                self.v0.y.max(self.v1.y).max(self.v2.y),
                self.v0.z.max(self.v1.z).max(self.v2.z),
            ),
        )
    }

    /// Get an edge by index (0, 1, or 2).
    /// Returns (start, end) of the edge.
    pub fn edge(&self, index: usize) -> (Point3<f32>, Point3<f32>) {
        match index {
            0 => (self.v0, self.v1),
            1 => (self.v1, self.v2),
            _ => (self.v2, self.v0),
        }
    }
}
