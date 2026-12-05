//! Quadrics: sums of squared distances, to planes and to the linear fields
//! an attribute follows across a triangle, kept as coefficients so that
//! two can be merged by adding them.

/// A weighted sum of squared distances from a point to planes:
/// `xᵀ A x + 2 b·x + c` over the sum of the planes' weights.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Quadric {
    /// `A`'s upper triangle: xx, xy, xz, yy, yz, zz.
    a: [f64; 6],
    b: [f64; 3],
    c: f64,
    /// The sum of the weights of everything added in.
    weight: f64,
}

impl Quadric {
    /// The squared distance to the plane `normal · x + offset = 0`, times
    /// `weight`. `normal` need not be of unit length: a field's gradient is
    /// a plane's normal scaled by how fast the field changes.
    pub fn plane(normal: [f64; 3], offset: f64, weight: f64) -> Self {
        let [x, y, z] = normal;
        Self {
            a: [x * x, x * y, x * z, y * y, y * z, z * z].map(|v| v * weight),
            b: [x * offset, y * offset, z * offset].map(|v| v * weight),
            c: offset * offset * weight,
            weight,
        }
    }

    pub fn add(&mut self, other: &Self) {
        for (mine, theirs) in self.a.iter_mut().zip(other.a) {
            *mine += theirs;
        }
        for (mine, theirs) in self.b.iter_mut().zip(other.b) {
            *mine += theirs;
        }
        self.c += other.c;
        self.weight += other.weight;
    }

    pub fn plus(mut self, other: &Self) -> Self {
        self.add(other);
        self
    }

    /// The weighted sum of squared distances from `p`.
    pub fn eval(&self, p: [f64; 3]) -> f64 {
        let [xx, xy, xz, yy, yz, zz] = self.a;
        let [x, y, z] = p;
        x * x * xx
            + y * y * yy
            + z * z * zz
            + 2.0 * (x * y * xy + x * z * xz + y * z * yz)
            + 2.0 * (x * self.b[0] + y * self.b[1] + z * self.b[2])
            + self.c
    }

    pub fn weight(&self) -> f64 {
        self.weight
    }
}

/// How far each wedge's attributes are from the linear fields they follow
/// across the triangles about it, for each attribute `j`:
/// `Σ w (g·p + d − s_j)²`, expanded so it can be summed over triangles as
/// `field(p) − 2 s_j G_j·(p, 1) + s_j² Σw`. Kept flat, every wedge's in
/// one array, as there are as many as vertices.
#[derive(Clone, Debug)]
pub(crate) struct AttributeQuadrics {
    attributes: usize,
    /// Each wedge's `Σ w (g·p + d)²` over every attribute; its weight is
    /// `Σ w`.
    fields: Vec<Quadric>,
    /// Each wedge's `Σ w (g, d)`, one per attribute.
    gradients: Vec<[f64; 4]>,
}

impl AttributeQuadrics {
    pub fn new(wedges: usize, attributes: usize) -> Self {
        Self {
            attributes,
            fields: vec![Quadric::default(); wedges],
            gradients: vec![[0.0; 4]; wedges * attributes],
        }
    }

    /// Adds a triangle's fields to `wedge`: attribute `j` changes across it
    /// at `fields[j].0` and is `fields[j].1` at the origin, weighted by
    /// `weight`.
    pub fn add_triangle(&mut self, wedge: usize, fields: &[([f64; 3], f64)], weight: f64) {
        let sums = &mut self.gradients[wedge * self.attributes..(wedge + 1) * self.attributes];
        for (sum, &(gradient, offset)) in sums.iter_mut().zip(fields) {
            let mut field = Quadric::plane(gradient, offset, weight);
            field.weight = 0.0;
            self.fields[wedge].add(&field);
            for (s, v) in sum
                .iter_mut()
                .zip([gradient[0], gradient[1], gradient[2], offset])
            {
                *s += v * weight;
            }
        }
        self.fields[wedge].weight += weight;
    }

    /// Adds `from`'s sums into `into`'s.
    pub fn merge(&mut self, from: usize, into: usize) {
        let field = self.fields[from];
        self.fields[into].add(&field);
        let k = self.attributes;
        for j in 0..k {
            let theirs = self.gradients[from * k + j];
            for (m, t) in self.gradients[into * k + j].iter_mut().zip(theirs) {
                *m += t;
            }
        }
    }

    /// The weighted sum of squared differences between `values`, held at
    /// `p`, and the fields of `a` and `b` together there, without building
    /// the sum.
    pub fn eval_pair(&self, a: usize, b: usize, p: [f64; 3], values: &[f64]) -> f64 {
        let mut error = self.fields[a].eval(p) + self.fields[b].eval(p);
        let weight = self.fields[a].weight + self.fields[b].weight;
        let k = self.attributes;
        for (j, &value) in values.iter().enumerate() {
            let (mine, theirs) = (self.gradients[a * k + j], self.gradients[b * k + j]);
            let along = (mine[0] + theirs[0]) * p[0]
                + (mine[1] + theirs[1]) * p[1]
                + (mine[2] + theirs[2]) * p[2]
                + mine[3]
                + theirs[3];
            error += value * value * weight - 2.0 * value * along;
        }
        error
    }
}

/// The linear field a value takes across a triangle, from its values at the
/// corners: its gradient in the triangle's plane, and its value at the
/// origin. `None` for a triangle with no area.
pub(crate) fn linear_field(corners: [[f64; 3]; 3], values: [f64; 3]) -> Option<([f64; 3], f64)> {
    let e1 = sub(corners[1], corners[0]);
    let e2 = sub(corners[2], corners[0]);
    let normal = cross(e1, e2);
    let area2 = dot(normal, normal);
    if area2 <= f64::EPSILON * f64::EPSILON {
        return None;
    }
    let (d1, d2) = (values[1] - values[0], values[2] - values[0]);
    let along1 = cross(e2, normal);
    let along2 = cross(normal, e1);
    let gradient = [0, 1, 2].map(|i| (d1 * along1[i] + d2 * along2[i]) / area2);
    Some((gradient, values[0] - dot(gradient, corners[0])))
}

pub(crate) fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub(crate) fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub(crate) fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub(crate) fn length(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_plane_quadric_measures_squared_distance() {
        let q = Quadric::plane([0.0, 0.0, 1.0], -2.0, 1.0);
        assert!((q.eval([5.0, -3.0, 5.0]) - 9.0).abs() < 1e-12);
    }

    #[test]
    fn a_linear_field_reproduces_its_corners() {
        let corners = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.5]];
        let values = [0.2, 0.7, -0.4];
        let (g, d) = linear_field(corners, values).unwrap();
        for (corner, value) in corners.iter().zip(values) {
            assert!((dot(g, *corner) + d - value).abs() < 1e-12);
        }
    }

    #[test]
    fn a_value_on_its_field_has_no_error_and_one_off_it_has() {
        let corners = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        let field = linear_field(corners, [0.0, 1.0, 0.0]).unwrap();
        let mut q = AttributeQuadrics::new(2, 1);
        q.add_triangle(0, &[field], 2.0);
        assert!(q.eval_pair(0, 1, [0.5, 0.0, 0.0], &[0.5]).abs() < 1e-12);
        assert!((q.eval_pair(0, 1, [0.5, 0.0, 0.0], &[1.5]) - 2.0).abs() < 1e-12);
    }
}
