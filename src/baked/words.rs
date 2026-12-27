//! Things as 32-bit words: what a key is hashed from and what a file holds.
//! A float is its bits, so what is read back is exactly what was written.

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Quaternion, Translation3, UnitQuaternion, Vector3};

use crate::collision::convex_hull::HullFace;
use crate::collision::{ConvexHull, Triangle};
use crate::model::{Mesh, Transform};
use crate::rendering::vertex::Vertex;

/// Something written as words, and read back the same.
pub trait Words: Sized {
    /// Adds it to `out`.
    fn write(&self, out: &mut Vec<u32>);

    /// The next one in `from`; `None` if the words run out or say something
    /// it cannot be.
    fn read(from: &mut Reader) -> Option<Self>;
}

/// Words being read, from the first on.
pub struct Reader<'a> {
    left: &'a [u32],
}

impl<'a> Reader<'a> {
    pub fn new(words: &'a [u32]) -> Self {
        Self { left: words }
    }

    /// Whether every word has been read.
    pub fn is_done(&self) -> bool {
        self.left.is_empty()
    }

    fn word(&mut self) -> Option<u32> {
        let (&word, left) = self.left.split_first()?;
        self.left = left;
        Some(word)
    }

    fn floats<const N: usize>(&mut self) -> Option<[f32; N]> {
        let (words, left) = self.left.split_first_chunk::<N>()?;
        self.left = left;
        Some(words.map(f32::from_bits))
    }
}

fn write_floats(floats: &[f32], out: &mut Vec<u32>) {
    out.extend(floats.iter().map(|x| x.to_bits()));
}

impl Words for u32 {
    fn write(&self, out: &mut Vec<u32>) {
        out.push(*self);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        from.word()
    }
}

impl Words for usize {
    fn write(&self, out: &mut Vec<u32>) {
        out.push(u32::try_from(*self).expect("a count fits a word"));
    }

    fn read(from: &mut Reader) -> Option<Self> {
        from.word().map(|word| word as usize)
    }
}

impl Words for f32 {
    fn write(&self, out: &mut Vec<u32>) {
        out.push(self.to_bits());
    }

    fn read(from: &mut Reader) -> Option<Self> {
        from.word().map(f32::from_bits)
    }
}

impl<T: Words> Words for Vec<T> {
    fn write(&self, out: &mut Vec<u32>) {
        self.len().write(out);
        for item in self {
            item.write(out);
        }
    }

    fn read(from: &mut Reader) -> Option<Self> {
        let count = usize::read(from)?;
        (0..count).map(|_| T::read(from)).collect()
    }
}

impl<T: Words> Words for Option<T> {
    fn write(&self, out: &mut Vec<u32>) {
        u32::from(self.is_some()).write(out);
        if let Some(item) = self {
            item.write(out);
        }
    }

    fn read(from: &mut Reader) -> Option<Self> {
        match from.word()? {
            0 => Some(None),
            1 => T::read(from).map(Some),
            _ => None,
        }
    }
}

impl<A: Words, B: Words> Words for (A, B) {
    fn write(&self, out: &mut Vec<u32>) {
        self.0.write(out);
        self.1.write(out);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        Some((A::read(from)?, B::read(from)?))
    }
}

impl<T: Words> Words for Arc<T> {
    fn write(&self, out: &mut Vec<u32>) {
        T::write(self, out);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        T::read(from).map(Arc::new)
    }
}

impl Words for [u32; 3] {
    fn write(&self, out: &mut Vec<u32>) {
        out.extend(self);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        Some([from.word()?, from.word()?, from.word()?])
    }
}

impl Words for Vector3<f32> {
    fn write(&self, out: &mut Vec<u32>) {
        write_floats(self.as_slice(), out);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        from.floats::<3>().map(Self::from)
    }
}

impl Words for Point3<f32> {
    fn write(&self, out: &mut Vec<u32>) {
        self.coords.write(out);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        Vector3::read(from).map(Self::from)
    }
}

impl Words for UnitQuaternion<f32> {
    fn write(&self, out: &mut Vec<u32>) {
        write_floats(self.coords.as_slice(), out);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        let [i, j, k, w] = from.floats()?;
        Some(Self::new_unchecked(Quaternion::new(w, i, j, k)))
    }
}

impl Words for Isometry3<f32> {
    fn write(&self, out: &mut Vec<u32>) {
        self.translation.vector.write(out);
        self.rotation.write(out);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        let translation = Translation3::from(Vector3::read(from)?);
        Some(Self::from_parts(translation, UnitQuaternion::read(from)?))
    }
}

impl Words for Transform {
    fn write(&self, out: &mut Vec<u32>) {
        self.translation.write(out);
        self.rotation.write(out);
        self.scale.write(out);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        Some(Self {
            translation: Vector3::read(from)?,
            rotation: UnitQuaternion::read(from)?,
            scale: Vector3::read(from)?,
        })
    }
}

impl Words for Vertex {
    fn write(&self, out: &mut Vec<u32>) {
        let Self {
            pos,
            color,
            tex_coords,
            normal,
            ao,
        } = self;
        write_floats(pos.as_slice(), out);
        write_floats(color.as_slice(), out);
        write_floats(tex_coords.as_slice(), out);
        write_floats(normal.as_slice(), out);
        ao.write(out);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        Some(Self {
            pos: from.floats::<3>()?.into(),
            color: from.floats::<4>()?.into(),
            tex_coords: from.floats::<2>()?.into(),
            normal: from.floats::<3>()?.into(),
            ao: f32::read(from)?,
        })
    }
}

impl Words for Mesh {
    fn write(&self, out: &mut Vec<u32>) {
        self.vertices.write(out);
        self.indices.write(out);
    }

    fn read(from: &mut Reader) -> Option<Self> {
        Some(Self::new(Vec::read(from)?, Vec::read(from)?))
    }
}

/// Its corners and faces: the rest is worked out from them, the same each
/// time.
impl Words for ConvexHull {
    fn write(&self, out: &mut Vec<u32>) {
        self.vertices.write(out);
        self.faces.len().write(out);
        for face in &self.faces {
            face.vertex_indices.len().write(out);
            out.extend(face.vertex_indices.iter().map(|&i| u32::from(i)));
            face.normal.write(out);
        }
    }

    fn read(from: &mut Reader) -> Option<Self> {
        let vertices = Vec::read(from)?;
        let count = usize::read(from)?;
        let faces = (0..count)
            .map(|_| {
                let corners = usize::read(from)?;
                Some(HullFace {
                    vertex_indices: (0..corners)
                        .map(|_| u16::try_from(from.word()?).ok())
                        .collect::<Option<_>>()?,
                    normal: Vector3::read(from)?,
                })
            })
            .collect::<Option<_>>()?;
        Some(Self::new(vertices, faces))
    }
}

/// Adds `triangles`' corners to `out`, and the normals any were given: what
/// a fit is made from.
pub fn write_triangles(triangles: &[Triangle], out: &mut Vec<u32>) {
    triangles.len().write(out);
    for triangle in triangles {
        for corner in [triangle.v0, triangle.v1, triangle.v2] {
            corner.write(out);
        }
        triangle.given_normal().write(out);
    }
}
