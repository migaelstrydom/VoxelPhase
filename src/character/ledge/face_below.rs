use nalgebra::Point3;

/// How many heights the face under a held edge is felt for at.
pub const FACE_BELOW_SAMPLES: usize = 4;

/// The face under a held edge, where the legs hang: a point on it at each of
/// a few heights, highest first, or `None` where no face is within reach.
/// A face leaning out below its lip, swelling or curving, stands further out
/// at the feet than under the lip, where the hands' face was found.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FaceBelow {
    pub points: [Option<Point3<f32>>; FACE_BELOW_SAMPLES],
}

impl FaceBelow {
    /// Whether any face stands below the edge for the feet to rest on.
    pub fn any(&self) -> bool {
        self.points.iter().any(Option::is_some)
    }

    /// A point on the face at height `y`: between the two felt points about
    /// it, or the nearest felt point past either end.
    pub fn at_height(&self, y: f32) -> Option<Point3<f32>> {
        let felt: Vec<Point3<f32>> = self.points.iter().flatten().copied().collect();
        let (first, last) = (felt.first()?, felt.last()?);
        if y >= first.y {
            return Some(*first);
        }
        if y <= last.y {
            return Some(*last);
        }
        felt.windows(2).find_map(|pair| {
            let (above, below) = (pair[0], pair[1]);
            (y <= above.y && y >= below.y).then(|| {
                let t = (above.y - y) / (above.y - below.y).max(f32::EPSILON);
                above + (below - above) * t
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn leaning() -> FaceBelow {
        FaceBelow {
            points: [
                Some(Point3::new(0.0, 2.0, 0.0)),
                None,
                Some(Point3::new(-0.2, 1.0, 0.0)),
                Some(Point3::new(-0.3, 0.5, 0.0)),
            ],
        }
    }

    #[test]
    fn the_face_between_felt_points_is_between_them() {
        let face = leaning().at_height(1.5).expect("a face");
        assert!((face.x + 0.1).abs() < 1e-5, "{face}");
        let face = leaning().at_height(0.75).expect("a face");
        assert!((face.x + 0.25).abs() < 1e-5, "{face}");
    }

    #[test]
    fn past_the_felt_points_the_face_is_the_nearest() {
        assert_eq!(leaning().at_height(3.0), Some(Point3::new(0.0, 2.0, 0.0)));
        assert_eq!(leaning().at_height(0.0), Some(Point3::new(-0.3, 0.5, 0.0)));
    }

    #[test]
    fn no_face_felt_is_no_face() {
        assert!(!FaceBelow::default().any());
        assert_eq!(FaceBelow::default().at_height(1.0), None);
    }
}
