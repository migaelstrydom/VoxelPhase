//! The topple test: whether the footings a body has left carry it. A rule
//! of thumb over outlines seen from above, with no bodies in it.

use nalgebra::Point2;

/// A convex outline on the ground, seen from above: x across, world z up.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Outline {
    /// Its corners in order, anticlockwise. Fewer than three for one that
    /// bears on nothing.
    corners: Vec<Point2<f32>>,
}

impl Outline {
    /// The outline round `points`.
    pub fn round(points: impl IntoIterator<Item = Point2<f32>>) -> Self {
        let mut points: Vec<Point2<f32>> = points.into_iter().collect();
        points.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
        points.dedup();
        if points.len() < 3 {
            return Self::default();
        }
        // One side of it from left to right, then the other back.
        let mut corners = side(points.iter());
        corners.extend(side(points.iter().rev()));
        if corners.len() < 3 {
            return Self::default();
        }
        Self { corners }
    }

    pub fn corners(&self) -> &[Point2<f32>] {
        &self.corners
    }

    pub fn is_empty(&self) -> bool {
        self.corners.is_empty()
    }

    /// The area it encloses, m².
    pub fn area(&self) -> f32 {
        self.edges()
            .map(|(a, b)| 0.5 * a.coords.perp(&b.coords))
            .sum()
    }

    /// How far inside it `at` is from its nearest side, m; negative outside.
    pub fn margin(&self, at: Point2<f32>) -> f32 {
        if self.is_empty() {
            return f32::NEG_INFINITY;
        }
        self.edges()
            .map(|(a, b)| (b - a).perp(&(at - a)) / (b - a).norm())
            .fold(f32::INFINITY, f32::min)
    }

    fn edges(&self) -> impl Iterator<Item = (Point2<f32>, Point2<f32>)> + '_ {
        let next = self.corners.iter().cycle().skip(1);
        self.corners.iter().copied().zip(next.copied())
    }
}

/// The corners of one side of an outline, over `points` in order along it:
/// those it turns left at, without the last, which starts the other side.
fn side<'a>(points: impl Iterator<Item = &'a Point2<f32>>) -> Vec<Point2<f32>> {
    let mut side: Vec<Point2<f32>> = Vec::new();
    for point in points {
        while let [.., a, b] = side[..] {
            if (b - a).perp(&(point - b)) > 0.0 {
                break;
            }
            side.pop();
        }
        side.push(*point);
    }
    side.pop();
    side
}

/// What stands on footings.
#[derive(Debug, Clone, Copy)]
pub struct Held {
    /// What it weighs, kg.
    pub mass: f32,
    /// Its centre of mass, seen from above.
    pub centre: Point2<f32>,
}

/// What becomes of something held by the footings it has left.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// They carry it.
    Stands,
    /// They do not, and it is big enough to give a warning before it goes.
    Creaks,
    /// It goes at once.
    Falls,
}

/// When what is left of something's footings no longer carries it.
#[derive(Debug, Clone, Copy)]
pub struct ToppleRule {
    /// The least share of the ground it was built to bear on that it stands
    /// on, however well that is spread under it.
    pub least_bearing: f32,
    /// The mass from which it creaks before it falls, kg.
    pub creak_mass: f32,
}

impl Default for ToppleRule {
    fn default() -> Self {
        Self {
            least_bearing: 0.25,
            creak_mass: 1500.0,
        }
    }
}

impl ToppleRule {
    /// Judges `held` on the footings whose outlines are `left`, having been
    /// built to bear on `built` m² of ground: it stands while its centre is
    /// over the ground they stand round, and they bear on enough of it.
    pub fn judge(&self, held: &Held, left: &[&Outline], built: f32) -> Verdict {
        if left.is_empty() {
            return Verdict::Falls;
        }
        let bearing: f32 = left.iter().map(|outline| outline.area()).sum();
        let corners = left.iter().flat_map(|outline| outline.corners());
        let support = Outline::round(corners.copied());
        let carries = support.margin(held.centre) >= 0.0 && bearing >= self.least_bearing * built;
        if carries {
            Verdict::Stands
        } else if held.mass >= self.creak_mass {
            Verdict::Creaks
        } else {
            Verdict::Falls
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RULE: ToppleRule = ToppleRule {
        least_bearing: 0.25,
        creak_mass: 1000.0,
    };

    /// A square of half side `half` about `(x, z)`.
    fn square(x: f32, z: f32, half: f32) -> Outline {
        Outline::round(
            [(-half, -half), (half, half), (half, -half), (-half, half)]
                .map(|(dx, dz)| Point2::new(x + dx, z + dz)),
        )
    }

    fn held(x: f32, z: f32, mass: f32) -> Held {
        Held {
            mass,
            centre: Point2::new(x, z),
        }
    }

    /// Four feet of 1 m² at the corners of a square 4 m across.
    fn four_feet() -> [Outline; 4] {
        [(-2.0, -2.0), (2.0, -2.0), (2.0, 2.0), (-2.0, 2.0)].map(|(x, z)| square(x, z, 0.5))
    }

    #[test]
    fn an_outline_goes_round_its_points_and_no_further() {
        let inside = [(0.0, 0.0), (0.5, 0.2), (1.0, 0.0), (0.0, -1.0)];
        let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
        let outline = Outline::round(
            inside
                .into_iter()
                .chain(corners)
                .map(|(x, z)| Point2::new(x, z)),
        );
        assert_eq!(outline.corners().len(), 4);
        assert!((outline.area() - 4.0).abs() < 1.0e-6);
        assert!((outline.margin(Point2::new(0.25, 0.0)) - 0.75).abs() < 1.0e-6);
        assert!((outline.margin(Point2::new(1.5, 0.0)) + 0.5).abs() < 1.0e-6);
    }

    #[test]
    fn points_in_a_line_bear_on_nothing() {
        let line = Outline::round([0.0, 1.0, 2.0].map(|x| Point2::new(x, x)));
        assert!(line.is_empty());
        assert_eq!(line.area(), 0.0);
        assert!(line.margin(Point2::new(1.0, 1.0)) < 0.0);
    }

    #[test]
    fn it_stands_while_its_centre_is_over_what_is_left() {
        let feet = four_feet();
        let all: Vec<&Outline> = feet.iter().collect();
        let light = held(0.1, 0.1, 10.0);
        assert_eq!(RULE.judge(&light, &all, 4.0), Verdict::Stands);
        // Three feet stand round the centre still, on its side of the line
        // between the two at either end.
        assert_eq!(RULE.judge(&light, &all[1..], 4.0), Verdict::Stands);
        assert_eq!(RULE.judge(&light, &all[..2], 4.0), Verdict::Falls);
    }

    #[test]
    fn it_falls_off_a_sliver_of_what_it_was_built_on() {
        let under = square(0.0, 0.0, 0.4);
        let light = held(0.0, 0.0, 10.0);
        assert_eq!(RULE.judge(&light, &[&under], 2.0), Verdict::Stands);
        assert_eq!(RULE.judge(&light, &[&under], 4.0), Verdict::Falls);
    }

    #[test]
    fn only_the_heavy_creak_and_only_while_something_holds_them() {
        let aside = square(3.0, 0.0, 0.5);
        assert_eq!(
            RULE.judge(&held(0.0, 0.0, 999.0), &[&aside], 1.0),
            Verdict::Falls
        );
        let heavy = held(0.0, 0.0, 1000.0);
        assert_eq!(RULE.judge(&heavy, &[&aside], 1.0), Verdict::Creaks);
        assert_eq!(RULE.judge(&heavy, &[], 1.0), Verdict::Falls);
    }
}
