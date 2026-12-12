//! Streamers that trail: each a chain of points led by its root, which
//! the body carries, the rest following through the water behind it; the
//! streamer's vertices bound to the chain once and bent with it.
//!
//! ```text
//!   body pose ─► root ─► each point kept its rest spacing behind the one
//!                        ahead, carrying no drift of its own, pulled
//!                        gently back to its rest place, never under it
//!   chain + ripple ─► each bound vertex: where its segment now lies, at
//!                     the offset it had from the rest segment
//! ```
//!
//! Not a rope: nothing collides, and the chain only draws.

use std::f32::consts::TAU;

use nalgebra::{Isometry3, Matrix3, Point3, Rotation3, Vector3};

use crate::model::MeshPrimitive;

/// How fast a point is drawn back to its rest place on the body, per
/// second: slow, so a streamer trails as the body swims and turns, and
/// lies out again as it settles.
const RETURN: f32 = 0.4;

/// A jump of the body farther than this in a frame is not swimming, m:
/// the chain is laid out at rest again.
const JUMP: f32 = 1.0;

/// How far a ripple's crest swings a streamer to its side, at its tip, m:
/// at rest, and more at a sprint.
const RIPPLE_SWING: (f32, f32) = (0.018, 0.035);

/// From one ripple's crest to the next along a streamer, m.
const RIPPLE_LENGTH: f32 = 0.45;

/// Ripples a second that pass any point of a streamer.
const RIPPLE_RATE: f32 = 0.6;

/// How close to a streamer's line a vertex must lie to be bent with it, m:
/// a ribbon's half-width and a little more.
const BIND_REACH: f32 = 0.025;

/// How far along its line from the root a vertex must lie to be bent with
/// it, m: nearer, it is the body's, which the root is pinned to, and so
/// is whatever of the body lies by the root.
const BIND_FROM: f32 = 0.03;

/// One streamer's line at rest, in the body's frame, root first.
#[derive(Clone, Debug)]
pub struct TrailLine {
    /// Its points, root first.
    points: Vec<Vector3<f32>>,
    /// How far each point lies from the one before it, along the line, m.
    spacing: Vec<f32>,
    /// How far along the line each point lies from the root, m.
    along: Vec<f32>,
}

impl TrailLine {
    /// A line through `points`, root first: at least two.
    pub fn through(points: Vec<Vector3<f32>>) -> Self {
        assert!(points.len() >= 2, "a streamer's line has two points");
        let spacing: Vec<f32> = std::iter::once(0.0)
            .chain(points.windows(2).map(|pair| (pair[1] - pair[0]).norm()))
            .collect();
        let along = spacing
            .iter()
            .scan(0.0, |total, step| {
                *total += step;
                Some(*total)
            })
            .collect();
        Self {
            points,
            spacing,
            along,
        }
    }

    /// The same line with each point moved by `place`.
    pub fn mapped(&self, place: impl Fn(Vector3<f32>) -> Vector3<f32>) -> Self {
        Self::through(self.points.iter().map(|p| place(*p)).collect())
    }

    /// Its whole length, m.
    fn length(&self) -> f32 {
        *self.along.last().unwrap_or(&0.0)
    }
}

/// A frame along a segment: its way along, its side (level, square to it)
/// and its up, as the columns of a rotation.
fn segment_frame(from: Vector3<f32>, to: Vector3<f32>) -> Matrix3<f32> {
    let along = (to - from).try_normalize(1e-6).unwrap_or_else(Vector3::z);
    let side = Vector3::y()
        .cross(&along)
        .try_normalize(1e-6)
        .unwrap_or_else(Vector3::x);
    let up = along.cross(&side);
    Matrix3::from_columns(&[along, side, up])
}

/// A vertex bound to a streamer: which segment of which line it lies by,
/// how far along it, and where it lies off it in the segment's own frame.
#[derive(Clone, Copy, Debug)]
struct Binding {
    /// Which mesh of the rig's rest meshes, and which vertex of it.
    mesh: usize,
    vertex: usize,
    /// Which line, and which segment of it (from point `segment`).
    line: usize,
    segment: usize,
    /// How far along the segment, 0 to 1.
    t: f32,
    /// Its offset from the line, in the segment's frame at rest.
    offset: Vector3<f32>,
}

/// The streamers of a rig: their lines at rest and the vertices bound to
/// them. Shared by every swimmer of a kind.
#[derive(Clone, Debug)]
pub struct Trails {
    lines: Vec<TrailLine>,
    bindings: Vec<Binding>,
}

impl Trails {
    /// `lines`, each vertex of `rest` that lies by one bound to its nearest
    /// segment.
    pub fn bind(lines: Vec<TrailLine>, rest: &[MeshPrimitive]) -> Self {
        let mut bindings = Vec::new();
        for (mesh, primitive) in rest.iter().enumerate() {
            for (vertex, v) in primitive.vertices.iter().enumerate() {
                let mut nearest: Option<(f32, Binding)> = None;
                for (line_index, line) in lines.iter().enumerate() {
                    for segment in 0..line.points.len() - 1 {
                        let (from, to) = (line.points[segment], line.points[segment + 1]);
                        let way = to - from;
                        let t = ((v.pos - from).dot(&way) / way.norm_squared().max(1e-9))
                            .clamp(0.0, 1.0);
                        let off = v.pos - (from + way * t);
                        let distance = off.norm();
                        let along = line.along[segment] + way.norm() * t;
                        if distance > BIND_REACH
                            || along < BIND_FROM
                            || nearest.is_some_and(|(best, _)| best <= distance)
                        {
                            continue;
                        }
                        let frame = segment_frame(from, to);
                        nearest = Some((
                            distance,
                            Binding {
                                mesh,
                                vertex,
                                line: line_index,
                                segment,
                                t,
                                offset: frame.transpose() * off,
                            },
                        ));
                    }
                }
                if let Some((_, binding)) = nearest {
                    bindings.push(binding);
                }
            }
        }
        Self { lines, bindings }
    }

    /// The same streamers placed by `place`, which moves a point as the
    /// rig's part transform does and scales by `scale` alike every way,
    /// keeping up up: bound where they were sculpted, drawn where placed.
    pub fn placed(&self, place: impl Fn(Vector3<f32>) -> Vector3<f32>, scale: f32) -> Self {
        Self {
            lines: self.lines.iter().map(|line| line.mapped(&place)).collect(),
            bindings: self
                .bindings
                .iter()
                .map(|binding| Binding {
                    offset: binding.offset * scale,
                    ..*binding
                })
                .collect(),
        }
    }

    /// How many vertices are bound to a streamer.
    #[cfg(test)]
    pub fn bound(&self) -> usize {
        self.bindings.len()
    }
}

/// Where one swimmer's streamers are: each line's points in the world,
/// where the body was a frame ago, and the ripple's clock.
#[derive(Clone, Debug, Default)]
pub struct TrailState {
    /// Each line's points now, in the world, root first.
    points: Vec<Vec<Point3<f32>>>,
    /// The body's pose the frame before.
    body: Option<Isometry3<f32>>,
    /// Seconds the ripples have run.
    clock: f32,
}

impl TrailState {
    /// Every line laid out at rest about `body`.
    fn lay_out(&mut self, trails: &Trails, body: &Isometry3<f32>) {
        self.points = trails
            .lines
            .iter()
            .map(|line| {
                line.points
                    .iter()
                    .map(|p| body * Point3::from(*p))
                    .collect()
            })
            .collect();
    }

    /// Carry the streamers `dt` seconds on with the body now at `body`.
    pub fn follow(&mut self, trails: &Trails, body: &Isometry3<f32>, dt: f32) {
        let jumped = self
            .body
            .is_none_or(|was| (was.translation.vector - body.translation.vector).norm() > JUMP);
        if jumped || self.points.len() != trails.lines.len() {
            self.lay_out(trails, body);
        }
        self.body = Some(*body);
        self.clock += dt;
        let pulled = 1.0 - (-RETURN * dt).exp();
        // A streamer in water is all drag: a point keeps no drift of its
        // own, and moves only as the point ahead drags it and its rest
        // place draws it. Drift carried from frame to frame would carry
        // each frame's correction on into the next, and the chain would
        // kink.
        for (line, points) in trails.lines.iter().zip(self.points.iter_mut()) {
            points[0] = body * Point3::from(line.points[0]);
            for index in 1..points.len() {
                let rest = body * Point3::from(line.points[index]);
                let mut at = points[index];
                at += (rest - at) * pulled;
                // Kept its spacing behind the point ahead.
                let ahead = points[index - 1];
                let way = (at - ahead)
                    .try_normalize(1e-6)
                    .unwrap_or_else(|| (rest - ahead).normalize());
                at = ahead + way * line.spacing[index];
                // Never under where it lies at rest: over the floor.
                at.y = at.y.max(rest.y);
                points[index] = at;
            }
        }
    }

    /// Bend each bound vertex of `meshes` (shaped from `rest`) to where its
    /// streamer lies, `body` the body's pose, swinging at `effort` (0 idle,
    /// 1 a sprint).
    pub fn bend(
        &self,
        trails: &Trails,
        body: &Isometry3<f32>,
        effort: f32,
        rest: &[MeshPrimitive],
        meshes: &mut [MeshPrimitive],
    ) {
        if self.points.len() != trails.lines.len() {
            return;
        }
        let into_body = body.inverse();
        let swing = RIPPLE_SWING.0 + (RIPPLE_SWING.1 - RIPPLE_SWING.0) * effort.clamp(0.0, 1.0);
        let lines: Vec<Vec<Vector3<f32>>> = self
            .points
            .iter()
            .map(|points| points.iter().map(|p| (into_body * p).coords).collect())
            .collect();
        for binding in &trails.bindings {
            let line = &trails.lines[binding.line];
            let now = &lines[binding.line];
            let (i, j) = (binding.segment, binding.segment + 1);
            let at_rest = segment_frame(line.points[i], line.points[j]);
            let bent = segment_frame(now[i], now[j]);
            let along = line.along[i] + (line.along[j] - line.along[i]) * binding.t;
            let share = along / line.length().max(1e-6);
            let ripple = swing
                * share
                * (TAU * (along / RIPPLE_LENGTH - RIPPLE_RATE * self.clock) + binding.line as f32)
                    .sin();
            let centre = now[i] + (now[j] - now[i]) * binding.t + bent.column(1) * ripple;
            let from = &rest[binding.mesh].vertices[binding.vertex];
            let to = &mut meshes[binding.mesh].vertices[binding.vertex];
            to.pos = centre + bent * binding.offset;
            let turn = Rotation3::from_matrix_unchecked(bent * at_rest.transpose());
            to.normal = turn * from.normal;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Mesh;
    use crate::rendering::material::MaterialId;
    use crate::rendering::vertex::Vertex;
    use nalgebra::{Translation3, UnitQuaternion, Vector2, Vector4};

    /// A streamer straight back from the origin, a metre long.
    fn line() -> TrailLine {
        TrailLine::through(
            (0..=10)
                .map(|i| Vector3::new(0.0, 0.0, -0.1 * i as f32))
                .collect(),
        )
    }

    fn trails() -> Trails {
        Trails::bind(vec![line()], &[])
    }

    #[test]
    fn a_streamer_keeps_its_length_and_trails_behind_a_body_that_swims_aside() {
        let trails = trails();
        let mut state = TrailState::default();
        let mut body = Isometry3::identity();
        state.follow(&trails, &body, 1.0 / 60.0);
        // Swim off sideways at half a metre a second for a second.
        for _ in 0..60 {
            body.translation.vector.x += 0.5 / 60.0;
            state.follow(&trails, &body, 1.0 / 60.0);
        }
        let points = &state.points[0];
        for pair in points.windows(2) {
            assert!(((pair[1] - pair[0]).norm() - 0.1).abs() < 1e-4);
        }
        let tip = points.last().unwrap();
        assert!(
            tip.x < body.translation.vector.x - 0.05,
            "its tip trails {} m behind the body at {}",
            tip.x,
            body.translation.vector.x
        );
        // Left still, it lies out behind the body again.
        for _ in 0..600 {
            state.follow(&trails, &body, 1.0 / 60.0);
        }
        let tip = state.points[0].last().unwrap();
        let rest = body * Point3::new(0.0, 0.0, -1.0);
        assert!(
            (tip - rest).norm() < 0.05,
            "it settles {} m off",
            (tip - rest).norm()
        );
    }

    #[test]
    fn a_streamer_never_sinks_under_where_it_lies_at_rest() {
        let trails = trails();
        let mut state = TrailState::default();
        let mut body = Isometry3::identity();
        state.follow(&trails, &body, 1.0 / 60.0);
        // The body dives.
        for _ in 0..60 {
            body.translation.vector.y -= 0.3 / 60.0;
            state.follow(&trails, &body, 1.0 / 60.0);
        }
        for (index, point) in state.points[0].iter().enumerate() {
            let rest = body * Point3::new(0.0, 0.0, -0.1 * index as f32);
            assert!(point.y >= rest.y - 1e-5);
        }
    }

    #[test]
    fn a_bound_vertex_keeps_its_offset_from_its_streamer_as_it_bends() {
        let vertex = Vertex {
            pos: Vector3::new(0.01, 0.0, -0.55),
            color: Vector4::repeat(1.0),
            tex_coords: Vector2::zeros(),
            normal: Vector3::y(),
            ao: 1.0,
        };
        let rest = vec![MeshPrimitive::new(
            Mesh::new(vec![vertex], Vec::new()),
            MaterialId(0),
        )];
        let trails = Trails::bind(vec![line()], &rest);
        assert_eq!(trails.bound(), 1);
        let mut state = TrailState::default();
        let body = Isometry3::from_parts(
            Translation3::new(2.0, 0.0, 1.0),
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 0.7),
        );
        state.follow(&trails, &body, 1.0 / 60.0);
        let mut meshes = rest.clone();
        state.bend(&trails, &body, 0.0, &rest, &mut meshes);
        // Laid out at rest, the ripple aside, it is where it was.
        let moved = (meshes[0].vertices[0].pos - rest[0].vertices[0].pos).norm();
        assert!(moved <= RIPPLE_SWING.0 + 1e-4, "it moved {moved} m");
    }
}
