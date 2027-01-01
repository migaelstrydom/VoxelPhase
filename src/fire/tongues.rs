//! The flames of a burning body: a tongue standing on each point alight,
//! turned to the camera by the vertex stage and shaped by the fragment stage
//! (`shader/flame.vert`, `flame.frag`).

use nalgebra::{Matrix4, Point3, Vector2, Vector3, Vector4};

use crate::rendering::vertex::Vertex;

use super::burn_points::BurnPoint;
use super::burning::Burning;
use super::draught::Draught;
use super::look::FireLook;

/// Half a flame's width, for each metre between flames: wide enough that each
/// runs into the next, and no one of them is seen for itself.
const HALF_WIDTH: f32 = 1.35;
/// How much taller a flame stands on top of a thing than up its side, and in
/// the middle of its fire than at the edge.
const CROWN: f32 = 0.08;
const MIDDLE: f32 = 0.75;
/// How much of its height a flame keeps under an overhang, where it can only
/// lick along the surface.
const BENEATH: f32 = 0.45;
/// How much the height of a flame varies from one to the next, either side
/// of its own.
const VARIETY: f32 = 0.3;
/// How big the clumps are that turbulence tears a fire into, for one that
/// creeps over a thing, and for a tended one, whose small bed a finer pattern
/// suits: 1 is about as wide as a flame.
const CLUMP: f32 = 2.0;
const TENDED_CLUMP: f32 = 1.0;
/// How long a fire burns before the clock its noise is read by starts again, s:
/// longer than any but a tended one, whose flames jump as it does.
const CLOCK_WRAP: f32 = 512.0;
/// The heat a flame is drawn from: the shader fades a cooler one to nothing
/// that can be seen, and a fire dying down is mostly such.
const FAINTEST: f32 = 0.06;
/// The stretches a flame is drawn in, so that it can bend.
const STRETCHES: usize = 4;

/// A mesh of flames, turned as the world is and placed from their body: the
/// turbulence that tears them is read by where they are about it.
///
/// Each is a ribbon up the middle of its flame, both vertices of a rung
/// standing on it, packed into the ordinary vertex format:
///
/// ```text
///   position    on the flame's line   colour.r   heat, 0..1
///   texCoord    the corner:           colour.g   how coarse its tearing is
///               x -1 or 1 across,     colour.b   the fire's clock, s
///               y 0..1 up             colour.a   its height, m
///   normal      which way the line    ao         half its width, m
///               runs there
/// ```
#[derive(Clone, Debug, Default)]
pub struct TongueMesh {
    /// What the vertices are placed from, in the world: where the body is,
    /// at the height of the lowest point that burns. The gas gathers speed
    /// from there up.
    pub origin: Vector3<f32>,
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
}

impl TongueMesh {
    /// The flames of `fire`, which looks as `look` has it and whose body stands
    /// at `body_to_world`, farthest from `eye` first.
    pub fn of(
        fire: &Burning,
        look: &FireLook,
        body_to_world: &Matrix4<f32>,
        eye: &Point3<f32>,
    ) -> Self {
        let mut origin = body_to_world.fixed_view::<3, 1>(0, 3).into_owned();
        origin.y = fire
            .points()
            .iter()
            .map(|point| body_to_world.transform_point(&point.position).y)
            .fold(f32::INFINITY, f32::min);
        let turned = Matrix4::new_translation(&-origin) * body_to_world;
        let eye = eye - origin;
        let points = fire.points().iter().zip(look.draughts());
        let mut tongues: Vec<Tongue> = points
            .enumerate()
            .map(|(i, (point, draught))| (point, draught, fire.heat(i)))
            .filter(|(_, _, heat)| *heat > FAINTEST)
            .map(|(point, draught, heat)| Tongue::on(point, draught, heat, &turned))
            .collect();
        tongues.sort_unstable_by(|a, b| b.off(&eye).total_cmp(&a.off(&eye)));

        let clump = if fire.is_tended() {
            TENDED_CLUMP
        } else {
            CLUMP
        };
        let mut mesh = Self {
            origin,
            vertices: Vec::with_capacity(tongues.len() * 2 * (STRETCHES + 1)),
            indices: Vec::with_capacity(tongues.len() * 6 * STRETCHES),
        };
        let clock = noise_clock(fire.clock(), fire.seed());
        for tongue in &tongues {
            tongue.append(clock, clump, &mut mesh);
        }
        mesh
    }

    pub fn is_empty(&self) -> bool {
        self.vertices.is_empty()
    }
}

/// The clock the noise of a fire is read by, s, once it has burnt for `clock`.
/// Bodies alike that caught together would burn in step, but for their `seed`.
fn noise_clock(clock: f32, seed: f32) -> f32 {
    clock % CLOCK_WRAP + seed * CLOCK_WRAP
}

/// One flame, turned as the world is and placed from its body.
struct Tongue {
    /// The flame's line, from its root to its tip at full stretch.
    line: [Vector3<f32>; STRETCHES + 1],
    height: f32,
    half_width: f32,
    heat: f32,
}

impl Tongue {
    fn on(point: &BurnPoint, draught: &Draught, heat: f32, turned: &Matrix4<f32>) -> Self {
        let root = turned.transform_point(&point.position).coords;
        let normal = turned.transform_vector(&point.normal);
        let facing = if normal.y >= 0.0 {
            1.0 + CROWN * normal.y
        } else {
            1.0 + (1.0 - BENEATH) * normal.y
        };
        let varied = 1.0 + VARIETY * (2.0 * (point.seed * 5.17).fract() - 1.0);
        let gathered = 1.0 + MIDDLE * draught.middle * normal.y.max(0.0);
        let height = point.spacing * point.tinder.flame_height() * facing * gathered * varied;
        Self {
            line: std::array::from_fn(|rung| {
                let up = height * rung as f32 / STRETCHES as f32;
                root + Vector3::y() * up + turned.transform_vector(&draught.carried(up))
            }),
            height,
            half_width: point.spacing * HALF_WIDTH,
            heat,
        }
    }

    fn off(&self, eye: &Point3<f32>) -> f32 {
        (self.line[0] - eye.coords).norm_squared()
    }

    fn append(&self, clock: f32, clump: f32, mesh: &mut TongueMesh) {
        let base = mesh.vertices.len() as u32;
        for (rung, &at) in self.line.iter().enumerate() {
            let below = self.line[rung.saturating_sub(1)];
            let above = self.line[(rung + 1).min(STRETCHES)];
            let way = (above - below).normalize();
            let up = rung as f32 / STRETCHES as f32;
            mesh.vertices.extend([-1.0, 1.0].map(|across| Vertex {
                pos: at,
                color: Vector4::new(self.heat, clump, clock, self.height),
                tex_coords: Vector2::new(across, up),
                normal: way,
                ao: self.half_width,
            }));
        }
        for rung in 0..STRETCHES as u32 {
            let corners = [0, 1, 3, 0, 3, 2].map(|corner| base + 2 * rung + corner);
            mesh.indices.extend(corners);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fire::components::FireSeat;
    use nalgebra::Isometry3;

    /// The turbulence is read by where a vertex is about the mesh's origin:
    /// were that to slip against the body, the flames would slide over it.
    #[test]
    fn flames_are_placed_from_the_body_wherever_it_stands() {
        let mut fire = Burning::tended(&FireSeat {
            base: Vector3::new(0.0, 0.4, 0.0),
            size: Vector3::new(1.0, 1.0, 1.0),
        });
        fire.advance(2.0, Isometry3::identity());
        let eye = Point3::new(0.0, 2.0, 6.0);
        let away = Vector3::new(40.0, 8.0, -25.0);
        let look = FireLook::of(&fire, &Isometry3::identity());
        let here = TongueMesh::of(&fire, &look, &Matrix4::identity(), &eye);
        let there = TongueMesh::of(
            &fire,
            &look,
            &Isometry3::translation(away.x, away.y, away.z).to_homogeneous(),
            &(eye + away),
        );
        assert!(!here.is_empty());
        assert!((there.origin - here.origin - away).norm() < 1e-4);
        for (a, b) in here.vertices.iter().zip(&there.vertices) {
            assert!((a.pos - b.pos).norm() < 1e-4);
        }
        // The gas gathers speed from the lowest root up.
        let lowest = here
            .vertices
            .iter()
            .map(|v| v.pos.y)
            .fold(f32::INFINITY, f32::min);
        assert!(lowest.abs() < 1e-4);
    }

    /// The noise is not the same again after any time: wherever its clock
    /// jumped, every flame of the fire would.
    #[test]
    fn no_flame_jumps_while_its_body_burns() {
        for seed in [0.0, 0.5, 0.999] {
            let mut was = noise_clock(0.0, seed);
            for step in 1..=3000 {
                let now = noise_clock(step as f32 * 0.1, seed);
                assert!((now - was - 0.1).abs() < 1e-2, "{was} to {now}");
                was = now;
            }
        }
    }
}
