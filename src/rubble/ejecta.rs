//! Chunks of what a crater dug out, thrown from it as flinders.
//!
//! ```text
//!   Excavation (where the dug-out solid was, what it was made of, which way
//!   │           the crater opens)
//!   ▼
//!   Ejector::eject: as many chunks as the volume dug out affords, each
//!     from one dug-out sample: its place, its material
//!     Rock::random ──▶ Fragment::shaped ──▶ mesh, as the terrain draws it
//!     thrown out through the crater's opening, tilted towards the side it
//!     came from, small ones faster
//!   ▼
//!   Ejected: a Flight, a mesh and the crumble it ends in
//! ```
//!
//! The crater's own shape is the carve's; the chunks are only what is seen of
//! it leaving. Most of what a blast digs out goes as dust and smoke, so the
//! chunks carry a small share of it and are not taken from anywhere.

use std::f32::consts::PI;

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3, Vector4};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};

use super::dust::CrumbleSize;
use crate::flinders::{surface_area, Flight};
use crate::rendering::vertex::surface_character;
use crate::terrain::{Dug, Excavation, Fragment, FragmentMesh, VoxelMaterial};

/// Seed of the chunks' shapes and throws: a blast replays the same.
const EJECTA_SEED: u64 = 0xe1ec7a;

/// How a crater throws out chunks.
#[derive(Debug, Clone, Copy)]
pub struct Ejecta {
    /// Chunks per cubic metre dug out.
    pub per_cubic_metre: f32,
    /// Fewest chunks a blast that digs out anything throws: fewer read as
    /// stray pebbles, not as the ground flying.
    pub min_chunks: usize,
    /// Most chunks one blast throws. Each flies a ray against the terrain and
    /// the bodies every frame until it lands.
    pub max_chunks: usize,
    /// Cubic metres dug out per hero chunk: a big clod thrown slower and
    /// higher, which reads as the ground itself flying. At least one.
    pub cubic_metres_per_hero: f32,
    pub max_heroes: usize,
    /// Bounds on a hero's radius, m, and on its speed, m/s.
    pub hero_radius: (f32, f32),
    pub hero_speed: (f32, f32),
    /// Bounds on how far a hero's throw leans from the crater's opening,
    /// radians: steeper than the rest, so it clears the smoke and is seen
    /// against the sky.
    pub hero_lean: (f32, f32),
    /// Bounds on a chunk's radius, m. Small ones are more common.
    pub min_radius: f32,
    pub max_radius: f32,
    /// Lattice samples across a chunk's radius: enough for marching cubes to
    /// draw its faces flat and its edges sharp.
    pub samples_per_radius: f32,
    /// Bounds on how fast a chunk leaves, m/s: the largest at the least, the
    /// smallest at the most.
    pub min_speed: f32,
    pub max_speed: f32,
    /// Bounds on how far a chunk's throw leans from the crater's opening
    /// towards the side it came from, radians. A cone, not a fountain.
    pub min_lean: f32,
    pub max_lean: f32,
    /// Bounds on how fast a chunk tumbles, rad/s.
    pub min_spin: f32,
    pub max_spin: f32,
}

impl Default for Ejecta {
    fn default() -> Self {
        Self {
            per_cubic_metre: 6.0,
            min_chunks: 10,
            max_chunks: 28,
            cubic_metres_per_hero: 1.5,
            max_heroes: 2,
            hero_radius: (0.35, 0.45),
            hero_speed: (4.5, 6.5),
            hero_lean: (0.25, 0.5),
            min_radius: 0.06,
            max_radius: 0.3,
            samples_per_radius: 4.0,
            min_speed: 5.0,
            max_speed: 12.0,
            min_lean: 0.15,
            max_lean: 0.85,
            min_spin: 3.0,
            max_spin: 14.0,
        }
    }
}

/// One chunk thrown out of a crater.
pub struct Ejected {
    pub flight: Flight,
    /// Drawn as the terrain draws its material.
    pub mesh: FragmentMesh,
    /// What it is made of: its body, under any skin.
    pub material: VoxelMaterial,
    /// The crumble it ends in, if it is too small to break into shards.
    pub size: CrumbleSize,
}

/// Throws chunks out of each crater, from one seeded stream.
pub struct Ejector {
    pub rules: Ejecta,
    rng: StdRng,
}

impl Default for Ejector {
    fn default() -> Self {
        Self::for_blast(0)
    }
}

impl Ejector {
    /// The ejector of a level's `nth` blast, whose stream is its own.
    pub fn for_blast(nth: u64) -> Self {
        Self {
            rules: Ejecta::default(),
            rng: StdRng::seed_from_u64(EJECTA_SEED.wrapping_add(nth)),
        }
    }

    /// The chunks `excavation`'s crater throws out.
    pub fn eject(&mut self, excavation: &Excavation) -> Vec<Ejected> {
        if excavation.samples.is_empty() {
            return Vec::new();
        }
        let rules = self.rules;
        let count = ((excavation.volume * rules.per_cubic_metre).round() as usize)
            .clamp(rules.min_chunks, rules.max_chunks);
        let heroes =
            ((excavation.volume / rules.cubic_metres_per_hero) as usize).clamp(1, rules.max_heroes);
        let opening = excavation.opening();
        (0..count)
            .filter_map(|k| {
                let throw = if k < heroes {
                    Throw {
                        radius: self.rng.gen_range(rules.hero_radius.0..rules.hero_radius.1),
                        speed: self.rng.gen_range(rules.hero_speed.0..rules.hero_speed.1),
                        lean: rules.hero_lean,
                    }
                } else {
                    // Small chunks are the common ones, and the fastest: the
                    // cube of a uniform draw leans towards the bottom of the
                    // range.
                    let size = self.rng.gen::<f32>().powi(3);
                    let radius =
                        rules.min_radius * (rules.max_radius / rules.min_radius).powf(size);
                    let speed = (rules.max_speed + (rules.min_speed - rules.max_speed) * size)
                        * self.rng.gen_range(0.8..1.0);
                    Throw {
                        radius,
                        speed,
                        lean: (rules.min_lean, rules.max_lean),
                    }
                };
                self.chunk(excavation, opening, throw)
            })
            .collect()
    }

    /// One chunk thrown as `throw` says, from a dug-out sample picked at
    /// random.
    fn chunk(
        &mut self,
        excavation: &Excavation,
        opening: Vector3<f32>,
        Throw {
            radius,
            speed,
            lean,
        }: Throw,
    ) -> Option<Ejected> {
        let rules = self.rules;
        let mut dug = excavation.samples[self.rng.gen_range(0..excavation.samples.len())];
        // Anywhere in the voxel the sample stood for: a coarse lattice digs
        // out few samples, and chunks all leaving from one point read as a
        // spout.
        let jitter = Vector3::from_fn(|_, _| self.rng.gen_range(-0.5..0.5)) * excavation.spacing;
        dug.at += jitter;
        dug.depth -= jitter.magnitude();
        let start = start_of(&dug, excavation.centre, radius);

        let rock = Rock::random(radius, &mut self.rng);
        let spacing = radius / rules.samples_per_radius;
        let pose = Isometry3::from_parts(
            Translation3::from(start.coords),
            random_rotation(&mut self.rng),
        );
        let material = dug.material.broken_out();
        let fragment =
            Fragment::shaped(material, spacing, rock.reach(), pose, |p| rock.distance(p))?;
        // A clod of turf keeps its grass on the faces that were up.
        let skin = (material != dug.material).then_some(dug.material);
        let mesh = faceted(fragment.open_mesh(), skin);
        if mesh.indices.is_empty() {
            return None;
        }

        let away =
            (start - excavation.centre) - opening * opening.dot(&(start - excavation.centre));
        let away = away
            .try_normalize(1e-3)
            .unwrap_or_else(|| any_across(opening, &mut self.rng));
        let lean = self.rng.gen_range(lean.0..lean.1);
        let direction = opening * lean.cos() + away * lean.sin();
        // A big chunk turns slower: its edge would whirl.
        let spin = random_unit(&mut self.rng)
            * self.rng.gen_range(rules.min_spin..rules.max_spin)
            * (rules.max_radius / radius).min(1.0);

        let points: Vec<Vector3<f32>> = mesh.vertices.iter().map(|v| v.pos).collect();
        let mass = fragment.volume() * material.mass_density();
        let flight = Flight::new(mesh.origin, direction * speed, spin, points.iter().copied())
            .with_drag(surface_area(&points, &mesh.indices), mass);
        // A chunk's lattice is far finer than the ground's, so its own
        // sample count would crumble it as a slab: it crumbles as one sample
        // of the ground.
        let size = CrumbleSize {
            samples: 1,
            ..CrumbleSize::of(&fragment)
        };
        Some(Ejected {
            flight,
            size,
            mesh,
            material,
        })
    }
}

/// How one chunk is thrown.
struct Throw {
    /// m.
    radius: f32,
    /// m/s.
    speed: f32,
    /// Bounds on how far it leans from the crater's opening, radians.
    lean: (f32, f32),
}

/// Where a chunk of `radius` thrown from `dug` starts: where the sample was,
/// drawn in towards the charge at `centre` until the chunk is clear of the
/// crater's wall.
fn start_of(dug: &Dug, centre: Point3<f32>, radius: f32) -> Point3<f32> {
    let short = (radius - dug.depth).max(0.0);
    let inward = (centre - dug.at)
        .try_normalize(1e-3)
        .unwrap_or(Vector3::zeros());
    dug.at + inward * short.min((centre - dug.at).magnitude())
}

/// A rough convex lump: the overlap of a few half-spaces at random, inside a
/// ball, stretched flatter on one axis than the others.
struct Rock {
    /// Each face's outward normal and its distance from the centre, in the
    /// unstretched frame.
    faces: Vec<(Vector3<f32>, f32)>,
    /// The ball that bounds it, in the unstretched frame.
    radius: f32,
    /// How much each axis is scaled: at most 1.
    stretch: Vector3<f32>,
}

impl Rock {
    /// Faces per rock: few enough that each reads as a facet.
    const FACES: std::ops::Range<usize> = 6..10;

    fn random(radius: f32, rng: &mut impl Rng) -> Self {
        // One deep cut, a broken face across the lump, then the rest.
        let faces = std::iter::once((random_unit(rng), radius * rng.gen_range(0.3..0.45)))
            .chain(
                (0..rng.gen_range(Self::FACES))
                    .map(|_| (random_unit(rng), radius * rng.gen_range(0.45..0.85))),
            )
            .collect();
        Self {
            faces,
            radius: radius * 1.05,
            // Slabs as often as lumps: 1.4 to 2.2 times as long as thick.
            stretch: Vector3::new(1.0, rng.gen_range(0.45..0.7), rng.gen_range(0.75..1.0)),
        }
    }

    /// Furthest any of it reaches from its centre.
    fn reach(&self) -> f32 {
        self.radius
    }

    /// Signed distance from `p` to its surface, about, in metres: negative
    /// inside. Scaled by the least stretch so it never overstates.
    fn distance(&self, p: Vector3<f32>) -> f32 {
        let q = p.component_div(&self.stretch);
        let faces = self
            .faces
            .iter()
            .map(|(n, d)| n.dot(&q) - d)
            .fold(q.magnitude() - self.radius, f32::max);
        faces * self.stretch.min()
    }
}

/// How far up a face of a turf clod must face to keep its grass: the cosine
/// of its tilt from the vertical.
const SKIN_FACING: f32 = 0.82;

/// `mesh` drawn flat-shaded: each triangle its own three vertices, facing
/// the way the triangle does. Marching cubes takes its normals from the
/// field's gradient, which rounds every edge of a lump this small into a
/// pebble; a broken chunk reads by its facets. Faces turned up wear `skin`,
/// if it has one.
fn faceted(mesh: FragmentMesh, skin: Option<VoxelMaterial>) -> FragmentMesh {
    let mut vertices = Vec::with_capacity(mesh.indices.len());
    for triangle in mesh.indices.chunks_exact(3) {
        let [a, b, c] = [0, 1, 2].map(|k| mesh.vertices[triangle[k] as usize]);
        let Some(normal) = (b.pos - a.pos).cross(&(c.pos - a.pos)).try_normalize(1e-12) else {
            continue;
        };
        // The gradient's normals say which side is out.
        let normal = if normal.dot(&(a.normal + b.normal + c.normal)) < 0.0 {
            -normal
        } else {
            normal
        };
        let skinned = skin.filter(|_| normal.y > SKIN_FACING);
        for mut vertex in [a, b, c] {
            vertex.normal = normal;
            if let Some(skin) = skinned {
                let [r, g, b, a] = skin.color();
                vertex.color = Vector4::new(r, g, b, a);
                vertex.tex_coords = surface_character(skin.hardness(), skin.pile());
            }
            vertices.push(vertex);
        }
    }
    FragmentMesh {
        indices: (0..vertices.len() as u32).collect(),
        vertices,
        origin: mesh.origin,
    }
}

fn random_unit(rng: &mut impl Rng) -> Vector3<f32> {
    let z: f32 = rng.gen_range(-1.0..1.0);
    let theta = rng.gen_range(0.0..2.0 * PI);
    let r = (1.0 - z * z).sqrt();
    Vector3::new(r * theta.cos(), r * theta.sin(), z)
}

fn random_rotation(rng: &mut impl Rng) -> UnitQuaternion<f32> {
    UnitQuaternion::from_axis_angle(
        &nalgebra::Unit::new_normalize(random_unit(rng)),
        rng.gen_range(0.0..2.0 * PI),
    )
}

/// A unit vector at random across `axis`.
fn any_across(axis: Vector3<f32>, rng: &mut impl Rng) -> Vector3<f32> {
    let v = random_unit(rng);
    (v - axis * axis.dot(&v))
        .try_normalize(1e-3)
        .unwrap_or_else(|| {
            axis.cross(&Vector3::x())
                .try_normalize(1e-3)
                .unwrap_or(Vector3::z())
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain::VoxelMaterial;

    /// A crater dug in flat dirt, its top at y = 0.
    fn excavation() -> Excavation {
        let dug = |x: f32, z: f32, y: f32| Dug {
            at: Point3::new(x, y, z),
            material: VoxelMaterial::Dirt,
            depth: 1.0 + y,
        };
        let mut samples = Vec::new();
        for i in -3..=3 {
            for k in -3..=3 {
                for j in 1..=3 {
                    samples.push(dug(i as f32 * 0.25, k as f32 * 0.25, -(j as f32) * 0.25));
                }
            }
        }
        Excavation::from_samples(Point3::new(0.0, 0.1, 0.0), samples, 2.0, 0.25)
    }

    #[test]
    fn a_crater_throws_chunks_up_and_out_of_it() {
        let thrown = Ejector::default().eject(&excavation());
        assert_eq!(thrown.len(), 12);
        assert!(
            thrown
                .iter()
                .any(|c| c.mesh.vertices.iter().any(|v| v.pos.magnitude() > 0.25)),
            "no hero"
        );
        for chunk in &thrown {
            let v = chunk.flight.velocity;
            assert!(v.y > 0.0, "thrown down {v:?}");
            assert!(v.magnitude() <= Ejecta::default().max_speed + 1e-3);
            assert!(!chunk.mesh.indices.is_empty());
        }
    }

    #[test]
    fn chunks_lean_away_from_the_charge() {
        let thrown = Ejector::default().eject(&excavation());
        let outward = thrown
            .iter()
            .filter(|c| {
                let across = c.mesh.origin.coords.xz();
                across.magnitude() > 0.3 && c.flight.velocity.xz().dot(&across) > 0.0
            })
            .count();
        let off_centre = thrown
            .iter()
            .filter(|c| c.mesh.origin.coords.xz().magnitude() > 0.3)
            .count();
        assert_eq!(outward, off_centre);
    }

    #[test]
    fn a_rock_is_closed_and_within_its_reach() {
        let mut rng = StdRng::seed_from_u64(1);
        let rock = Rock::random(0.1, &mut rng);
        assert!(rock.distance(Vector3::zeros()) < 0.0);
        for _ in 0..100 {
            let far = random_unit(&mut rng) * rock.reach() * 1.01;
            assert!(rock.distance(far) > 0.0);
        }
    }
}
