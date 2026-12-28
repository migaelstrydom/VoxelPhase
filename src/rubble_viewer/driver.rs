//! Runs a scenario: builds its terrain, sets off its blasts, audits after each.

use std::collections::HashSet;
use std::time::{Duration, Instant};

use nalgebra::{Point3, Vector3};

use super::fit::{look_depth_in, strays, Fit, Placed};
use super::scenario::{Blast, Scenario};
use crate::debug::DebugLines;
use crate::explosion::Explosion;
use crate::flinders::{Flight, FlightRules, Outcome, Surroundings};
use crate::physics::Atmosphere;
use crate::physics::{PhysicsImpulse, PhysicsWorld, RigidBodyHandle, SequentialStepper, Stepper};
use crate::rubble::{BoulderHulls, Cut, Plan, RubblePlanner};
use crate::sensing::{ProbeSet, ProbeTarget};
use crate::terrain::{Occupancy, TerrainWorld, VoxelMaterial};

/// How deep a boulder's hulls may hold air in its holes and hollows, in
/// voxels. A hull skims the air at a concave corner by a few tenths of a
/// voxel; deeper is a gap the solver would stand things on.
const GAP_DEPTH: f32 = 0.5;
/// The frame rate scree is flown and boulders stepped at, as in the game.
const FRAME_SECONDS: f32 = 1.0 / 60.0;
/// The game's physics substep and its cap per frame.
const PHYSICS_DT: f32 = 1.0 / 240.0;
const MAX_SUBSTEPS: u32 = 12;
/// How long a blast's boulders are given to come to rest. A pile of thirty
/// from the hill's shell takes 12 s (E26).
const REST_SECONDS: f32 = 20.0;
/// How far below the terrain's bounds a boulder is counted as lost.
const LOST_MARGIN: f32 = 4.0;
/// How far a boulder may be from where free flight puts it after its first
/// frame, in metres, over how far its furthest point turns in that frame. It
/// starts clear of the ground, so it touches nothing in that frame but what it
/// turns into, unless it started inside something and the solver pushed it
/// out, which moves it without adding energy.
const EJECTION_TOLERANCE: f32 = 0.005;
/// The deepest the remeshed ground may lie in a boulder's hull, or scree's look
/// in the ground, before its first frame, m. Both are made before the ground is
/// remeshed.
const MOST_IN_GROUND: f32 = 0.005;
/// Frames stepped once every boulder is at rest, to time what a pile at rest
/// costs the physics each frame.
const RESTING_FRAMES: usize = 60;

/// What a piece starts in, before its first frame.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Start {
    /// How deep the ground lies in one of them, m.
    pub in_ground: f32,
    /// Whether one overlaps another boulder's.
    pub in_another: bool,
}

/// One piece of what a blast cut loose, as the report needs it: a fragment,
/// or a part of one too intricate to be one body.
#[derive(Debug, Clone, Copy)]
pub struct FragmentRecord {
    /// Which of the blast's fragments it is, or is a part of.
    pub source: usize,
    pub samples: usize,
    pub volume: f32,
    pub centroid: Point3<f32>,
    pub material: VoxelMaterial,
    pub fate: Fate,
    /// Samples drawn paper-thin in it, and in the whole fragment it came
    /// from: cracking may not make a piece thinner than its fragment was.
    pub paper_thin: usize,
    pub paper_thin_whole: usize,
    /// For a boulder, the air samples in its holes, gaps and hollows that
    /// its hulls hold: none, or the solver stands things on empty space.
    pub air_held: usize,
    /// How well it collides as what it draws, if it is a boulder.
    pub fit: Option<Fit>,
    /// What it starts in: a boulder's hulls, or scree's look (never in
    /// another: scree flies through other pieces).
    pub starts: Start,
    /// How many pieces, joined face to face, its samples make: one, or a
    /// body moves things that only air joins.
    pub in_pieces: usize,
}

/// What became of a fragment.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Fate {
    /// Crumbled where it broke.
    Dust,
    /// Fell as scree and crumbled where it landed, `frames` later, `drop`
    /// metres below where it broke.
    Landed { frames: usize, drop: f32 },
    /// Fell as scree and never landed: out of time, or out of the world.
    Expired { frames: usize },
    /// Became a boulder and went to sleep `frames` later, `drop` metres below
    /// where it broke. `ejected` if its first frame left it away from where
    /// free flight would have.
    Rested {
        frames: usize,
        drop: f32,
        ejected: bool,
    },
    /// Became a boulder and was still moving when time ran out.
    Restless { ejected: bool },
    /// Became a boulder and fell out of the world through open air: past the
    /// terrain's edge, or between floating islands.
    RolledOff,
    /// Became a boulder whose middle went through the terrain, whether it
    /// then fell out of the world or came to rest on something lower.
    Lost,
}

impl Fate {
    /// Whether it became a boulder.
    pub fn is_boulder(&self) -> bool {
        matches!(
            self,
            Fate::Rested { .. } | Fate::Restless { .. } | Fate::RolledOff | Fate::Lost
        )
    }
}

/// Where scree on `flight` comes down, against `terrain` in the game's air.
fn fly(mut flight: Flight, terrain: &TerrainWorld) -> Fate {
    let rules = FlightRules::default();
    let no_bodies = ProbeSet::new([]);
    let around = Surroundings {
        ground: terrain,
        bodies: &no_bodies,
        air_density: Atmosphere::AIR.density,
        floor_y: Some(terrain.bounds().min.y - rules.floor_margin),
    };
    let start = flight.position;
    for frames in 1.. {
        match flight.step(FRAME_SECONDS, &rules, &around) {
            Outcome::Flying => {}
            Outcome::Struck(landing) => {
                return Fate::Landed {
                    frames,
                    drop: start.y - landing.point.y,
                };
            }
            Outcome::Expired => return Fate::Expired { frames },
        }
    }
    unreachable!("a flight ends within its lifetime")
}

/// A boulder being followed.
struct Followed {
    /// Index of its fragment in the blast.
    index: usize,
    body: RigidBodyHandle,
    start: Point3<f32>,
    /// The velocity it has once the blast's shove is added to its own.
    thrown: Vector3<f32>,
    /// How fast its furthest point turns about its middle, m/s.
    edge_speed: f32,
}

impl Followed {
    /// Where free flight puts it after `substeps` steps of `dt`, integrated
    /// as the solver does: velocity first, then position.
    fn flown(&self, substeps: u32, dt: f32, gravity: Vector3<f32>) -> Point3<f32> {
        let n = substeps as f32;
        self.start + self.thrown * (n * dt) + gravity * (dt * dt * n * (n + 1.0) / 2.0)
    }
}

/// Step one blast's boulders on `terrain` until they all sleep, fall out of
/// the world or run out of time, the blast's `shove` thrown on the first
/// frame as the game throws it. Also returns what a frame cost once they all
/// slept, if they did.
fn settle(
    world: &mut PhysicsWorld,
    followed: &[Followed],
    shove: PhysicsImpulse,
    terrain: &TerrainWorld,
) -> (Vec<(usize, Fate)>, Option<Duration>) {
    let mut stepper = SequentialStepper::new(PHYSICS_DT, MAX_SUBSTEPS);
    let mut lines = DebugLines::default();
    let floor_y = terrain.bounds().min.y - LOST_MARGIN;
    let mut ejected = vec![false; followed.len()];
    let mut last: Vec<Point3<f32>> = followed.iter().map(|f| f.start).collect();
    let mut tunnelled = vec![false; followed.len()];
    let mut fates: Vec<Option<Fate>> = vec![None; followed.len()];
    let frames = (REST_SECONDS / FRAME_SECONDS) as usize;
    for frame in 1..=frames {
        let shoves = if frame == 1 { vec![shove] } else { Vec::new() };
        let substeps = stepper
            .step(world, FRAME_SECONDS, terrain, &shoves, &[], &mut lines)
            .substeps;
        let gravity = world.config().gravity;
        lines.clear();
        for (k, f) in followed.iter().enumerate() {
            if fates[k].is_some() {
                continue;
            }
            let Some(body) = world.body(f.body) else {
                fates[k] = Some(Fate::Lost);
                continue;
            };
            let at = body.position();
            if frame == 1
                && (at - f.flown(substeps, PHYSICS_DT, gravity)).norm()
                    > EJECTION_TOLERANCE + f.edge_speed * FRAME_SECONDS
            {
                ejected[k] = true;
            }
            tunnelled[k] |= goes_through(terrain, last[k], at);
            last[k] = at;
            let end = if at.y < floor_y {
                world.remove_body(f.body);
                Fate::RolledOff
            } else if world.is_sleeping(f.body) {
                Fate::Rested {
                    frames: frame,
                    drop: f.start.y - at.y,
                    ejected: ejected[k],
                }
            } else {
                continue;
            };
            fates[k] = Some(if tunnelled[k] { Fate::Lost } else { end });
        }
        if fates.iter().all(Option::is_some) {
            break;
        }
    }
    let resting = (!followed.is_empty() && fates.iter().all(Option::is_some)).then(|| {
        let started = Instant::now();
        for _ in 0..RESTING_FRAMES {
            stepper.step(world, FRAME_SECONDS, terrain, &[], &[], &mut lines);
            lines.clear();
        }
        started.elapsed() / RESTING_FRAMES as u32
    });
    let fates = followed
        .iter()
        .zip(fates)
        .zip(ejected)
        .map(|((f, fate), ejected)| (f.index, fate.unwrap_or(Fate::Restless { ejected })))
        .collect();
    (fates, resting)
}

/// Whether the straight way from `from` to `to` meets the surface of `terrain`.
fn goes_through(terrain: &TerrainWorld, from: Point3<f32>, to: Point3<f32>) -> bool {
    let way = to - from;
    way.try_normalize(f32::EPSILON)
        .and_then(|direction| terrain.raycast(from, direction, way.norm()))
        .is_some()
}

/// What becomes of everything `cut` holds, played out against `terrain`:
/// one record a piece.
/// Also returns how long planning took, and what a frame of its boulders at
/// rest cost.
fn play(
    cut: Cut,
    planner: &mut RubblePlanner,
    terrain: &TerrainWorld,
) -> (Vec<FragmentRecord>, Duration, Option<Duration>) {
    let shove = cut.shove;
    let thin_whole: Vec<usize> = cut
        .fragments
        .iter()
        .map(|f| f.paper_thin_samples())
        .collect();
    let mut world = PhysicsWorld::default();
    let mut followed = Vec::new();
    let mut standing: Vec<(usize, Placed)> = Vec::new();
    let started = Instant::now();
    let pieces = planner.plan(cut);
    let planning = started.elapsed();
    let mut records: Vec<FragmentRecord> = pieces
        .into_iter()
        .enumerate()
        .map(|(index, piece)| {
            let fragment = &piece.fragment;
            let mut air_held = 0;
            let mut fit = None;
            let mut in_pieces = 1;
            let mut in_ground = 0.0;
            let fate = match piece.plan {
                Plan::Dust { .. } => Fate::Dust,
                Plan::Scree { flight, mesh, .. } => {
                    let vertices = mesh.vertices.iter().map(|v| v.pos);
                    in_ground = look_depth_in(flight.position, vertices, terrain);
                    fly(flight, terrain)
                }
                Plan::Boulder(boulder) => {
                    let occupancy = fragment.occupancy();
                    air_held = air_held_by(&boulder.hulls, &occupancy, GAP_DEPTH);
                    in_pieces = pieces_of(&occupancy);
                    fit = Some(Fit::of(&boulder));
                    standing.push((index, Placed::of(&boulder)));
                    let mass = boulder.mass;
                    let edge_speed = boulder.spin.norm() * boulder.mesh.reach();
                    let placed = boulder.place(&mut world);
                    let thrown = world
                        .impulse_on(placed.body, &shove)
                        .map_or(Vector3::zeros(), |j| j / mass)
                        + world
                            .body(placed.body)
                            .map_or(Vector3::zeros(), |body| body.linear_velocity());
                    followed.push(Followed {
                        index,
                        body: placed.body,
                        start: placed.centre,
                        thrown,
                        edge_speed,
                    });
                    Fate::Lost
                }
            };
            FragmentRecord {
                source: piece.source,
                samples: fragment.sample_count(),
                volume: fragment.volume(),
                centroid: fragment.world_centroid(),
                material: fragment.material(),
                fate,
                paper_thin: fragment.paper_thin_samples(),
                paper_thin_whole: thin_whole[piece.source],
                air_held,
                fit,
                starts: Start {
                    in_ground,
                    in_another: false,
                },
                in_pieces,
            }
        })
        .collect();
    for (k, (index, placed)) in standing.iter().enumerate() {
        records[*index].starts = Start {
            in_ground: placed.depth_in(terrain),
            in_another: standing[k + 1..]
                .iter()
                .any(|(_, other)| placed.overlaps(other)),
        };
    }
    let (fates, resting) = settle(&mut world, &followed, shove, terrain);
    for (index, fate) in fates {
        records[index].fate = fate;
    }
    (records, planning, resting)
}

/// How many of the air samples in a boulder's holes, gaps and hollows its
/// hulls hold deeper than `depth` voxels: empty space the solver treats as
/// rock (`Occupancy::enclosed`). A notch in a corner, which any hull
/// fills, is not one.
fn air_held_by(hulls: &BoulderHulls, occupancy: &Occupancy, depth: f32) -> usize {
    let depth = depth * occupancy.spacing();
    occupancy
        .enclosed()
        .into_iter()
        .filter(|s| {
            let at = occupancy.world_position(Vector3::new(s[0] as f32, s[1] as f32, s[2] as f32));
            hulls.hulls.iter().any(|piece| {
                let local = hulls
                    .rotation
                    .inverse_transform_vector(&(at - piece.centre));
                piece.hull.faces.iter().all(|face| {
                    let on = piece.hull.vertices[face.vertex_indices[0] as usize];
                    face.normal.dot(&(local - on)) < -depth
                })
            })
        })
        .count()
}

/// How many pieces, joined face to face, the samples of `occupancy` make.
fn pieces_of(occupancy: &Occupancy) -> usize {
    let [nx, ny, nz] = occupancy.dims();
    let mut seen = HashSet::new();
    let mut pieces = 0;
    for start in (0..nx).flat_map(|x| (0..ny).flat_map(move |y| (0..nz).map(move |z| [x, y, z]))) {
        if !occupancy.is_solid(start) || !seen.insert(start) {
            continue;
        }
        pieces += 1;
        let mut stack = vec![start];
        while let Some(s) = stack.pop() {
            for axis in 0..3 {
                for n in [s[axis].wrapping_sub(1), s[axis] + 1] {
                    let mut next = s;
                    next[axis] = n;
                    if n < occupancy.dims()[axis] && occupancy.is_solid(next) && seen.insert(next) {
                        stack.push(next);
                    }
                }
            }
        }
    }
    pieces
}

/// What one blast did.
#[derive(Debug, Clone)]
pub struct BlastRecord {
    pub blast: Blast,
    pub fragments: Vec<FragmentRecord>,
    /// Samples standing free anywhere in the terrain after this blast.
    pub loose: usize,
    /// Samples drawn paper-thin anywhere in the terrain after this blast.
    pub paper_thin: usize,
    /// Wall-clock cost of the blast's stages.
    pub timing: BlastTiming,
}

/// How long one blast's stages took, wall clock.
#[derive(Debug, Clone, Copy, Default)]
pub struct BlastTiming {
    /// `TerrainWorld::detonate`: carving and lifting out what was cut loose.
    pub detonate: Duration,
    /// The remesh after it.
    pub remesh: Duration,
    /// `RubblePlanner::plan`: grading, meshing and shaping every piece.
    pub plan: Duration,
    /// A physics frame once the blast's boulders are all at rest, if it made
    /// any and they came to rest.
    pub resting: Option<Duration>,
}

/// A scenario played out.
#[derive(Debug, Clone)]
pub struct Run {
    pub scenario: &'static str,
    /// Samples standing free in the terrain as authored: floating islands.
    pub loose_before: usize,
    /// Samples drawn paper-thin in the terrain as authored.
    pub paper_thin_before: usize,
    pub blasts: Vec<BlastRecord>,
    /// Open mesh edges once the terrain has remeshed after the last blast.
    pub open_edges: usize,
}

impl Run {
    /// The size in samples of every fragment cut loose, whole, before any
    /// was cut into parts.
    pub fn fragment_sizes(&self) -> Vec<usize> {
        self.blasts
            .iter()
            .flat_map(|blast| {
                let mut sizes: Vec<usize> = Vec::new();
                for piece in &blast.fragments {
                    if sizes.len() <= piece.source {
                        sizes.resize(piece.source + 1, 0);
                    }
                    sizes[piece.source] += piece.samples;
                }
                sizes
            })
            .collect()
    }

    /// Every piece cut loose, in order.
    pub fn fragments(&self) -> impl Iterator<Item = &FragmentRecord> {
        self.blasts.iter().flat_map(|b| b.fragments.iter())
    }

    /// Breaches of what every run is held to: no blast leaves more terrain
    /// standing free, or more drawn paper-thin, than there was before it; and
    /// every piece of scree starts clear of the ground and lands, and every
    /// boulder starts clear of the ground and of the others, comes to rest in
    /// the world without being thrown out of the ground, and collides as what
    /// it draws. Scree that never lands fell through the ground. Scree may
    /// land on its first frame: lying on the ground it broke from, a blast
    /// above drives it straight back in.
    pub fn violations(&self) -> Vec<String> {
        let mut found = Vec::new();
        for (index, record) in self.blasts.iter().enumerate() {
            for fragment in &record.fragments {
                let problem = match fragment.fate {
                    Fate::Expired { .. } => "scree never landed",
                    Fate::Rested { ejected: true, .. } | Fate::Restless { ejected: true } => {
                        "boulder was thrown out of the ground on its first frame"
                    }
                    Fate::Landed { .. } if fragment.starts.in_ground > MOST_IN_GROUND => {
                        "scree's look starts in the ground"
                    }
                    _ if fragment.starts.in_ground > MOST_IN_GROUND => {
                        "boulder's hulls start in the ground"
                    }
                    _ if fragment.starts.in_another => "boulder starts in another",
                    Fate::Restless { .. } => "boulder never came to rest",
                    Fate::Lost => "boulder fell through the ground",
                    _ if fragment.air_held > 0 => "boulder's hulls hold air",
                    _ if fragment.in_pieces > 1 => "boulder is pieces joined only by air",
                    _ => continue,
                };
                found.push(format!(
                    "blast {index}: {} samples at {:?}: {problem}",
                    fragment.samples, fragment.centroid
                ));
            }
            // The drawn pieces of one fragment between them draw no more of
            // it paper-thin than the whole fragment did.
            let mut thin: Vec<(usize, usize)> = Vec::new();
            for piece in record.fragments.iter().filter(|p| p.fate != Fate::Dust) {
                if thin.len() <= piece.source {
                    thin.resize(piece.source + 1, (0, 0));
                }
                thin[piece.source].0 += piece.paper_thin;
                thin[piece.source].1 = piece.paper_thin_whole;
            }
            for (source, (pieces, whole)) in thin.into_iter().enumerate() {
                if pieces > whole {
                    found.push(format!(
                        "blast {index}: fragment {source} cracked into pieces drawing {pieces} \
                         samples paper-thin, up from {whole}"
                    ));
                }
            }
        }
        let fits: Vec<Fit> = self.fragments().filter_map(|f| f.fit).collect();
        found.extend(strays(&fits));
        let (mut loose, mut thin) = (self.loose_before, self.paper_thin_before);
        for (index, record) in self.blasts.iter().enumerate() {
            if record.loose > loose {
                found.push(format!(
                    "blast {index} at {:?} left {} samples standing free, up from {loose}",
                    record.blast.centre, record.loose
                ));
            }
            if record.paper_thin > thin {
                found.push(format!(
                    "blast {index} at {:?} left {} samples paper-thin, up from {thin}",
                    record.blast.centre, record.paper_thin
                ));
            }
            (loose, thin) = (record.loose, record.paper_thin);
        }
        if self.open_edges > 0 {
            found.push(format!(
                "{} open mesh edges after the last blast",
                self.open_edges
            ));
        }
        found
    }
}

/// Play `scenario` and record what each blast did.
pub fn run(scenario: &Scenario) -> Result<Run, String> {
    let mut terrain = scenario.terrain()?;
    terrain.update();
    let loose_before = terrain.loose_samples();
    let paper_thin_before = terrain.paper_thin_samples();

    let mut planner = RubblePlanner::default();
    let blasts = scenario
        .blasts
        .iter()
        .map(|&blast| {
            let started = Instant::now();
            let blasted = terrain.detonate(blast.centre, &blast.charge);
            let cut = Cut {
                shove: Explosion::new(blast.centre).physics_impulse(),
                fragments: blasted.fragments,
                excavation: blasted.excavation,
            };
            let detonate = started.elapsed();
            // Rubble falls on the terrain as remeshed after the blast.
            let started = Instant::now();
            terrain.update();
            let remesh = started.elapsed();
            let (fragments, plan, resting) = play(cut, &mut planner, &terrain);
            BlastRecord {
                blast,
                fragments,
                loose: terrain.loose_samples(),
                paper_thin: terrain.paper_thin_samples(),
                timing: BlastTiming {
                    detonate,
                    remesh,
                    plan,
                    resting,
                },
            }
        })
        .collect();
    terrain.update();

    Ok(Run {
        scenario: scenario.name,
        loose_before,
        paper_thin_before,
        blasts,
        open_edges: terrain.open_edge_count(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::level::loader::parse_level;
    use crate::level_check::build_terrain;
    use crate::physics::{ColliderDesc, RigidBodyDesc};

    /// One island over a void, from x = -4 to 0, its top at y = 0.
    const ISLAND: &str = r#"
Level(
    name: "island",
    segments: [(
        name: "main",
        terrain: Terrain(
            voxel_size: 0.5,
            bounds: (min: (-8.0, -8.0, -8.0), max: (8.0, 8.0, 8.0)),
            base_height: -20.0,
            features: [],
            volumes: [
                Platform(center: (-2.0, 0.0, 0.0), half_extents: (2.0, 4.0), thickness: 2.0, material: Dirt),
            ],
        ),
    )],
    placements: [Root(segment: "main")],
    player_spawn: (-2.0, 1.0, 0.0),
)
"#;

    /// The top of the ledge under the island and beside it.
    const LEDGE: f32 = -6.0;

    /// What becomes of a ball let go at `start`, moving at `velocity`, which
    /// goes through the ground if it `tunnels`. A ledge reaches under both ways
    /// down if there `is_ledge`.
    fn fate(start: Point3<f32>, velocity: Vector3<f32>, tunnels: bool, is_ledge: bool) -> Fate {
        let level = parse_level(ISLAND).expect("the level parses");
        let mut terrain = build_terrain(&level);
        terrain.update();
        let mut world = PhysicsWorld::default();
        let body = world.create_body(RigidBodyDesc {
            ignores_static: tunnels,
            ..RigidBodyDesc::dynamic()
                .position(start)
                .linear_velocity(velocity)
        });
        world.attach_collider(body, ColliderDesc::sphere(0.3));
        if is_ledge {
            let under = Point3::new(0.0, LEDGE - 0.5, 0.0);
            let ledge = world.create_body(RigidBodyDesc::static_body().position(under));
            world.attach_collider(ledge, ColliderDesc::box_shape(Vector3::new(9.0, 0.5, 9.0)));
        }
        let followed = Followed {
            index: 0,
            body,
            start,
            thrown: velocity,
            edge_speed: 0.0,
        };
        let still = PhysicsImpulse::radial(start, 1.0, 0.0);
        settle(&mut world, &[followed], still, &terrain).0[0].1
    }

    /// Both leave the world far from the island, so where they do says
    /// nothing: only one of them went through it.
    #[test]
    fn a_boulder_is_lost_only_if_it_went_through_the_ground() {
        let outward = Vector3::new(2.0, 0.0, 0.0);
        let over_the_edge = Point3::new(-1.2, 0.5, 0.1);
        let beside_it = Point3::new(1.0, 1.0, 0.1);
        assert_eq!(fate(over_the_edge, outward, true, false), Fate::Lost);
        assert_eq!(fate(beside_it, outward, false, false), Fate::RolledOff);
        // Nor does it matter where it ends: a ledge may stop either.
        let down = Vector3::new(0.0, -1.0, 0.0);
        assert_eq!(fate(over_the_edge, down, true, true), Fate::Lost);
        let beside = fate(beside_it, down, false, true);
        assert!(
            matches!(beside, Fate::Rested { drop, .. } if drop > 5.0),
            "{beside:?}"
        );
    }
}
