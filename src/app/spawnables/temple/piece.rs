//! A loose piece of the temple's marble: one body of one or more stones.
//!
//! ```text
//!   Stone ── a convex solid (collides) + what dresses it (drawn)
//!     │
//!   MarblePiece ── [ first stone ][ stone ][ stone ] ...
//!                        └──bond────┴──bond───┘
//!        │ spawn
//!        ▼
//!   a body, a collider and a look a stone; a stone that cracks does when
//!   the piece lands hard, and one bonded to the first comes off whole when
//!   it is struck or blasted
//! ```

use std::sync::{Arc, LazyLock};

use nalgebra::{Isometry3, Point3, Translation3, Vector3};
use specs::{Builder, Entity, World, WorldExt};

use super::def::{MARBLE, MARBLE_SLOT};
use super::solid::Solid;
use crate::app::spawnables::stone::stone_cleaving;
use crate::cleave::{BrittleSolid, CleaveRule};
use crate::collision::convex_hull::ConvexHull;
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::fracture::{
    Bond, BreakFace, CarvedBlock, CarvedPieces, CompoundFracture, Cuttable, FaceMesher, PartGraph,
};
use crate::model::{Look, PartLooks};
use crate::physics::{ColliderDesc, RigidBodyDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::rendering::substance::ColliderSubstance;
use crate::sculpture::{Part, SculptCache, Sculpture, Slot};
use crate::shape::{Shape, SurfaceUvs};
use crate::systems::PhysicsResource;

/// How far across the marble one repeat of its texture reaches, m, on its
/// dressed faces and its breaks alike.
pub(super) const TEXTURE_SPAN: f32 = 2.0;
/// The marble's texture laid by the metre.
pub(super) const BY_THE_METRE: SurfaceUvs = SurfaceUvs::PerMetre(1.0 / TEXTURE_SPAN);

/// Blast loading that knocks a stone off the one it is bonded to, N·s/m²: a
/// grenade's within about 2 m of the stone's middle.
const BOND_BLAST: f32 = 1350.0;
/// How far along a bond a knock on the stone it holds is felt, m.
const BOND_REACH: f32 = 1.0;

/// The kinds of piece there are.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(super) enum Kind {
    Column,
    /// A beam across an end, and one along a side.
    EndBeam,
    SideBeam,
    /// The gable with the five solids, and the one with Euclid's figure.
    SolidsGable,
    FigureGable,
    /// A length of the ceiling.
    Ceiling,
    /// The roof's panels, east (+x) and west of the ridge.
    EastRoof,
    WestRoof,
}

/// What a piece's sculpture is kept by: its kind, and what shapes it.
pub(super) type Key = (Kind, Vec<i32>);

/// The temple's pieces sculpted: temples of one size share them.
static PIECES: LazyLock<SculptCache<Key>> = LazyLock::new(SculptCache::new);

/// One stone of a piece, described in the piece's frame.
pub(super) struct Stone {
    /// What it collides as, about its centroid.
    hull: Arc<ConvexHull>,
    /// Its centroid in the piece's frame.
    centre: Vector3<f32>,
    /// What is drawn of it, about its centroid.
    part: Part,
    /// The blow that cracks it in two, as a share of the one that cracks a
    /// squat block of the piece's mass. `None` for a stone that never does.
    cracks: Option<f32>,
    /// Whether it is one part with the stone before it, and never comes off
    /// that: for a stone no one hull fits.
    joined: bool,
}

impl Stone {
    /// Colliding as `solid`, with nothing drawn of it yet.
    pub fn new(solid: &Solid) -> Self {
        let hull = solid.hull();
        let centre = hull.centroid();
        Self {
            hull: Arc::new(hull.translated(-centre)),
            centre,
            part: Part::new(),
            cracks: None,
            joined: false,
        }
    }

    /// Drawn as `solid` in plain marble, which it collides as.
    pub fn plain(solid: &Solid) -> Self {
        Self::new(solid).drawn(solid, Colour::WHITE)
    }

    /// One that cracks in two under a hard blow.
    pub fn cracking(self) -> Self {
        self.cracking_at(1.0)
    }

    /// One that cracks at `share` of the blow a squat block of its piece's
    /// mass takes.
    pub fn cracking_at(mut self, share: f32) -> Self {
        self.cracks = Some(share);
        self
    }

    /// One part with the stone before it in its piece.
    pub fn joined(mut self) -> Self {
        self.joined = true;
        self
    }

    /// With `solid` drawn, its marble tinted `paint`.
    pub fn drawn(self, solid: &Solid, paint: Colour) -> Self {
        self.dressed(
            solid.shape(BY_THE_METRE, paint),
            Isometry3::identity(),
            MARBLE_SLOT,
        )
    }

    /// With `shape` drawn at `at` in the piece's frame, in `slot`.
    pub fn dressed(mut self, shape: impl Shape + 'static, at: Isometry3<f32>, slot: Slot) -> Self {
        let from_centre = Translation3::from(-self.centre) * at;
        self.part = self.part.shape_at(shape, from_centre, slot);
        self
    }

    fn mass(&self) -> f32 {
        MARBLE.physics.density * self.hull.compute_volume()
    }

    fn collider(&self) -> ColliderDesc {
        ColliderDesc::convex_hull(self.hull.clone()).of(&MARBLE)
    }
}

/// The sculpture of a piece of `stones`: a part a stone.
pub(super) fn sculpture(stones: &[Stone]) -> Sculpture {
    stones
        .iter()
        .fold(Sculpture::new(), |all, stone| all.part(stone.part.clone()))
}

/// A loose piece of the temple's marble.
pub(super) struct MarblePiece {
    /// Its stones: each after the first bonded to the first, or joined to
    /// the one before it.
    stones: Vec<Stone>,
    /// How each looks.
    looks: Vec<Arc<Look>>,
    /// Its centre of mass, in the frame its stones were described in.
    centre: Vector3<f32>,
}

impl MarblePiece {
    /// Of `stones`, drawn in `materials`, its sculpture kept by `key`.
    pub fn new(key: Key, stones: Vec<Stone>, materials: &[MaterialId]) -> Self {
        let sculpted = PIECES.get(key, || sculpture(&stones));
        let looks = sculpted.looks(materials).into_iter().map(Arc::new);
        let mass: f32 = stones.iter().map(Stone::mass).sum();
        let moment: Vector3<f32> = stones.iter().map(|s| s.centre * s.mass()).sum();
        Self {
            looks: looks.collect(),
            centre: moment / mass,
            stones,
        }
    }

    /// How its first stone looks whole, about that stone's centre.
    pub fn first_look(&self) -> Arc<Look> {
        self.looks[0].clone()
    }

    /// Where stone `index`'s centre is from the piece's centre of mass.
    fn offset(&self, index: usize) -> Vector3<f32> {
        self.stones[index].centre - self.centre
    }

    /// How its stones crack, and what makes and draws their halves, showing
    /// `breaks` where they parted. `None` for a piece none of whose stones
    /// crack.
    fn cracking(&self, breaks: BreakFace) -> Option<(CleaveRule, CarvedPieces)> {
        let blocks: Vec<CarvedBlock> = (0..self.stones.len())
            .filter(|&index| self.stones[index].cracks.is_some())
            .map(|index| CarvedBlock {
                hull: self.stones[index].hull.clone(),
                frame: Translation3::from(self.offset(index)).into(),
                look: self.looks[index].clone(),
            })
            .collect();
        if blocks.is_empty() {
            return None;
        }
        let mass: f32 = self.stones.iter().map(Stone::mass).sum();
        let weakest = self.stones.iter().filter_map(|stone| stone.cracks);
        let rule = stone_cleaving(mass * weakest.fold(1.0, f32::min));
        let halves = CarvedPieces::new(blocks, breaks, |hull| {
            ColliderDesc::convex_hull(hull).of(&MARBLE)
        });
        Some((rule, halves))
    }

    /// Its first stone's halves when a blow from `from` cracks it, each
    /// where its middle is from the stone's: for tools that show the break.
    pub fn halves(
        &self,
        from: Vector3<f32>,
        salt: u32,
        breaks: BreakFace,
    ) -> Vec<(Look, Vector3<f32>)> {
        let Some((rule, mesher)) = self.cracking(breaks) else {
            return Vec::new();
        };
        let stone = self.offset(0);
        rule.cleave(self.stones[0].collider().shape.solid(), from, salt)
            .unwrap_or_default()
            .iter()
            .map(|half| (mesher.look(&half.hull, stone + half.centre), half.centre))
            .collect()
    }

    /// Stand it with the frame its stones were described in at `at`: a body
    /// of its own, showing `breaks` where a stone cracks.
    pub fn spawn(self, world: &mut World, at: Isometry3<f32>, breaks: BreakFace) -> Entity {
        let cracking = self.cracking(breaks);
        let pos = at * Point3::from(self.centre);

        let mut physics = world.write_resource::<PhysicsResource>();
        let body = physics.world.create_body(
            RigidBodyDesc::dynamic()
                .position(pos)
                .rotation(at.rotation)
                .linear_damping(0.01)
                .angular_damping(0.005),
        );
        let colliders: Vec<_> = (0..self.stones.len())
            .map(|index| {
                let collider = self.stones[index]
                    .collider()
                    .offset_translation(self.offset(index));
                physics
                    .world
                    .attach_collider(body, collider)
                    .expect("a stone attaches to its own new body")
            })
            .collect();
        let looks = PartLooks::new(colliders.iter().copied().zip(self.looks.iter().cloned()));
        let model = looks
            .drawn(&physics.world, body)
            .expect("a piece of marble has something to draw");
        drop(physics);

        let entity = world
            .create_entity()
            .with(Position(pos.coords))
            .with(Velocity(Vector3::zeros()))
            .with(Orientation(at.rotation))
            .with(RigidBodyComponent(body))
            .with(ModelInstance::new(model))
            .with(Renderable)
            .with(looks);
        if self.stones.len() == 1 && cracking.is_none() {
            return entity.build();
        }

        let mut graph = PartGraph::default();
        let mut first = None;
        let mut next = 0;
        while next < self.stones.len() {
            let start = next;
            next += 1;
            while self.stones.get(next).is_some_and(|stone| stone.joined) {
                next += 1;
            }
            let part = graph.add_part(colliders[start..next].iter().copied());
            let Some(first) = first else {
                first = Some(part);
                continue;
            };
            let mass = self.stones[start..next].iter().map(Stone::mass).sum();
            graph.bond(Bond {
                a: first,
                b: part,
                anchor: Point3::from(self.offset(start)),
                reach: BOND_REACH,
                threshold: BOND_BLAST,
                toughness: Some(stone_cleaving(mass).threshold),
            });
        }
        let entity = entity.with(CompoundFracture::new(graph));
        let Some((rule, halves)) = cracking else {
            return entity.build();
        };
        let cuttable = (0..self.stones.len())
            .filter(|&index| self.stones[index].cracks.is_some())
            .fold(Cuttable::new(Arc::new(halves)), |cuttable, index| {
                cuttable.with(colliders[index], self.offset(index))
            });
        entity.with(BrittleSolid::new(rule, cuttable)).build()
    }
}
