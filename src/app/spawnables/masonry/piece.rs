//! A loose piece of masonry: one body of one or more stones.
//!
//! ```text
//!   Stone ── a convex solid (collides) + what dresses it (drawn)
//!     │
//!   Piece ── [ first stone ][ stone ][ stone ] ...
//!                        └──bond────┴──bond───┘      (`Hold`)
//!        │ spawn
//!        ▼
//!   a body, a collider and a look a stone; a stone that cracks does when
//!   the piece lands hard, one that stands on another comes off whole when
//!   it is struck or blasted, and slabs side by side part at their joints
//! ```

use std::sync::Arc;

use nalgebra::{Isometry3, Point3, Translation3, Vector3};
use specs::{Builder, Entity, World, WorldExt};

use super::solid::Solid;
use crate::app::spawnables::stone::stone_cleaving;
use crate::cleave::{BrittleSolid, CleaveRule};
use crate::collision::convex_hull::ConvexHull;
use crate::components::{
    ModelInstance, Orientation, Position, Renderable, RigidBodyComponent, Velocity,
};
use crate::fracture::{
    split_look, Bond, BreakFace, CarvedBlock, CarvedPieces, CompoundFracture, Cuttable, FaceMesher,
    PartGraph, PartId,
};
use crate::model::{Look, PartLooks};
use crate::physics::{ColliderDesc, ColliderHandle, RigidBodyDesc};
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;
use crate::rendering::substance::{ColliderSubstance, Substance};
use crate::sculpture::{Part, Sculpted, Sculpture, Slot};
use crate::shape::{Shape, SurfaceUvs};
use crate::systems::PhysicsResource;

/// How far across a stone one repeat of its texture reaches, m, on its
/// dressed faces and its breaks alike.
pub const TEXTURE_SPAN: f32 = 2.0;
/// A stone's texture laid by the metre.
pub const BY_THE_METRE: SurfaceUvs = SurfaceUvs::PerMetre(1.0 / TEXTURE_SPAN);

/// Blast loading that knocks a stone off the one it is bonded to, N·s/m²: a
/// grenade's within about 2 m of the stone's middle.
const BOND_BLAST: f32 = 1350.0;
/// How far along a bond a knock on the stone it holds is felt, m.
const BOND_REACH: f32 = 1.0;

/// The share of its speed and of its spin a loose piece loses a second.
const DAMPING: (f32, f32) = (0.01, 0.005);

/// What a stone is cut from, and how it is drawn.
#[derive(Clone, Copy)]
pub struct Rock {
    /// What it is made of.
    pub substance: Substance,
    /// The slot its dressed faces are drawn in.
    pub slot: Slot,
    /// Its colour where it has just broken, as a tint on its texture.
    pub fresh: Colour,
}

impl Rock {
    /// How it shows where it breaks, drawn in `material`: laid flat on the
    /// break.
    pub fn breaks(&self, material: MaterialId) -> BreakFace {
        BreakFace {
            material,
            colour: self.fresh.to_vec4(),
            texture_span: TEXTURE_SPAN,
        }
    }
}

/// Where two slabs lie side by side, in their piece's frame.
#[derive(Clone, Copy)]
pub struct Joint {
    /// The plane between them, facing the further one.
    pub normal: Vector3<f32>,
    pub offset: f32,
    /// The middle of it.
    pub middle: Vector3<f32>,
    /// How far from its middle a blow is felt in full, m.
    pub reach: f32,
}

/// What holds a stone in its piece.
#[derive(Clone, Copy)]
enum Hold {
    /// It is one part with the stone before it, and never comes off that:
    /// for a stone no one hull fits.
    Joined,
    /// It stands on the stone of this index, and is knocked off it.
    On(usize),
    /// It is the rest of the stone before it, past a joint: one look, cut
    /// there. The joint gives to the blow that would crack this stone.
    Past(Joint),
}

/// One stone of a piece, described in the piece's frame.
pub struct Stone {
    /// What it is cut from.
    rock: Rock,
    /// What it collides as, about its centroid.
    hull: Arc<ConvexHull>,
    /// Its centroid in the piece's frame.
    centre: Vector3<f32>,
    /// What is drawn of it, about its centroid.
    part: Part,
    /// The blow that cracks it in two, as a share of the one that cracks a
    /// squat block of the piece's mass. `None` for a stone that never does.
    cracks: Option<f32>,
    /// What holds it. Means nothing for a piece's first stone.
    hold: Hold,
}

impl Stone {
    /// Of `rock`, colliding as `solid`, with nothing drawn of it yet.
    pub fn new(rock: Rock, solid: &Solid) -> Self {
        let hull = solid.hull();
        let centre = hull.centroid();
        Self {
            rock,
            hull: Arc::new(hull.translated(-centre)),
            centre,
            part: Part::new(),
            cracks: None,
            hold: Hold::On(0),
        }
    }

    /// Of plain `rock`, drawn as the `solid` it collides as.
    pub fn plain(rock: Rock, solid: &Solid) -> Self {
        Self::new(rock, solid).drawn(solid, Colour::WHITE)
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
        self.hold = Hold::Joined;
        self
    }

    /// Standing on stone `index` of its piece, not on the first.
    pub fn on(mut self, index: usize) -> Self {
        self.hold = Hold::On(index);
        self
    }

    /// The rest of the stone before it, past `joint`: drawn as what lies
    /// there of that stone's look.
    pub fn past(mut self, joint: Joint) -> Self {
        self.hold = Hold::Past(joint);
        self
    }

    /// With `solid` drawn, its rock tinted `paint`.
    pub fn drawn(self, solid: &Solid, paint: Colour) -> Self {
        let slot = self.rock.slot;
        self.dressed(
            solid.shape(BY_THE_METRE, paint),
            Isometry3::identity(),
            slot,
        )
    }

    /// With `shape` drawn at `at` in the piece's frame, in `slot`.
    pub fn dressed(mut self, shape: impl Shape + 'static, at: Isometry3<f32>, slot: Slot) -> Self {
        let from_centre = Translation3::from(-self.centre) * at;
        self.part = self.part.shape_at(shape, from_centre, slot);
        self
    }

    fn mass(&self) -> f32 {
        self.rock.substance.physics.density * self.hull.compute_volume()
    }

    fn collider(&self) -> ColliderDesc {
        ColliderDesc::convex_hull(self.hull.clone()).of(&self.rock.substance)
    }
}

/// The sculpture of a piece of `stones`: a part a stone, slabs side by side
/// being one.
pub fn sculpture(stones: &[Stone]) -> Sculpture {
    stones
        .iter()
        .filter(|stone| !matches!(stone.hold, Hold::Past(_)))
        .fold(Sculpture::new(), |all, stone| all.part(stone.part.clone()))
}

/// A look a stone, of the `sculpted` looks of `stones`: each that several
/// slabs share cut at the joints between them.
fn parted_looks(stones: &[Stone], sculpted: Vec<Look>, materials: &[MaterialId]) -> Vec<Look> {
    let mut sculpted = sculpted.into_iter();
    let mut looks: Vec<Look> = Vec::with_capacity(stones.len());
    for (index, stone) in stones.iter().enumerate() {
        let look = if let Hold::Past(joint) = stone.hold {
            let before = stones[index - 1].centre;
            let breaks = stone.rock.breaks(materials[stone.rock.slot.0]);
            let whole = looks.pop().expect("a stone lies before a joint");
            let offset = joint.offset - joint.normal.dot(&before);
            let (near, far) = split_look(&whole, joint.normal, offset, &breaks);
            looks.push(near);
            far.moved(before - stone.centre)
        } else {
            sculpted.next().expect("a stone has a part sculpted")
        };
        looks.push(look);
    }
    looks
}

/// A loose piece of masonry.
pub struct Piece {
    /// Its stones, each after the first held by one before it.
    stones: Vec<Stone>,
    /// How each looks.
    looks: Vec<Arc<Look>>,
    /// Its centre of mass, in the frame its stones were described in.
    centre: Vector3<f32>,
    /// The share of its speed and of its spin it loses a second.
    damping: (f32, f32),
}

impl Piece {
    /// Of `stones`, drawn as `sculpted`, their [`sculpture`], in
    /// `materials`.
    pub fn new(sculpted: &Sculpted, stones: Vec<Stone>, materials: &[MaterialId]) -> Self {
        let looks = parted_looks(&stones, sculpted.looks(materials), materials);
        let mass: f32 = stones.iter().map(Stone::mass).sum();
        let moment: Vector3<f32> = stones.iter().map(|s| s.centre * s.mass()).sum();
        Self {
            looks: looks.into_iter().map(Arc::new).collect(),
            centre: moment / mass,
            stones,
            damping: DAMPING,
        }
    }

    /// One that loses `share` of its speed and spin a second: for a piece
    /// that swings.
    pub fn damped(mut self, share: f32) -> Self {
        self.damping = (share, share);
        self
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
        let substance = self.stones[0].rock.substance;
        let halves = CarvedPieces::new(blocks, breaks, move |hull| {
            ColliderDesc::convex_hull(hull).of(&substance)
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

    /// Its parts, of these `colliders`, one a stone, and the bonds between
    /// them.
    fn graph(&self, colliders: &[ColliderHandle]) -> PartGraph {
        let mut graph = PartGraph::default();
        // The part each stone is of.
        let mut parts: Vec<PartId> = Vec::new();
        while parts.len() < self.stones.len() {
            let start = parts.len();
            let joined = self.stones[start + 1..]
                .iter()
                .take_while(|stone| matches!(stone.hold, Hold::Joined))
                .count();
            let end = start + 1 + joined;
            let part = graph.add_part(colliders[start..end].iter().copied());
            parts.resize(end, part);
            if start == 0 {
                continue;
            }
            let mass = self.stones[start..end].iter().map(Stone::mass).sum();
            let cracks = stone_cleaving(mass).threshold;
            let (a, anchor, reach, threshold) = match self.stones[start].hold {
                Hold::On(stone) => (parts[stone], self.offset(start), BOND_REACH, BOND_BLAST),
                Hold::Past(joint) => (
                    parts[start - 1],
                    joint.middle - self.centre,
                    joint.reach,
                    cracks,
                ),
                Hold::Joined => unreachable!("a joined stone never starts a part"),
            };
            graph.bond(Bond {
                a,
                b: part,
                anchor: anchor.into(),
                reach,
                threshold,
                toughness: Some(cracks),
            });
        }
        graph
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
                .linear_damping(self.damping.0)
                .angular_damping(self.damping.1),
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
            .expect("a piece of masonry has something to draw");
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

        let entity = entity.with(CompoundFracture::new(self.graph(&colliders)));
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
