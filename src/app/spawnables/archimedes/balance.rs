//! The balance as a level places it.
//!
//! ```text
//!   lintel ──axle (`Hanging`)──▶ beam ──ball joint──▶ pan, at each end
//!     │
//!   columns, loose, on the ground
//! ```
//!
//! Nothing in it knows what is weighed. The frame is loose masonry, and what
//! hangs from it comes down with it.

use std::sync::LazyLock;

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, UnitVector3, Vector3};
use serde::Deserialize;
use specs::{Entity, World, WorldExt};

use super::quarry::{self, MATERIAL_COUNT, STONE, STONE_SLOT};
use super::scales;
use crate::app::spawnables::masonry::{sculpture, Piece, Stone};
use crate::app::spawnables::{MaterialCtx, Spawnable};
use crate::components::RigidBodyComponent;
use crate::core::error::EngineResult;
use crate::hanging::Hanging;
use crate::physics::{ConstraintKind, RigidBodyHandle};
use crate::rendering::material::MaterialId;
use crate::sculpture::{SculptCache, Sculpture};
use crate::systems::PhysicsResource;

/// The share of its speed and spin the beam, and each pan, loses a second: it
/// swings past level once or twice before it settles.
const SWING_DAMPING: f32 = 0.35;

/// A pair of scales twice as high as a door, to weigh stones in.
#[derive(Deserialize)]
pub struct BalanceDef {
    /// The middle of its frame, on the ground, which must be level under it.
    pub pos: (f32, f32, f32),
    /// Rotation about +Y, degrees. At 0 the beam lies along x.
    #[serde(default)]
    pub yaw: f32,
    /// How far over the beam starts, from -1, with its -x pan on the ground,
    /// to 1, with its +x pan there: where what a level puts in the pans will
    /// hold it.
    #[serde(default)]
    pub lean: f32,
}

/// The pieces sculpted: by their place in [`all_pieces`].
static PIECES: LazyLock<SculptCache<usize>> = LazyLock::new(SculptCache::new);

/// The frame's pieces, then the beam, then a pan.
fn all_pieces() -> Vec<Vec<Stone>> {
    let mut pieces = scales::frame();
    pieces.extend([scales::beam(), scales::pan()]);
    pieces
}

impl BalanceDef {
    /// Half the ground it covers, along x and z.
    pub fn half_footprint() -> (f32, f32) {
        scales::half_footprint()
    }

    /// Its frame of reference in the world.
    fn frame(&self) -> Isometry3<f32> {
        let (x, y, z) = self.pos;
        let turn = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), self.yaw.to_radians());
        Isometry3::from_parts(Translation3::new(x, y, z), turn)
    }

    /// Where the level beam goes as the balance starts, in its frame.
    fn tipped(&self) -> Isometry3<f32> {
        let tilt = -self.lean * scales::furthest_tilt();
        let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), tilt);
        let axle = Translation3::from(scales::axle().coords);
        axle * turn * axle.inverse()
    }

    /// Hangs the beam from the lintel and the pans from the beam.
    fn join(&self, world: &World, lintel: Entity, beam: Entity, pans: [(Entity, Point3<f32>); 2]) {
        let bodies = world.read_storage::<RigidBodyComponent>();
        let body = |entity| bodies.get(entity).expect("a piece has a body").0;
        let (lintel, turning) = (body(lintel), body(beam));
        let physics = &mut world.write_resource::<PhysicsResource>().world;
        let cheek = *physics
            .body(lintel)
            .and_then(|lintel| lintel.colliders().last())
            .expect("the lintel has cheeks");
        let frame = self.frame();
        let axis = UnitVector3::new_normalize(frame.rotation * Vector3::z());
        let axle = frame * scales::axle();
        let hanging = Hanging::on_axle(physics, turning, lintel, cheek, axle, axis)
            .expect("the lintel and the beam are there");
        for (pan, at) in pans {
            let pan = body(pan);
            let on = |handle: RigidBodyHandle| {
                let body = physics.body(handle).expect("a piece has a body");
                body.rotation().inverse() * (at - body.position())
            };
            let joint = ConstraintKind::BallJoint {
                body_a: Some(turning),
                body_b: pan,
                local_anchor_a: on(turning),
                anchor_velocity: Vector3::zeros(),
                local_anchor_b: on(pan),
                compliance: 0.0,
                max_impulse: f32::MAX,
            };
            physics.create_constraint(joint);
        }
        world
            .write_storage::<Hanging>()
            .insert(beam, hanging)
            .expect("the beam has just been made");
    }
}

impl Spawnable for BalanceDef {
    fn validate(&self) -> Result<(), String> {
        if self.lean.abs() <= 1.0 {
            Ok(())
        } else {
            Err(format!(
                "a balance leans from -1 to 1, not by {}",
                self.lean
            ))
        }
    }

    fn material_count(&self) -> usize {
        MATERIAL_COUNT
    }

    fn create_materials(&self, ctx: &mut MaterialCtx) -> EngineResult<Vec<MaterialId>> {
        quarry::materials(ctx)
    }

    fn sculpt_looks(&self) {
        for (index, stones) in all_pieces().iter().enumerate() {
            PIECES.get(index, || sculpture(stones));
        }
    }

    fn spawn(&self, world: &mut World, materials: &[MaterialId]) -> Vec<Entity> {
        let breaks = STONE.breaks(materials[STONE_SLOT.0]);
        let piece = |index: usize, stones: Vec<Stone>| {
            let sculpted = PIECES.get(index, || sculpture(&stones));
            Piece::new(&sculpted, stones, materials)
        };
        let (frame, beam_at) = (self.frame(), self.frame() * self.tipped());

        let mut entities: Vec<Entity> = Vec::new();
        for (index, stones) in scales::frame().into_iter().enumerate() {
            entities.push(piece(index, stones).spawn(world, frame, breaks));
        }
        let lintel = *entities.last().expect("the frame has a lintel");
        let index = entities.len();
        let beam = piece(index, scales::beam())
            .damped(SWING_DAMPING)
            .spawn(world, beam_at, breaks);
        let pans = [-1.0, 1.0].map(|side| {
            let hanger = beam_at * scales::hanger(side);
            let hung = Isometry3::from_parts(hanger.coords.into(), frame.rotation);
            let pan = piece(index + 1, scales::pan())
                .damped(SWING_DAMPING)
                .spawn(world, hung, breaks);
            (pan, hanger)
        });
        self.join(world, lintel, beam, pans);
        entities.push(beam);
        entities.extend(pans.map(|(pan, _)| pan));
        entities
    }
}

/// Every look this file makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    const NAMES: [&str; 5] = [
        "balance_column",
        "balance_far_column",
        "balance_lintel",
        "balance_beam",
        "balance_pan",
    ];
    let pieces = all_pieces();
    assert_eq!(pieces.len(), NAMES.len(), "a piece has no name");
    NAMES
        .into_iter()
        .zip(&pieces)
        .map(|(name, stones)| (name, sculpture(stones)))
        .collect()
}
