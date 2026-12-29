//! The thistle as a platform's deck: sculpted once for each size, colliding as
//! the hull fitted to what of it is stood on, moved by its rig.

use std::sync::{Arc, LazyLock};

use nalgebra::Vector3;
use specs::{Builder, EntityBuilder};

use super::super::deck::Deck;
use super::form::Form;
use super::sculpt::{self, BODY, FLORETS, HIDE, PETALS};
use crate::animation::thistle::{Blow, Felt, Petal, PetalRow, Tendril, ThistleRig};
use crate::app::spawnables::shared::finish::ColliderSurface;
use crate::app::spawnables::MaterialCtx;
use crate::collision::{ConvexShape, Triangle};
use crate::components::{PoseFrame, PosedModel};
use crate::core::error::EngineResult;
use crate::fit::{mesh_triangles, HullFitter, HullLimits, Tolerance, Wrapped};
use crate::model::Model;
use crate::physics::{BulkShape, ColliderDesc, Volume};
use crate::rendering::material::MaterialId;
use crate::rendering::physical_finish::PhysicalSurface;
use crate::sculpture::{millimetres, MadeOnce, SculptCache, Sculpted, Sculpture};

/// The name its materials are shared under in a level.
const MATERIALS: &str = "thistle";

/// What its collider is bounded by: one hull, so that no foot, wheel or crate
/// catches where two meet, of corners enough to follow its rim.
const HULL_LIMITS: HullLimits = HullLimits {
    hulls: 1,
    corners: 100,
};

/// Half the box of the one tools show, m: the decks levels are laid out for.
const SHOWN: Vector3<f32> = Vector3::new(1.5, 0.15, 1.5);

/// A deck that is a flying thistle, filling the box `half` extents bound.
pub struct ThistleDeck {
    form: Form,
}

impl ThistleDeck {
    pub fn new(half: Vector3<f32>) -> Self {
        Self {
            form: Form { half },
        }
    }

    /// Its size, to the millimetre: what its look and its hull are kept by.
    fn key(&self) -> [i32; 3] {
        self.form.half.map(millimetres).into()
    }

    /// Its look, sculpted once a run for each size.
    pub(super) fn sculpted(&self) -> Arc<Sculpted> {
        static SCULPTED: LazyLock<SculptCache<[i32; 3]>> = LazyLock::new(SculptCache::new);
        SCULPTED.get(self.key(), || sculpt::sculpture(self.form))
    }

    /// What of its look is stood on and struck: its floor, the petals that lie
    /// on its rim and its hide. The petals that move, the tendrils and the
    /// thorns touch nothing.
    fn solid(&self) -> Vec<Triangle> {
        let sculpted = self.sculpted();
        let mut triangles = Vec::new();
        for slot in [FLORETS, PETALS, HIDE] {
            mesh_triangles(&sculpted.rest_mesh(BODY, slot), &mut triangles);
        }
        triangles
    }

    /// The hull it collides as, wrapped round that once a run for each size.
    fn hull(&self) -> Arc<Wrapped> {
        static HULLS: LazyLock<MadeOnce<[i32; 3], Wrapped>> = LazyLock::new(MadeOnce::new);
        HULLS.get_or_make(self.key(), || {
            HullFitter::new(HULL_LIMITS)
                .wrap_triangles(self.solid(), Tolerance::STANDING)
                .expect("a thistle's look encloses room")
        })
    }

    /// Its rig, sweeping its petals furthest at `cruise_speed` m/s.
    fn rig(&self, cruise_speed: f32) -> ThistleRig {
        let mut part = BODY + 1;
        let mut next = |count: usize| {
            let first = part;
            part += count;
            first
        };
        let petals = self
            .form
            .petals()
            .iter()
            .map(|place| {
                let tip = sculpt::blade(place).tip();
                Petal {
                    part: next(1),
                    hinge: place.hinge,
                    bearing: place.bearing,
                    length: tip.norm(),
                    rise: tip.y.atan2(tip.z),
                }
            })
            .collect();
        let tendrils = self
            .form
            .strands()
            .iter()
            .map(|strand| {
                let stem = next(1);
                let first = next(strand.beads.len());
                Tendril::new(
                    stem,
                    first..first + strand.beads.len(),
                    strand.root,
                    strand.stem,
                    strand.steps(),
                    strand.fanned,
                )
            })
            .collect();
        ThistleRig::new(PetalRow::new(petals), tendrils, cruise_speed)
    }
}

/// A thistle 3 m across in each of the states tools show it in, named, drawn
/// in its slots ([`sculpt::materials`]).
pub fn states() -> Vec<(&'static str, PosedModel)> {
    const CRUISE: f32 = 3.0;
    let deck = ThistleDeck::new(SHOWN);
    let slots: Vec<MaterialId> = (0..sculpt::SLOTS as u32).map(MaterialId).collect();
    let model = Arc::new(deck.sculpted().model(&slots, Vector3::zeros()));
    let ahead = Vector3::z() * CRUISE;
    let landed = Blow {
        at: Vector3::new(0.6, SHOWN.y, 0.6),
        speed: 5.0,
    };
    // What each is felt to do, for how long, s.
    let lives = [
        ("open", vec![(Vector3::zeros(), 3.0)], None),
        ("flying", vec![(ahead, 3.0)], None),
        ("turned_back", vec![(ahead, 3.0), (-ahead, 0.45)], None),
        ("climbing", vec![(Vector3::y() * CRUISE, 3.0)], None),
        ("landed_on", vec![(Vector3::zeros(), 3.0)], Some(landed)),
    ];
    lives
        .into_iter()
        .map(|(name, life, blow)| {
            let mut rig = deck.rig(CRUISE);
            for (velocity, seconds) in life {
                live(&mut rig, seconds, velocity, None);
            }
            if blow.is_some() {
                live(&mut rig, 0.05, Vector3::zeros(), blow);
            }
            (name, posed(model.clone(), &rig))
        })
        .collect()
}

/// `model` as `rig` holds it.
fn posed(model: Arc<Model>, rig: &ThistleRig) -> PosedModel {
    let mut posed = PosedModel::at_rest(model, PoseFrame::Entity);
    rig.pose(&posed.model, &mut posed.poses);
    posed
}

/// `rig` carried `seconds` on, moving at `velocity`, struck by `blow` first.
fn live(rig: &mut ThistleRig, seconds: f32, velocity: Vector3<f32>, blow: Option<Blow>) {
    const DT: f32 = 1.0 / 60.0;
    let mut felt = Felt {
        velocity,
        blows: blow.into_iter().collect(),
        ..Felt::default()
    };
    for _ in 0..(seconds / DT) as usize {
        rig.advance(DT, &felt);
        felt.blows.clear();
    }
}

impl Deck for ThistleDeck {
    fn material_count(&self) -> usize {
        sculpt::SLOTS
    }

    fn create_materials(
        &self,
        _: PhysicalSurface,
        ctx: &mut MaterialCtx,
    ) -> EngineResult<Vec<MaterialId>> {
        ctx.try_palette(MATERIALS, sculpt::materials)
    }

    fn sculpt_look(&self) {
        self.hull();
    }

    /// The wrapped hull, weighing, blown about and wetted as the box it fills,
    /// so that a route plays the same whichever deck runs it.
    fn colliders(&self, surface: PhysicalSurface) -> Vec<ColliderDesc> {
        let hull = self.hull();
        let boxed = Volume {
            shape: ConvexShape::Box {
                half_extents: self.form.half,
            },
            offset: hull.frame.inverse(),
        };
        vec![hull
            .collider()
            .with_physical_surface(surface)
            .bulk(BulkShape::solid(boxed, surface.density))]
    }

    fn dress<'w>(
        &self,
        body: EntityBuilder<'w>,
        materials: &[MaterialId],
        cruise_speed: f32,
    ) -> EntityBuilder<'w> {
        let model = Arc::new(self.sculpted().model(materials, Vector3::zeros()));
        let rig = self.rig(cruise_speed);
        body.with(posed(model, &rig)).with(rig)
    }
}

/// Every look this folder makes, as sculptures: for the sculpture catalogue's
/// tests and bench sheet (`app::sculptures`).
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    let form = Form { half: SHOWN };
    vec![("moving_platform_thistle", sculpt::sculpture(form))]
}

#[cfg(test)]
mod tests {
    use nalgebra::Isometry3;

    use super::*;
    use crate::fit::{gauge, Drawn, Shapes};
    use crate::physics::{PhysicsWorld, RigidBodyDesc};

    /// The decks levels have: one 3 m square, and a lift's.
    const HALVES: [Vector3<f32>; 2] = [SHOWN, Vector3::new(1.2, 0.15, 1.2)];

    /// Nobody stands on air or sinks into it: what is stood on is what is
    /// drawn, as near as anything that stands where it was put has to be.
    #[test]
    fn it_collides_as_what_is_drawn_of_it() {
        for half in HALVES {
            let deck = ThistleDeck::new(half);
            let drawn = Drawn::new(deck.solid());
            let hull = ConvexShape::Hull {
                hull: Arc::new(deck.hull().in_place()),
            };
            let collided = Shapes::new([(Isometry3::identity(), hull)]);
            let fit = gauge(&drawn, &collided, Tolerance::STANDING.spacing());
            assert!(Tolerance::STANDING.holds(&fit), "{half:?}: {fit:?}");
        }
    }

    /// Stood on at the height of the box it fills, right out to the middle of
    /// each of its sides, and across most of it.
    #[test]
    fn it_is_boarded_where_the_box_is() {
        for half in HALVES {
            let hull = ThistleDeck::new(half).hull().in_place();
            let reach = |way: Vector3<f32>| {
                let reached = hull.vertices.iter().map(|corner| corner.dot(&way));
                reached.fold(0.0, f32::max)
            };
            for way in [Vector3::x(), -Vector3::x(), Vector3::z(), -Vector3::z()] {
                let short = half.dot(&way.abs()) - reach(way);
                assert!((-0.02..0.05).contains(&short), "{short} m short of {way:?}");
            }
            let low = half.y - reach(Vector3::y());
            assert!((-0.002..0.01).contains(&low), "{low} m low");
            let share = hull.projected_area(Vector3::y()) / (4.0 * half.x * half.z);
            println!("{half:?}: {share} of the box's top");
            assert!(share > 0.87, "{share} of the box's top");
        }
    }

    /// As heavy as the box, balanced on its middle, and as hard to turn.
    #[test]
    fn it_weighs_what_the_box_does() {
        let surface = PhysicalSurface::new(0.1, 0.8, 300.0);
        let measured = |colliders: Vec<ColliderDesc>| {
            let mut world = PhysicsWorld::default();
            let handle = world.create_body(RigidBodyDesc::dynamic());
            for collider in colliders {
                world.attach_collider(handle, collider);
            }
            let body = world.body(handle).unwrap();
            (body.mass(), body.world_inv_inertia())
        };
        let boxed = ColliderDesc::box_shape(SHOWN).with_physical_surface(surface);
        let (mass, inertia) = measured(vec![boxed]);
        let (own_mass, own_inertia) = measured(ThistleDeck::new(SHOWN).colliders(surface));
        assert!(
            (own_mass - mass).abs() < 1e-3 * mass,
            "{own_mass} for {mass}"
        );
        assert!((own_inertia - inertia).norm() < 1e-3 * inertia.norm());
    }
}
