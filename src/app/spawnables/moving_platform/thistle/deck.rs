//! The thistle as a platform's deck: sculpted once for each size, colliding as
//! the hull fitted to what of it is stood on, moved by its rig.

use std::sync::{Arc, LazyLock};

use nalgebra::Vector3;
use specs::{Builder, EntityBuilder};

use super::super::deck::Deck;
use super::form::{Form, Limb, SHOWN};
use super::sculpt::{self, BODY, FLORETS, HIDE, PETALS};
use crate::animation::thistle::{Petal, PetalRow, Tendril, ThistleRig};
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
    pub(super) fn rig(&self, cruise_speed: f32) -> ThistleRig {
        let (mut petals, mut tendrils) = (Vec::new(), Vec::new());
        let mut part = BODY + 1;
        for limb in self.form.limbs() {
            match &limb {
                Limb::Petal(place) => {
                    let tip = sculpt::blade(place).tip();
                    petals.push(Petal {
                        part,
                        hinge: place.hinge,
                        bearing: place.bearing,
                        length: tip.norm(),
                        rise: tip.y.atan2(tip.z),
                    });
                }
                Limb::Tendril(strand) => tendrils.push(Tendril::new(
                    part,
                    part + 1..part + limb.parts(),
                    strand.root,
                    strand.stem,
                    strand.steps(),
                    strand.fanned,
                )),
            }
            part += limb.parts();
        }
        ThistleRig::new(PetalRow::new(petals), tendrils, cruise_speed)
    }
}

/// `model` as `rig` holds it.
pub(super) fn posed(model: Arc<Model>, rig: &ThistleRig) -> PosedModel {
    let mut posed = PosedModel::at_rest(model, PoseFrame::Entity);
    rig.pose(&posed.model, &mut posed.poses);
    posed
}

impl Deck for ThistleDeck {
    fn validate(&self) -> Result<(), String> {
        self.form.validate()
    }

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

    use super::super::form::{HALF_ACROSS, HALF_THROUGH};
    use super::*;
    use crate::app::spawnables::MovingPlatformDef;
    use crate::fit::{gauge, Drawn, Shapes};
    use crate::physics::{PhysicsWorld, RigidBodyDesc};

    /// Boxes it fills, from the smallest to the largest.
    fn halves() -> impl Iterator<Item = Vector3<f32>> {
        let (least, most) = (*HALF_ACROSS.start(), *HALF_ACROSS.end());
        [0.0, 0.2, 0.4, 0.6, 0.8, 1.0]
            .into_iter()
            .map(move |along| {
                let across = least + (most - least) * along;
                Vector3::new(across, HALF_THROUGH, across)
            })
    }

    /// A size nobody has fitted is refused as the level loads: that of a
    /// platform that says none, too.
    #[test]
    fn it_fills_the_boxes_it_is_fitted_for_and_no_other() {
        for half in halves() {
            assert_eq!(ThistleDeck::new(half).validate(), Ok(()));
        }
        let (x, y, z) = MovingPlatformDef::default_half_extents();
        let oblong = Vector3::new(*HALF_ACROSS.start(), HALF_THROUGH, *HALF_ACROSS.end());
        for half in [Vector3::new(x, y, z), oblong] {
            assert!(ThistleDeck::new(half).validate().is_err(), "{half:?}");
        }
    }

    /// Its rig moves the parts it was sculpted in, to the last.
    #[test]
    fn its_limbs_are_all_the_parts_its_body_is_not() {
        let deck = ThistleDeck::new(SHOWN);
        let limbs: usize = deck.form.limbs().iter().map(Limb::parts).sum();
        let model = deck
            .sculpted()
            .model(&[MaterialId(0); sculpt::SLOTS], Vector3::zeros());
        assert_eq!(model.parts().len(), BODY + 1 + limbs);
    }

    /// Nobody stands on air or sinks into it: what is stood on is what is
    /// drawn, as near as anything that stands where it was put has to be.
    #[test]
    fn it_collides_as_what_is_drawn_of_it() {
        for half in halves() {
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
        for half in halves() {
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
