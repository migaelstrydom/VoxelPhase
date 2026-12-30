//! The thistle posed for tools to show: at rest, in flight, and in what it does
//! between.

use std::sync::Arc;

use nalgebra::Vector3;

use super::deck::ThistleDeck;
use super::sculpt;
use crate::animation::thistle::{Blow, Felt, ThistleRig};
use crate::components::{PoseFrame, PosedModel};
use crate::model::Model;
use crate::rendering::material::MaterialId;

/// Half the box of the one tools show, m: the decks levels are laid out for.
pub const SHOWN: Vector3<f32> = Vector3::new(1.5, 0.15, 1.5);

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
pub fn posed(model: Arc<Model>, rig: &ThistleRig) -> PosedModel {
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
