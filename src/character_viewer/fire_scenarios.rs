//! The fire scenarios, in the Fire Garden (`levels/fire_garden.level.ron`):
//! a grenade thrown down beside timber, a hedge, trees and what is made of wood,
//! near enough to light them and far enough off not to break them, and then left to burn
//! until nothing is left, or water has put out what is; and its brazier, burning from the start.

use nalgebra::{Point3, Vector3};

use crate::anim_viewer::{Beat, Script};

use super::scenario::{CameraRig, Judged, Scenario};

const FIRE_GARDEN: &str = "levels/fire_garden.level.ron";
/// North, up the garden.
const NORTH: Vector3<f32> = Vector3::new(0.0, 0.0, 1.0);

/// Throw from `start` and stand `seconds`, watching `watched`.
fn burn(
    name: &'static str,
    summary: &'static str,
    start: (f32, f32),
    seconds: f32,
    watched: Point3<f32>,
    distance: f32,
) -> Scenario {
    Scenario {
        name,
        summary,
        level: FIRE_GARDEN,
        start,
        yaw: 0.0,
        script: Script::new()
            .then(Beat::stand(0.3))
            .then(Beat::stand(seconds).throwing_at(NORTH).named("throw")),
        camera: CameraRig::side()
            .with_azimuth(-155.0)
            .with_distance(distance)
            .with_elevation(14.0)
            .watching(watched),
        judged: Judged::Motion,
    }
}

pub fn catalogue() -> Vec<Scenario> {
    vec![
        burn(
            "fire_timber",
            "Fire Garden: light the stack of timber at (0, 7) from beside it",
            (4.3, -6.0),
            70.0,
            Point3::new(0.0, 1.1, 7.0),
            5.5,
        ),
        burn(
            "fire_block",
            "Fire Garden: light the lone timber at (-7, 7) from beside it",
            (-11.3, -6.0),
            60.0,
            Point3::new(-7.0, 0.9, 7.0),
            7.0,
        ),
        burn(
            "fire_row",
            "Fire Garden: light the first of the row at (7, 7), for what the fire jumps to",
            (3.0, -6.0),
            70.0,
            Point3::new(8.8, 0.9, 7.0),
            7.0,
        ),
        burn(
            "fire_hedge",
            "Fire Garden: light the hedge at (-2.4, 15) from in front of it",
            (-2.4, -2.0),
            25.0,
            Point3::new(-2.4, 0.8, 15.0),
            6.0,
        ),
        burn(
            "fire_trees",
            "Fire Garden: light the trees at z = 24 from in front of them",
            (-3.0, 9.0),
            60.0,
            Point3::new(-2.5, 2.2, 24.0),
            11.0,
        ),
        burn(
            "fire_bridge",
            "Fire Garden: light the bridge at (-8, 40) from beside it",
            (-12.6, 27.0),
            60.0,
            Point3::new(-8.0, 1.2, 40.0),
            9.0,
        ),
        burn(
            "fire_yard",
            "Fire Garden: light the table, the barrels and the fence at z = 40 from between them",
            (3.6, 27.0),
            60.0,
            Point3::new(1.8, 0.8, 40.5),
            10.0,
        ),
        burn(
            "fire_pond",
            "Fire Garden: light the bridge over the pond at (-6, 60) from its near end",
            (-9.5, 43.5),
            60.0,
            Point3::new(-6.0, 0.3, 60.0),
            9.0,
        ),
        burn(
            "fire_spout",
            "Fire Garden: light the dry end of the row at (9, 62), the other under a spout",
            (14.5, 48.8),
            70.0,
            Point3::new(10.2, 1.0, 61.8),
            8.0,
        ),
        Scenario {
            name: "fire_brazier",
            summary: "Fire Garden: walk up to the brazier burning at (5, 0)",
            level: FIRE_GARDEN,
            start: (0.5, 0.0),
            yaw: 90.0,
            script: Script::new()
                .then(Beat::walk(1.6).towards(Vector3::x()).named("walk"))
                .then(Beat::stand(3.0)),
            camera: CameraRig::side()
                .with_azimuth(-155.0)
                .with_distance(4.5)
                .with_elevation(12.0)
                .watching(Point3::new(5.0, 1.2, 0.0)),
            judged: Judged::Objective,
        },
    ]
}
