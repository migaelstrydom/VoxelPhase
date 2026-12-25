//! Archimedes' Garden (`levels/archimedes_garden.level.ron`) played through:
//! the sphere and the cone fetched and put in the empty pan.

use std::f32::consts::PI;

use nalgebra::{Point3, Vector3};

use crate::anim_viewer::{Beat, Script};

use super::scenario::{CameraRig, Judged, Scenario};

const GARDEN: &str = "levels/archimedes_garden.level.ron";

pub fn catalogue() -> Vec<Scenario> {
    vec![garden_weigh()]
}

/// Fetches the sphere out of the thicket and the cone off its mound, up the
/// bank and into the empty pan, and waits for the beam to come level.
///
/// The script is blind, so its times are for these stones in these places:
/// each run-up ends at the bank's edge, with the stone over the pan, and the
/// cone goes in beside where the sphere has rolled to.
fn garden_weigh() -> Scenario {
    const TO_THE_BANK: Vector3<f32> = Vector3::new(0.57, 0.0, -0.82);
    const TO_THE_CONE: Vector3<f32> = Vector3::new(0.43, 0.0, 0.9);
    const SOUTH: Vector3<f32> = Vector3::new(0.0, 0.0, -1.0);
    const TO_THE_FOOT: Vector3<f32> = Vector3::new(0.17, 0.0, -0.98);
    const WEST: Vector3<f32> = Vector3::new(-1.0, 0.0, 0.0);
    Scenario {
        name: "garden_weigh",
        summary: "Archimedes' Garden: the sphere and the cone put in the pan against the cylinder",
        level: GARDEN,
        start: (-1.06, 34.19),
        yaw: PI + (TO_THE_BANK.x / TO_THE_BANK.z).atan(),
        script: Script::new()
            .then(Beat::stand(0.3))
            .then(Beat::stand(0.6).grabbing().named("grab sphere"))
            .then(
                Beat::walk(5.75)
                    .towards(TO_THE_BANK)
                    .grabbing()
                    .named("carry"),
            )
            .then(Beat::stand(0.3).grabbing())
            .then(
                Beat::walk(2.1)
                    .towards(WEST)
                    .grabbing()
                    .named("up the bank"),
            )
            .then(Beat::stand(0.8).grabbing().named("over the pan"))
            .then(Beat::stand(2.0).named("let go"))
            .then(Beat::walk(3.5).towards(TO_THE_CONE).named("to the cone"))
            .then(Beat::stand(0.4))
            .then(Beat::walk(0.25).towards(SOUTH).named("face it"))
            .then(Beat::stand(0.2))
            .then(Beat::stand(0.8).grabbing().named("grab cone"))
            .then(
                Beat::walk(2.93)
                    .towards(TO_THE_FOOT)
                    .grabbing()
                    .named("carry"),
            )
            .then(Beat::stand(0.3).grabbing())
            .then(
                Beat::walk(2.07)
                    .towards(WEST)
                    .grabbing()
                    .named("up the bank"),
            )
            .then(Beat::stand(0.8).grabbing().named("over the pan"))
            .then(Beat::stand(35.0).named("weigh")),
        camera: CameraRig::three_quarter()
            .with_distance(9.0)
            .with_elevation(18.0)
            .watching(Point3::new(1.0, 1.6, 14.0)),
        judged: Judged::Motion,
    }
}
