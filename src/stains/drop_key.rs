//! A key that bursts juice where the camera looks, for judging stains in
//! play without a fruit to hand. Each press takes the next kind, and comes
//! in from a different slant.

use nalgebra::{Unit, Vector3};
use specs::{Join, Read, ReadStorage, System, Write};
use winit::keyboard::KeyCode;

use super::kind::StainKind;
use super::stains::Stains;
use super::stroke::Stroke;
use crate::components::CameraComponent;
use crate::input::InputState;
use crate::sensing::ProbeTarget;
use crate::terrain::TerrainWorld;

/// The key that drops a stain.
const DROP_KEY: KeyCode = KeyCode::F10;

/// How far the camera looks for ground, m.
const REACH: f32 = 60.0;

/// What a gentle drop covers, m: a giant cherry's worth.
const RADIUS: f32 = 0.55;

/// The speeds juice comes in at, one press after another.
const SPEEDS: [f32; 3] = [5.0, 10.0, 15.0];

#[derive(Default)]
pub struct StainDropSystem {
    presses: u32,
}

impl<'a> System<'a> for StainDropSystem {
    type SystemData = (
        Read<'a, InputState>,
        ReadStorage<'a, CameraComponent>,
        Option<Read<'a, TerrainWorld>>,
        Write<'a, Stains>,
    );

    fn run(&mut self, (input, cameras, terrain, mut stains): Self::SystemData) {
        if !input.is_key_just_pressed(DROP_KEY) {
            return;
        }
        let (Some(terrain), Some(camera)) = (terrain, cameras.join().next()) else {
            return;
        };
        let eye = camera.0.position;
        let look = (camera.0.target - eye).normalize();
        let Some(hit) = terrain.raycast(eye, look, REACH) else {
            return;
        };

        let press = self.presses;
        self.presses += 1;
        let kind = StainKind::ALL[press as usize % StainKind::ALL.len()];
        let speed = SPEEDS[press as usize % SPEEDS.len()];
        // Down the line of sight, so it slants the way the camera does.
        let velocity = Vector3::new(look.x, look.y.min(-0.3), look.z).normalize() * speed;
        let seed = (press as f32 * 0.618_034).fract();
        stains.add(
            Stroke::splat(
                hit.point,
                Unit::new_normalize(hit.normal),
                velocity,
                RADIUS,
                kind,
                seed,
            )
            .with_pulp(1.0),
        );
    }
}
