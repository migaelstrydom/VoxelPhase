//! Grenade projectile model definition.
//!
//! A grenade is a molten core caged in a cracked volcanic crust:
//!
//! ```text
//!   ┌─ crust ──── dark metal shell, fissured, glints in the sun
//!   │  ┌─ ember ─ hot rock at the lip of each crack, faintly emissive
//!   │  │  ┌─ core  molten sphere, bright enough to bloom through the gaps
//!   ▼  ▼  ▼
//!  (((  ●  )))
//! ```
//!
//! The three groups are separate primitives so each gets its own material. Only
//! the core is bright enough to bloom on its own; the crust reads as dark rock
//! until the grenade heats up, which `GrenadeVisualSystem` drives by scaling
//! every material's emission at once (see `super::visuals`).

use std::f32::consts::TAU;

use crate::geometry::{
    generate_fissured_shell, generate_sphere_indices, generate_sphere_vertices, FissureBand,
    FissuredShellConfig,
};
use crate::model::{Mesh, MeshPrimitive, Model, ModelPart};
use crate::rendering::colour::Colour;
use crate::rendering::material::MaterialId;

/// Radius of the molten core as a fraction of the grenade radius.
///
/// Close enough to the shell that the core shows right at the lip of a crack
/// rather than sitting at the bottom of a well, but not touching, so the crust
/// still silhouettes against it.
const CORE_RADIUS_FRACTION: f32 = 0.93;

/// Subdivision of the core. Lower than the shell: it is seen in slivers through
/// the cracks, and reads by its glow rather than by its outline.
const CORE_SEGMENTS: u32 = 20;
const CORE_RINGS: u32 = 14;

/// Vertex colour of the core. Its glow comes from its material's emission; this
/// only tints the lit surface underneath.
const CORE_COLOUR: Colour = Colour::rgb(1.0, 0.82, 0.45);

/// Material IDs for the grenade model.
pub struct GrenadeMaterials {
    /// Dark, glossy metal of the outer shell.
    pub crust: MaterialId,

    /// Hot rock bordering each fissure.
    pub ember: MaterialId,

    /// The molten core seen through the fissures.
    pub core: MaterialId,
}

/// Build the grenade model, of outer radius `radius` to match its collider.
pub fn build_grenade_model(radius: f32, materials: &GrenadeMaterials) -> Model {
    Model::single_level(vec![grenade_part(
        &FissuredShellConfig::volcanic(radius),
        materials,
    )])
}

/// A grenade as it hangs on a belt, of outer radius `radius`: the same crust and
/// core, with the one wide crack that still shows of a grenade a few pixels
/// wide.
pub(super) fn belt_grenade_part(radius: f32, materials: &GrenadeMaterials) -> ModelPart {
    grenade_part(&belt_crust(radius), materials)
}

/// The crust of a grenade on a belt: one crack down its -Z side and back up the
/// other, so that each of a row of them is a light between two dark edges.
fn belt_crust(radius: f32) -> FissuredShellConfig {
    /// How far the crack leans over from pole to pole.
    const LEAN: f32 = 0.4;
    FissuredShellConfig {
        segments: 32,
        rings: 20,
        bands: vec![FissureBand {
            phi_freq: 1.0,
            theta_freq: LEAN,
            // Zero at the middle of the -Z side: phi 3/4 of a turn, theta a
            // quarter.
            phase: -(0.75 * TAU + LEAN * 0.25 * TAU),
        }],
        gap_width: 0.3,
        ember_width: 0.45,
        ..FissuredShellConfig::volcanic(radius)
    }
}

/// A grenade with the crust `shell` about its centre.
fn grenade_part(shell: &FissuredShellConfig, materials: &GrenadeMaterials) -> ModelPart {
    let core_radius = shell.radius * CORE_RADIUS_FRACTION;
    let shell = generate_fissured_shell(shell);

    ModelPart::new(vec![
        MeshPrimitive::new(
            Mesh::new(shell.vertices.clone(), shell.crust_indices),
            materials.crust,
        ),
        MeshPrimitive::new(
            Mesh::new(shell.vertices, shell.ember_indices),
            materials.ember,
        ),
        MeshPrimitive::new(
            Mesh::new(
                generate_sphere_vertices(core_radius, CORE_SEGMENTS, CORE_RINGS, CORE_COLOUR),
                generate_sphere_indices(CORE_SEGMENTS, CORE_RINGS),
            ),
            materials.core,
        ),
    ])
}
