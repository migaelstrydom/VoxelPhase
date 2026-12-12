//! Turning an authored `VolumeFeature::Massif` into voxels.

use crate::collision::AABB;
use crate::level::{MassifPart, OutlineDef, ReliefDef, Skin};

use super::super::chunk_grid::ChunkGrid;
use super::super::field::{rasterise, Field};
use super::hollow::HollowProfile;
use super::mass::MassProfile;
use super::massif::Massif;
use super::outline::Outline;
use super::profile::Extrusion;
use super::relief::Relief;
use super::skin::SkinPaint;

/// Add the massif of `parts`, filleted over `blend` (`fuse` under the rims), swollen by `relief` and
/// laid by `skin`, to the grid. A massif with no mass adds nothing: an
/// outline of fewer than three points describes nothing, and is dropped.
pub fn rasterise_massif(
    grid: &mut ChunkGrid,
    parts: &[MassifPart],
    blend: f32,
    fuse: f32,
    relief: Option<&ReliefDef>,
    skin: &Skin,
    clip: &AABB,
) {
    let Some(form) = massif_of(parts, blend, fuse) else {
        return;
    };
    let paint = SkinPaint::new(skin, &form, grid.voxel_size());
    match relief {
        Some(r) if r.amplitude > 0.0 => {
            let swollen = Relief::new(&form, r.amplitude, r.wavelength, r.seed);
            rasterise(grid, &swollen, &paint, clip);
        }
        _ => rasterise(grid, &form, &paint, clip),
    }
}

/// The massif `parts` describe, or `None` if no part describes a solid.
pub fn massif_of(parts: &[MassifPart], blend: f32, fuse: f32) -> Option<Massif> {
    let mut lowest_rim = f32::INFINITY;
    let mut masses: Vec<Box<dyn Field>> = Vec::new();
    let mut hollows: Vec<Box<dyn Field>> = Vec::new();
    for part in parts {
        match part {
            MassifPart::Mass {
                outline,
                top,
                shoulder,
                swell,
                rim,
                bottom,
                taper,
            } => {
                if let Some(outline) = outline_of(outline) {
                    lowest_rim = lowest_rim.min(*rim);
                    let profile = MassProfile::new(*top, *shoulder, *swell, *rim, *bottom, *taper);
                    masses.push(Box::new(Extrusion { outline, profile }));
                }
            }
            MassifPart::Hollow {
                outline,
                floor,
                corner,
            } => {
                if let Some(outline) = outline_of(outline) {
                    let profile = HollowProfile::new(*floor, *corner);
                    hollows.push(Box::new(Extrusion { outline, profile }));
                }
            }
        }
    }
    Massif::new(masses, hollows, blend, fuse, lowest_rim)
}

fn outline_of(def: &OutlineDef) -> Option<Outline> {
    Outline::new(&def.points, !def.sharp, def.warp, def.seed)
}
