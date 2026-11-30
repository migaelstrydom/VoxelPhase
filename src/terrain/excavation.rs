//! What a crater dug out of the ground: the solid its carve turned to air.
//!
//! The carve itself only removes; what it removed is read from the samples
//! the crater's survey took before it. Callers that throw something out of
//! the crater (ejecta) pick from these samples where each piece came from
//! and what it was made of.

use nalgebra::{Point3, Vector3};

use super::frame::SegmentFrame;
use super::voxel::VoxelMaterial;
use super::voxel_block::VoxelBlock;

/// Most samples an excavation keeps. A crater in sand can dig out tens of
/// thousands; a few hundred, evenly strided, say as much about where the
/// solid was and what it was made of.
const MAX_SAMPLES: usize = 256;

/// One sample of dug-out solid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Dug {
    /// Where it was, in the world, at the moment of the blast.
    pub at: Point3<f32>,
    pub material: VoxelMaterial,
    /// How far inside the carve it was, in metres: room a piece thrown from
    /// here has before it meets the crater's wall.
    pub depth: f32,
}

/// The solid one blast dug out, across every segment it reached.
#[derive(Debug, Clone, Default)]
pub struct Excavation {
    /// Where the charge went off, in the world.
    pub centre: Point3<f32>,
    /// Up to [`MAX_SAMPLES`] of the dug-out samples, evenly strided.
    pub samples: Vec<Dug>,
    /// Solid volume dug out, m³: one voxel per sample, every sample counted.
    pub volume: f32,
    /// Edge of the voxel each sample stood for, m: the coarsest of the
    /// segments it was dug from.
    pub spacing: f32,
    /// Sum of every dug-out sample's world position, for the centroid.
    sum: Vector3<f32>,
    /// How many samples `sum` and `volume` count.
    count: usize,
}

impl Excavation {
    /// What a carve of `radius` about grid-local `center` dug out of
    /// `before`, the samples it read before carving, in a segment placed by
    /// `frame`. A sample is dug out when it was solid and the carve leaves it
    /// air: inside the sphere (`csg::carve_density`).
    pub(super) fn dug_from(
        before: &VoxelBlock,
        center: Point3<f32>,
        radius: f32,
        frame: &SegmentFrame,
    ) -> Self {
        let lattice = before.lattice();
        let step = lattice.spacing();
        let mut dug = Vec::new();
        let [nx, ny, nz] = before.dims();
        for x in 0..nx {
            for y in 0..ny {
                for z in 0..nz {
                    let voxel = before.get(x, y, z);
                    if !voxel.is_solid() || voxel.material.is_indestructible() {
                        continue;
                    }
                    let local = lattice.position(x, y, z);
                    let distance = (local - center).magnitude();
                    if distance < radius {
                        dug.push(Dug {
                            at: frame.to_world(local),
                            material: voxel.material,
                            depth: radius - distance,
                        });
                    }
                }
            }
        }
        let count = dug.len();
        let sum = dug
            .iter()
            .fold(Vector3::zeros(), |sum, d| sum + d.at.coords);
        let stride = count.div_ceil(MAX_SAMPLES).max(1);
        Self {
            centre: frame.to_world(center),
            samples: dug.into_iter().step_by(stride).collect(),
            volume: count as f32 * step.powi(3),
            spacing: step,
            sum,
            count,
        }
    }

    /// An excavation of `volume` m³ about a charge at `centre`, already
    /// sampled as `samples`, each standing for a voxel `spacing` on a side.
    pub fn from_samples(centre: Point3<f32>, samples: Vec<Dug>, volume: f32, spacing: f32) -> Self {
        Self {
            centre,
            spacing,
            sum: samples
                .iter()
                .fold(Vector3::zeros(), |sum, d| sum + d.at.coords),
            count: samples.len(),
            samples,
            volume,
        }
    }

    /// Whether the blast dug out nothing.
    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// `other`, dug by the same blast from another segment, added to this.
    pub fn merge(&mut self, other: Excavation) {
        if self.is_empty() {
            *self = other;
            return;
        }
        self.samples.extend(other.samples);
        self.volume += other.volume;
        self.spacing = self.spacing.max(other.spacing);
        self.sum += other.sum;
        self.count += other.count;
    }

    /// Which way the crater opens: from the middle of what it dug out
    /// towards the charge, which stood on the open side of it. Straight up
    /// for a charge buried so deep that what it dug out surrounds it evenly.
    pub fn opening(&self) -> Vector3<f32> {
        if self.count == 0 {
            return Vector3::y();
        }
        let centroid = self.sum / self.count as f32;
        (self.centre.coords - centroid)
            .try_normalize(1e-3)
            .unwrap_or(Vector3::y())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain::voxel::Voxel;
    use crate::terrain::voxel_block::{BlockRange, SampleLattice};

    /// Ground solid below y = 0 on a 0.25 m lattice, 4 m on a side.
    fn ground() -> VoxelBlock {
        let lattice = SampleLattice::new(Point3::origin(), [-8, -8, -8], 0.25, [17, 17, 17]);
        let mut block = VoxelBlock::air(lattice);
        block.fill(
            &BlockRange::new([0..17, 0..8, 0..17]),
            Voxel::solid(VoxelMaterial::Dirt),
        );
        block
    }

    #[test]
    fn a_crater_on_flat_ground_opens_upwards() {
        let dug = Excavation::dug_from(
            &ground(),
            Point3::new(0.0, 0.0, 0.0),
            1.5,
            &SegmentFrame::default(),
        );
        assert!(!dug.is_empty());
        assert!(dug.opening().y > 0.99, "opening {:?}", dug.opening());
        assert!(dug
            .samples
            .iter()
            .all(|d| d.material == VoxelMaterial::Dirt));
        // Half a ball of 1.5 m, give or take the lattice.
        let half_ball = 2.0 / 3.0 * std::f32::consts::PI * 1.5f32.powi(3);
        assert!(
            (dug.volume / half_ball - 1.0).abs() < 0.3,
            "dug {} m³ against {half_ball}",
            dug.volume
        );
    }

    /// At metre voxels a grenade's carve reaches little more than a voxel
    /// into the ground; what it turns to air is still dug out.
    #[test]
    fn a_small_crater_on_a_coarse_lattice_digs_something() {
        let lattice = SampleLattice::new(Point3::origin(), [-4, -4, -4], 1.0, [9, 9, 9]);
        let mut block = VoxelBlock::air(lattice);
        block.fill(
            &BlockRange::new([0..9, 0..5, 0..9]),
            Voxel::solid(VoxelMaterial::Grass),
        );
        let dug = Excavation::dug_from(
            &block,
            Point3::new(0.0, 0.5, 0.0),
            1.3,
            &SegmentFrame::default(),
        );
        assert!(!dug.is_empty());
    }

    #[test]
    fn a_crater_in_open_air_digs_nothing() {
        let dug = Excavation::dug_from(
            &ground(),
            Point3::new(0.0, 1.8, 0.0),
            1.0,
            &SegmentFrame::default(),
        );
        assert!(dug.is_empty());
        assert_eq!(dug.opening(), Vector3::y());
    }
}
