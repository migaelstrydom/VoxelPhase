//! A massif through the whole generation path: authored, rasterised, meshed.

use nalgebra::Point3;

use crate::level::{Extent, MassifPart, OutlineDef, ReliefDef, Skin, Terrain, VolumeFeature};
use crate::terrain::generation::generate_terrain;
use crate::terrain::{ChunkGrid, Segment, SegmentFrame, TerrainWorld, VoxelMaterial};

const VOXEL: f32 = 0.5;

fn square(centre: (f32, f32), half: f32) -> OutlineDef {
    let (x, z) = centre;
    OutlineDef {
        points: vec![
            (x - half, z - half),
            (x + half, z - half),
            (x + half, z + half),
            (x - half, z + half),
        ],
        sharp: false,
        warp: 0.0,
        seed: 0,
    }
}

/// A mass with its top on a lattice plane and one off it, side by side and
/// melted together, a pit in the first: every surface a room relies on.
fn garden() -> Terrain {
    let mass = |centre, top: f32| MassifPart::Mass {
        outline: square(centre, 5.0),
        top,
        shoulder: 1.0,
        swell: 0.5,
        rim: top - 2.0,
        bottom: top - 6.0,
        taper: 3.0,
    };
    Terrain {
        voxel_size: VOXEL,
        bounds: Extent {
            min: (0.0, 0.0, 0.0),
            max: (32.0, 16.0, 16.0),
        },
        base_height: -10.0,
        material_layers: Vec::new(),
        surface_bands: Vec::new(),
        smooth_slopes: true,
        bedrock_thickness: 0.0,
        features: Vec::new(),
        volumes: vec![VolumeFeature::Massif {
            parts: vec![
                mass((8.0, 8.0), 10.0),
                mass((17.0, 8.0), 11.3),
                MassifPart::Hollow {
                    outline: square((7.0, 8.0), 1.5),
                    floor: 8.0,
                    corner: 0.5,
                },
            ],
            blend: 1.5,
            fuse: 3.0,
            relief: Some(ReliefDef {
                amplitude: 0.4,
                wavelength: 3.0,
                seed: 1,
            }),
            skin: Skin::default(),
        }],
        underside: Vec::new(),
    }
}

fn generated() -> ChunkGrid {
    let terrain = garden();
    let mut grid = ChunkGrid::new(VOXEL);
    generate_terrain(&mut grid, &terrain, &terrain.bounds.to_aabb());
    grid
}

/// Height of the meshed surface over (x, z): the highest vertex within a
/// voxel of it.
fn meshed_height(world: &TerrainWorld, x: f32, z: f32) -> f32 {
    world
        .render_chunks()
        .flat_map(|(_, chunk)| chunk.vertices.iter())
        .filter(|v| (v.pos.x - x).abs() < VOXEL && (v.pos.z - z).abs() < VOXEL)
        .map(|v| v.pos.y)
        .fold(f32::NEG_INFINITY, f32::max)
}

#[test]
fn tops_and_floors_mesh_at_their_authored_heights() {
    let world = TerrainWorld::from_segments_headless(vec![Segment::new(
        "garden",
        SegmentFrame::identity(),
        generated(),
        Vec::new(),
    )]);
    for (x, z, authored) in [(10.5, 8.0, 10.0), (19.0, 8.0, 11.3), (7.0, 8.0, 8.0)] {
        let height = meshed_height(&world, x, z);
        assert!(
            (height - authored).abs() < 0.02,
            "at ({x}, {z}) the surface is at {height}, authored at {authored}"
        );
    }
}

#[test]
fn a_top_is_turf_over_earth_and_the_belly_is_stone() {
    let grid = generated();
    // On the lattice plane of the top, and the sample under it.
    assert_eq!(
        grid.get(Point3::new(10.5, 10.0, 8.0)).material,
        VoxelMaterial::Grass
    );
    assert_eq!(
        grid.get(Point3::new(10.5, 8.5, 8.0)).material,
        VoxelMaterial::Dirt
    );
    // Just above the flat of the belly, under the middle.
    assert_eq!(
        grid.get(Point3::new(8.0, 4.5, 8.0)).material,
        VoxelMaterial::Limestone
    );
}

#[test]
fn melted_masses_fill_the_seam_between_them() {
    let grid = generated();
    // The two outlines touch at x = 13 (after smoothing, a little apart at
    // the corners); the fillet makes the seam solid under the lower top.
    assert!(grid.get(Point3::new(13.0, 9.0, 8.0)).density > 0.0);
}
