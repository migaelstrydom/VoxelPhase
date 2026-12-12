//! A massif through the whole generation path: authored, rasterised, meshed.

use nalgebra::Point3;

use crate::level::{
    Extent, MassifPart, OutlineDef, ReliefDef, Skin, SlopeDef, Terrain, VolumeFeature,
};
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
        slope: None,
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
                    slope: None,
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

/// A long mass, level at 8 to x = 10, rising 3 m by x = 20, level beyond; a
/// pit in its ramp whose floor rises with it.
fn ramp() -> TerrainWorld {
    let slope = || {
        Some(SlopeDef {
            from: (10.0, 8.0),
            to: (20.0, 8.0),
            rise: 3.0,
        })
    };
    let mut terrain = garden();
    terrain.volumes = vec![VolumeFeature::Massif {
        parts: vec![
            MassifPart::Mass {
                outline: OutlineDef {
                    points: vec![(1.0, 3.0), (31.0, 3.0), (31.0, 13.0), (1.0, 13.0)],
                    sharp: true,
                    warp: 0.0,
                    seed: 0,
                },
                top: 8.0,
                shoulder: 1.0,
                swell: 0.3,
                rim: 6.0,
                bottom: 2.0,
                taper: 3.0,
                slope: slope(),
            },
            MassifPart::Hollow {
                outline: square((15.0, 10.0), 1.5),
                floor: 6.0,
                corner: 0.5,
                slope: slope(),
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
    }];
    let mut grid = ChunkGrid::new(VOXEL);
    generate_terrain(&mut grid, &terrain, &terrain.bounds.to_aabb());
    TerrainWorld::from_segments_headless(vec![Segment::new(
        "ramp",
        SegmentFrame::identity(),
        grid,
        Vec::new(),
    )])
}

/// Height of the meshed surface on the lattice column at (x, z): the highest
/// vertex on it, where the surface crosses the column's own edge.
fn meshed_height_on_column(world: &TerrainWorld, x: f32, z: f32) -> f32 {
    world
        .render_chunks()
        .flat_map(|(_, chunk)| chunk.vertices.iter())
        .filter(|v| (v.pos.x - x).abs() < 1e-3 && (v.pos.z - z).abs() < 1e-3)
        .map(|v| v.pos.y)
        .fold(f32::NEG_INFINITY, f32::max)
}

#[test]
fn a_sloped_top_and_floor_mesh_at_their_authored_heights() {
    let world = ramp();
    let on_top = [
        (5.0, 8.0),
        (10.0, 8.0),
        (12.5, 8.75),
        (15.0, 9.5),
        (17.5, 10.25),
        (26.0, 11.0),
    ];
    for (x, authored) in on_top {
        let height = meshed_height_on_column(&world, x, 6.0);
        assert!(
            (height - authored).abs() < 0.02,
            "at x {x} the top is at {height}, authored at {authored}"
        );
    }
    // The pit's floor, under the ramp's middle, has risen half the rise.
    let floor = meshed_height_on_column(&world, 15.0, 10.0);
    assert!((floor - 7.5).abs() < 0.02, "the pit's floor is at {floor}");
}
