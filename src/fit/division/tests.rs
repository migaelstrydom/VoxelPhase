//! A hollow lump of clay cut in tiles: closed, with no gap and no overlap,
//! true to what is drawn, and every seam known from both sides.

use std::sync::LazyLock;

use nalgebra::{Isometry3, Point3, Vector3, Vector4};

use super::{Division, TileId, ON_CUT};
use crate::collision::hull_split::Plane;
use crate::collision::sphere_triangle::closest_point_on_triangle;
use crate::collision::{SurfaceId, Triangle, TriangleSurface};
use crate::fit::{
    box_triangles, gauge, look_triangles, Drawn, SurfaceReducer, Tolerance, Triangles,
};
use crate::fracture::{split_look, BreakFace};
use crate::model::Look;
use crate::rendering::material::MaterialId;
use crate::sculpture::{Part, Sculpted, Sculpture, Slot};
use crate::shape::{Clay, Lump};

const STONE: MaterialId = MaterialId(0);
const GREY: (f32, f32, f32) = (0.5, 0.5, 0.5);

/// A hollow dome with a horn beside it and a way in: a cut through it
/// crosses a wall's two faces, an opening's rim and solid stone.
static DOME: LazyLock<Sculpted> = LazyLock::new(|| {
    let dome = Clay::new(0.08)
        .grain(0.03)
        .add(Lump::mass((0.7, 0.6, 0.7), (0.0, 0.0, 0.0)), GREY)
        .add(
            Lump::limb((0.5, 0.0, 0.0), (0.9, 0.7, 0.0), (0.2, 0.1)),
            GREY,
        )
        .hollow(0.2)
        .cut(Lump::ball(0.25, (0.0, 0.1, 0.7)), 0.08);
    Sculpture::new()
        .part(Part::new().shape(dome, Slot(0)))
        .sculpt()
});

/// Three cuts, skew to every axis: each tile is cut by each.
fn cuts() -> [Plane; 3] {
    let through = |at: [f32; 3], normal: [f32; 3]| {
        Plane::through(Vector3::from(at), Vector3::from(normal).normalize())
    };
    [
        through([0.07, 0.0, 0.0], [0.9, 0.3, 0.2]),
        through([0.0, 0.05, 0.0], [-0.2, 0.9, 0.35]),
        through([0.0, 0.0, -0.04], [0.1, -0.3, 0.9]),
    ]
}

/// The dome cut in eight, and each tile's look cut the same way.
fn eighths() -> (Division, Vec<(TileId, Look)>) {
    let breaks = BreakFace {
        material: STONE,
        colour: Vector4::repeat(1.0),
        texture_span: 1.0,
    };
    let reduced = DOME.collision_surface(0, Tolerance::HELD);
    let mut division = Division::of(&reduced).expect("closed before it is cut");
    let mut tiles = vec![(Division::WHOLE, DOME.looks(&[STONE]).remove(0))];
    for cut in cuts() {
        for (tile, look) in std::mem::take(&mut tiles) {
            let (behind, ahead) = split_look(&look, cut.normal, cut.offset, &breaks);
            let off = division
                .cut_off(tile, &cut, |_| true)
                .expect("every cut is closed")
                .expect("every cut crosses every tile");
            tiles.extend([(tile, behind), (off, ahead)]);
        }
    }
    assert_eq!((division.len(), tiles.len()), (8, 8));
    (division, tiles)
}

fn surface(division: &Division, tile: TileId, left: impl Fn(TileId) -> bool) -> TriangleSurface {
    division.surface(tile, left, Point3::origin(), SurfaceId::UNSPECIFIED)
}

fn area(triangles: &[Triangle]) -> f32 {
    let doubled = |t: &Triangle| t.normal_unnormalized().norm();
    0.5 * triangles.iter().map(doubled).sum::<f32>()
}

fn volume(triangles: &[Triangle]) -> f32 {
    let sextupled = |t: &Triangle| t.v0.coords.dot(&t.v1.coords.cross(&t.v2.coords));
    triangles.iter().map(sextupled).sum::<f32>() / 6.0
}

/// How many edges of `surface` have nothing known across them.
fn unknown_edges(surface: &TriangleSurface) -> usize {
    let across = surface.neighbours().iter().flatten();
    across.filter(|across| across.is_none()).count()
}

fn is_near(a: f32, b: f32) -> bool {
    (a - b).abs() < 1e-4 * b.abs()
}

#[test]
fn the_skins_are_the_whole_s_and_every_edge_knows_what_is_across_it() {
    let (division, tiles) = eighths();
    let whole: Vec<Triangle> = DOME
        .collision_surface(0, Tolerance::HELD)
        .triangles()
        .collect();
    let mut covered = 0.0;
    for (tile, _) in &tiles {
        let skin = surface(&division, *tile, |_| false);
        assert!(!skin.bordering().is_empty());
        assert_eq!(unknown_edges(&skin), 0, "{tile:?}");
        covered += area(skin.triangles());
    }
    assert!(is_near(covered, area(&whole)), "{covered} m²");
}

#[test]
fn a_tile_alone_is_closed_by_its_walls_and_all_of_them_hold_what_the_whole_does() {
    let (division, tiles) = eighths();
    let whole: Vec<Triangle> = DOME
        .collision_surface(0, Tolerance::HELD)
        .triangles()
        .collect();
    let mut held = 0.0;
    for (tile, _) in &tiles {
        let alone = surface(&division, *tile, |_| true);
        assert!(alone.bordering().is_empty());
        assert_eq!(unknown_edges(&alone), 0, "{tile:?}");
        held += volume(alone.triangles());
    }
    assert!(is_near(held, volume(&whole)), "{held} m³");
}

#[test]
fn each_tile_is_within_the_tolerance_of_its_share_of_the_look() {
    let (division, tiles) = eighths();
    for (tile, look) in &tiles {
        let mut drawn = Vec::new();
        look_triangles(look, &Isometry3::identity(), &mut drawn);
        let alone = surface(&division, *tile, |_| true);
        let fit = gauge(
            &Drawn::new(drawn),
            &Triangles::new(alone.triangles().to_vec()),
            Tolerance::HELD.spacing(),
        );
        assert!(Tolerance::HELD.holds(&fit), "{tile:?}: {fit:?}");
    }
}

/// What lies over a seam, from either side: the very triangle the other tile
/// has there.
#[test]
fn a_seam_is_known_alike_from_both_sides() {
    let (division, tiles) = eighths();
    let skins: Vec<TriangleSurface> = tiles
        .iter()
        .map(|(tile, _)| surface(&division, *tile, |_| false))
        .collect();
    let corners = |t: &Triangle| [t.v0, t.v1, t.v2];
    let mut seams = 0;
    for skin in &skins {
        for (triangle, across) in skin.triangles().iter().zip(skin.neighbours()) {
            for (edge, across) in across.iter().enumerate() {
                let Some(border) = across.and_then(|a| (a as usize).checked_sub(skin.len())) else {
                    continue;
                };
                seams += 1;
                let met = skin.bordering()[border];
                let (a, b) = triangle.edge(edge);
                assert!((0..3).any(|k| met.edge(k) == (b, a)), "along the seam");
                let its_own = skins.iter().any(|other| {
                    let mut theirs = other.triangles().iter().map(corners);
                    theirs.any(|theirs| {
                        (0..3).any(|k| corners(&met) == [0, 1, 2].map(|i| theirs[(k + i) % 3]))
                    })
                });
                assert!(its_own, "a triangle of the tile across");
            }
        }
    }
    assert!(seams > 50, "{seams} edges along seams");
}

#[test]
fn a_tile_whose_neighbour_leaves_gains_the_wall_between_them_and_drops_what_it_knew_of_it() {
    let (division, tiles) = eighths();
    let (tile, gone) = (tiles[0].0, tiles[1].0);
    assert!(division.neighbours(gone).contains(&tile));
    let before = surface(&division, tile, |_| false);
    let after = surface(&division, tile, |other| other == gone);
    // The two meet on the last cut.
    let cut = cuts()[2];
    let on_cut = |t: &&Triangle| {
        [t.v0, t.v1, t.v2]
            .iter()
            .all(|v| cut.distance(v.coords).abs() < 2e-3)
    };
    assert_eq!(before.triangles().iter().filter(on_cut).count(), 0);
    let wall: Vec<Triangle> = after.triangles().iter().filter(on_cut).copied().collect();
    assert!(!wall.is_empty());
    for triangle in &wall {
        assert!(triangle.normal().dot(&cut.normal) > 0.9, "faces the gap");
    }
    assert!(is_near(
        area(after.triangles()),
        area(before.triangles()) + area(&wall)
    ));
    assert_eq!(unknown_edges(&after), 0, "closed where it faced the gap");
    let theirs = surface(&division, gone, |_| false);
    for met in after.bordering() {
        let same = |t: &&Triangle| (t.v0, t.v1, t.v2) == (met.v0, met.v1, met.v2);
        assert!(theirs.triangles().iter().find(same).is_none());
    }
}

/// A cut through two things takes only the one it is told to.
#[test]
fn a_piece_not_taken_stays_with_the_tile() {
    let reduced = DOME.collision_surface(0, Tolerance::HELD);
    let mut division = Division::of(&reduced).expect("a closed dome");
    let level = Plane::through(Vector3::new(0.0, 0.5, 0.0), Vector3::y());
    let is_horn = |corners: &[Vector3<f32>]| corners.iter().all(|at| at.x > 0.45);
    let horn = division
        .cut_off(Division::WHOLE, &level, is_horn)
        .expect("the horn's neck is closed")
        .expect("the horn stands over the cut");
    let top = |tile: TileId| {
        let alone = surface(&division, tile, |_| true);
        assert_eq!(unknown_edges(&alone), 0);
        alone.bounds().max.y
    };
    assert!(top(horn) > 0.7, "the horn came off");
    assert!(top(Division::WHOLE) > 0.55, "the dome kept its crown");
    let nothing = division.cut_off(Division::WHOLE, &level, |_| false);
    assert_eq!(nothing, Ok(None));
}

/// Cut so often that many triangles are slivers: each faces as the face of
/// the whole, or the cut, that it was cut from, whatever its corners say.
#[test]
fn every_triangle_faces_as_what_it_was_cut_from() {
    let reduced = DOME.collision_surface(0, Tolerance::HELD);
    let whole: Vec<Triangle> = reduced.triangles().collect();
    let mut division = Division::of(&reduced).expect("a closed dome");
    let mut tiles = vec![Division::WHOLE];
    let slices: Vec<Plane> = cuts()
        .into_iter()
        .flat_map(|cut| {
            (-4..=4).map(move |k| Plane {
                offset: cut.offset + 0.13 * k as f32,
                ..cut
            })
        })
        .collect();
    for cut in &slices {
        for tile in tiles.clone() {
            tiles.extend(division.cut_off(tile, cut, |_| true).expect("closed"));
        }
    }
    let lies_on = |point: Point3<f32>, normal: Vector3<f32>| {
        // A weld moves a corner along its cut by less than ON_CUT, and the
        // faces at it with it.
        let on_face = whole.iter().any(|face| {
            normal.dot(&face.normal()) > 0.9999
                && (closest_point_on_triangle(point, face) - point).norm() < ON_CUT
        });
        // A wall reaches as far past its cut as a corner may be taken onto it.
        on_face
            || slices.iter().any(|cut| {
                normal.dot(&cut.normal).abs() > 0.9999
                    && cut.distance(point.coords).abs() < 1.01 * ON_CUT
            })
    };
    let mut slivers = 0;
    for &tile in &tiles {
        for triangle in surface(&division, tile, |_| true).triangles() {
            let middle = (triangle.v0.coords + triangle.v1.coords + triangle.v2.coords) / 3.0;
            assert!(lies_on(middle.into(), triangle.normal()), "{triangle:?}");
            let by_corners = Triangle::new(triangle.v0, triangle.v1, triangle.v2).normal();
            slivers += (by_corners.dot(&triangle.normal()) < 0.9) as usize;
        }
    }
    assert!(slivers > 10, "{slivers} whose corners say otherwise");
}

/// A cube with a 1 mm hole in its top has no inside to cut through.
#[test]
fn a_surface_with_a_hole_in_it_is_not_divided() {
    let cube = box_triangles(Point3::origin(), Point3::new(1.0, 1.0, 1.0));
    let is_top = |t: &Triangle| t.normal().y > 0.9;
    let holed: Vec<Triangle> = cube
        .iter()
        .flat_map(|t| if is_top(t) { ring(t, 1e-3) } else { vec![*t] })
        .collect();
    let reducer = SurfaceReducer::new(Tolerance::HELD);
    assert!(Division::of(&reducer.reduce(&cube)).is_some());
    assert!(Division::of(&reducer.reduce(&holed)).is_none());
}

/// `t` with a triangular hole `share` of its size in its middle.
fn ring(t: &Triangle, share: f32) -> Vec<Triangle> {
    let outer = [t.v0, t.v1, t.v2];
    let middle = Point3::from((t.v0.coords + t.v1.coords + t.v2.coords) / 3.0);
    let inner = outer.map(|corner| middle + (corner - middle) * share);
    (0..3)
        .flat_map(|k| {
            let next = (k + 1) % 3;
            [
                Triangle::new(outer[k], outer[next], inner[next]),
                Triangle::new(outer[k], inner[next], inner[k]),
            ]
        })
        .collect()
}
