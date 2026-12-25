//! Every spawnable look made as a sculpture, gathered from the files that
//! make them: what the sculpture catalogue (`app::sculptures`) tests and the
//! bench draws. A file's own `sculptures()` lists its looks; this lists the
//! files, and is not edited to port one.

use crate::sculpture::Sculpture;

/// A file's `sculptures()`: every look it makes, named.
type Looks = fn() -> Vec<(&'static str, Sculpture)>;

/// Every spawnable look, named.
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    let files: [Looks; 60] = [
        super::blocks::ashlar_sculptures,
        super::blocks::drum_sculptures,
        super::blocks::coral_sculptures,
        super::blocks::flesh_sculptures,
        super::blocks::timber_sculptures,
        super::blocks::wicker_sculptures,
        super::jar::sculptures,
        super::oyster::sculptures,
        super::pearl::sculptures,
        super::pomegranate::sculptures,
        super::apple::sculptures,
        super::archimedes::balance_sculptures,
        super::archimedes::tomb_sculptures,
        super::archimedes::turned_sculptures,
        super::banana::sculptures,
        super::barrel::sculptures,
        super::beach_ball::sculptures,
        super::box_object::sculptures,
        super::brazier::sculptures,
        super::capsule::sculptures,
        super::dodecahedron::sculptures,
        super::dolos::sculptures,
        super::domino::sculptures,
        super::fence_post::sculptures,
        super::fountain::sculptures,
        super::framed_window::sculptures,
        super::fruit::sculptures,
        super::glass_sheet::sculptures,
        super::glazed_orb::sculptures,
        super::glowing_orb::sculptures,
        super::hex_prism::sculptures,
        super::horned_gate::sculptures,
        super::house::sculptures,
        super::hover_sled::sculptures,
        super::ice::block_sculptures,
        super::ice::igloo_sculptures,
        super::icosahedron::sculptures,
        super::jack::sculptures,
        super::jenga::sculptures,
        super::menhir::sculptures,
        super::metal_cube::sculptures,
        super::moving_platform::sculptures,
        super::octahedron::sculptures,
        super::outcrop::sculptures,
        super::pendulum::sculptures,
        super::plank_bridge::sculptures,
        super::platonic_solid::sculptures,
        super::play_wheel::sculptures,
        super::pump::sculptures,
        super::pyramid::sculptures,
        super::rock::sculptures,
        super::scroll::sculptures,
        super::seesaw::sculptures,
        super::stone::sculptures,
        super::table::sculptures,
        super::temple::sculptures,
        super::tetrahedron::sculptures,
        super::tower::sculptures,
        super::trampoline::sculptures,
        super::wall::sculptures,
    ];
    files
        .into_iter()
        .flat_map(|sculptures| sculptures())
        .collect()
}
