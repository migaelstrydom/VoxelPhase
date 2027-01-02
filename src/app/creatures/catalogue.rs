//! Every creature look made as a sculpture, gathered from the files that
//! make them: what the sculpture catalogue (`app::sculptures`) tests and the
//! bench draws. A file's own `sculptures()` lists its looks; this lists the
//! files, and is not edited to port one.

use crate::sculpture::Sculpture;

/// A file's `sculptures()`: every look it makes, named.
type Looks = fn() -> Vec<(&'static str, Sculpture)>;

/// Every creature look, named.
pub(crate) fn sculptures() -> Vec<(&'static str, Sculpture)> {
    let files: [Looks; 14] = [
        super::bell_carrier::sculptures,
        super::egg_walker::sculptures,
        super::ferry_fish::sculptures,
        super::fish::sculptures,
        super::fish_walker::sculptures,
        super::flying_fish::sculptures,
        super::kraken::sculptures,
        super::mussel::sculptures,
        super::peeper::sculptures,
        super::piper::sculptures,
        super::roller::sculptures,
        super::shieldback::sculptures,
        super::stalker::sculptures,
        super::turtle::sculptures,
    ];
    files
        .into_iter()
        .flat_map(|sculptures| sculptures())
        .collect()
}
