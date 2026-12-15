//! The catalogue gauge: one of every kind of spawnable, gauged, and each
//! kind held to the tolerance or to what the exemptions list allows it
//! (`app::colliders`).
//!
//! ```text
//!   levels/every_kind.catalogue.ron ──▶ survey ──▶ by_kind ──▶ judge ──▶ rows, findings
//!   LevelObject::kinds() ──────────────────────────────────────┘  ▲
//!   app::colliders::{EXEMPTIONS, NOT_GAUGED} ──────────────────────┘
//! ```

use std::path::{Path, PathBuf};

use rustc_hash::FxHashMap;

use super::survey::{survey, ObjectFit, Survey};
use crate::app::colliders::{exemption, not_gauged, Exemption, EXEMPTIONS, NOT_GAUGED};
use crate::fit::Tolerance;
use crate::level::LevelObject;

/// The level that places one of every kind, from the crate's root.
const CATALOGUE: &str = "levels/every_kind.catalogue.ron";
/// How far apart the catalogue gauge samples a surface, m: the tolerance
/// itself, twice as coarse as a single object's gauge, to judge every kind
/// in under a minute.
const SPACING: f32 = 0.02;
/// How much better than its ceiling a kind may come to fit, m, before the
/// ceiling must come down to it.
const SLACK: f32 = 0.01;

/// The worst of every body of one kind.
#[derive(Debug, Clone, PartialEq)]
pub struct KindFit {
    pub kind: String,
    /// How many of its bodies were gauged.
    pub bodies: usize,
    /// The furthest any of them strays as it stands, m: proud, sunk.
    pub whole: (f32, f32),
    /// The furthest any part of any of them strays alone, m: proud, sunk.
    pub parts: (f32, f32),
}

impl KindFit {
    /// The four ways it can stray, each with how far it does, what the
    /// tolerance allows that way and what `allowed` lets it off, m.
    fn ways(&self, allowed: Option<&Exemption>) -> [(&'static str, f32, f32, f32); 4] {
        let (standing, loose) = (Tolerance::STANDING, Tolerance::LOOSE);
        let ceiling = |of: fn(&Exemption) -> f32| allowed.map_or(0.0, of);
        [
            (
                "proud as it stands",
                self.whole.0,
                standing.proud,
                ceiling(|e| e.standing.proud),
            ),
            (
                "sunk as it stands",
                self.whole.1,
                standing.sunk,
                ceiling(|e| e.standing.sunk),
            ),
            (
                "proud in a part alone",
                self.parts.0,
                loose.proud,
                ceiling(|e| e.parts.proud),
            ),
            (
                "sunk in a part alone",
                self.parts.1,
                loose.sunk,
                ceiling(|e| e.parts.sunk),
            ),
        ]
    }

    /// The furthest it strays either as it stands or part by part, m:
    /// proud, sunk.
    fn worst(&self) -> (f32, f32) {
        (
            self.whole.0.max(self.parts.0),
            self.whole.1.max(self.parts.1),
        )
    }
}

/// The catalogue, gauged and judged.
#[derive(Debug, Clone)]
pub struct Judged {
    /// Every kind gauged, the furthest astray first.
    pub kinds: Vec<KindFit>,
    /// What is wrong, a line each; nothing if every kind is held.
    pub findings: Vec<String>,
}

/// Where the catalogue level is.
pub fn catalogue_level() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join(CATALOGUE)
}

/// Spawns one of every kind and judges each.
pub fn catalogue() -> Result<Judged, String> {
    let spec = Survey {
        spacing: SPACING,
        only: None,
        burst: false,
        stands: &[],
        blasts: &[],
        refit: None,
    };
    let surveyed = survey(&catalogue_level(), &spec)?;
    let mut kinds = by_kind(&surveyed.objects);
    kinds.sort_by(|a, b| {
        let (a, b) = (a.worst(), b.worst());
        b.0.max(b.1).total_cmp(&a.0.max(a.1))
    });
    let findings = judge(&kinds, &LevelObject::kinds(), EXEMPTIONS, NOT_GAUGED);
    Ok(Judged { kinds, findings })
}

/// The kind a body's label names: what stands before its number.
fn kind_of(label: &str) -> &str {
    label.split(" #").next().unwrap_or(label)
}

/// The worst of the bodies of each kind among `objects`.
pub fn by_kind(objects: &[ObjectFit]) -> Vec<KindFit> {
    let mut kinds: FxHashMap<&str, KindFit> = FxHashMap::default();
    for object in objects {
        let kind = kind_of(&object.label);
        let fit = kinds.entry(kind).or_insert_with(|| KindFit {
            kind: kind.to_owned(),
            bodies: 0,
            whole: (0.0, 0.0),
            parts: (0.0, 0.0),
        });
        fit.bodies += 1;
        let whole = &object.whole.fit;
        fit.whole = (fit.whole.0.max(whole.proud), fit.whole.1.max(whole.sunk));
        for part in &object.parts {
            fit.parts = (
                fit.parts.0.max(part.fit.proud),
                fit.parts.1.max(part.fit.sunk),
            );
        }
    }
    let mut kinds: Vec<KindFit> = kinds.into_values().collect();
    kinds.sort_by(|a, b| a.kind.cmp(&b.kind));
    kinds
}

/// What is wrong with the catalogue as gauged, a line each: a kind there
/// is that was not gauged and is not listed as such, a kind astray past
/// what it is allowed, and a line of either list that no longer earns its
/// place.
pub fn judge(
    gauged: &[KindFit],
    every_kind: &[&str],
    exemptions: &[Exemption],
    listed_not_gauged: &[(&str, &str)],
) -> Vec<String> {
    let cm = |m: f32| 100.0 * m;
    let mut findings = Vec::new();
    for &kind in every_kind {
        let fit = gauged.iter().find(|fit| fit.kind == kind);
        let listed = listed_not_gauged.iter().any(|(k, _)| *k == kind);
        match (fit, listed) {
            (None, false) => findings.push(format!(
                "{kind} was not gauged: place one in {CATALOGUE}, or say in NOT_GAUGED why it cannot be"
            )),
            (Some(_), true) => findings.push(format!(
                "{kind} is listed in NOT_GAUGED and was gauged: take it off the list"
            )),
            _ => {}
        }
    }
    for fit in gauged {
        let allowed = exemptions.iter().find(|e| e.kind == fit.kind);
        let mut let_off_something = false;
        for (way, strays, tolerance, ceiling) in fit.ways(allowed) {
            let_off_something |= ceiling > 0.0;
            let astray = strays > tolerance;
            if astray && allowed.is_none() {
                findings.push(format!(
                    "{} strays {:.1} cm {way}: fit its colliders to its look (fit::HullFitter), or let it off in EXEMPTIONS with the reason",
                    fit.kind,
                    cm(strays)
                ));
            } else if astray && strays > ceiling {
                findings.push(format!(
                    "{} strays {:.1} cm {way}, past the {:.1} cm it is let off: it has got worse",
                    fit.kind,
                    cm(strays),
                    cm(ceiling)
                ));
            } else if ceiling > 0.0 && (!astray || strays < ceiling - SLACK) {
                findings.push(format!(
                    "{} strays {:.1} cm {way} and is let off {:.1} cm: bring its ceiling down{}",
                    fit.kind,
                    cm(strays),
                    cm(ceiling),
                    if astray { "" } else { " to nothing" }
                ));
            }
        }
        if allowed.is_some() && !let_off_something {
            findings.push(format!(
                "{} is let off nothing: take it off EXEMPTIONS",
                fit.kind
            ));
        }
    }
    for exemption in exemptions {
        if !gauged.iter().any(|fit| fit.kind == exemption.kind) {
            findings.push(format!(
                "{} is let off in EXEMPTIONS and was not gauged",
                exemption.kind
            ));
        }
    }
    findings
}

/// How many lines the two lists have: what is let off in all.
pub fn let_off() -> usize {
    EXEMPTIONS.len() + NOT_GAUGED.len()
}

/// The exemption and the reason not to gauge that `kind` has, for a tool
/// to print beside it.
pub fn allowance(kind: &str) -> (Option<&'static Exemption>, Option<&'static str>) {
    (exemption(kind), not_gauged(kind))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::colliders::Astray;
    use crate::level::load_level;

    fn fit(kind: &str, whole: (f32, f32), parts: (f32, f32)) -> KindFit {
        KindFit {
            kind: kind.to_owned(),
            bodies: 1,
            whole,
            parts,
        }
    }

    /// `kind` let off as it stands and part by part, each proud and sunk.
    fn let_off(kind: &'static str, standing: (f32, f32), parts: (f32, f32)) -> Exemption {
        let astray = |(proud, sunk)| Astray { proud, sunk };
        Exemption {
            kind,
            standing: astray(standing),
            parts: astray(parts),
            why: "for the test",
        }
    }

    #[test]
    fn every_kind_a_level_can_place_is_placed_in_the_catalogue() {
        let level = load_level(&catalogue_level()).expect("the catalogue level loads");
        let placed: Vec<&str> = level
            .segments
            .iter()
            .flat_map(|segment| &segment.objects)
            .map(|object| object.describe().kind)
            .collect();
        let missing: Vec<&str> = LevelObject::kinds()
            .into_iter()
            .filter(|kind| !placed.contains(kind))
            .collect();
        assert!(
            missing.is_empty(),
            "{CATALOGUE} places none of {missing:?}: add one of each, so the catalogue gauge judges it"
        );
    }

    #[test]
    fn a_kind_within_the_tolerance_whole_and_in_part_is_held() {
        let gauged = [fit("Box", (0.019, 0.02), (0.03, 0.0))];
        assert!(judge(&gauged, &["Box"], &[], &[]).is_empty());
    }

    #[test]
    fn a_kind_astray_is_found_unless_it_is_let_off_that_much() {
        let gauged = [fit("Dome", (0.30, 0.01), (0.10, 0.0))];
        let found = judge(&gauged, &["Dome"], &[], &[]);
        assert_eq!(found.len(), 2, "{found:?}");
        assert!(found[0].contains("30.0 cm proud as it stands"), "{found:?}");
        assert!(found[1].contains("10.0 cm proud in a part"), "{found:?}");

        let held = let_off("Dome", (0.305, 0.0), (0.10, 0.0));
        assert!(judge(&gauged, &["Dome"], &[held], &[]).is_empty());
        let worse = let_off("Dome", (0.25, 0.0), (0.10, 0.0));
        let worse = judge(&gauged, &["Dome"], &[worse], &[]);
        assert!(
            worse.len() == 1 && worse[0].contains("got worse"),
            "{worse:?}"
        );
    }

    #[test]
    fn the_whole_cannot_get_worse_under_cover_of_a_worse_part() {
        // A part alone strays 6 cm and is let off that; the whole strayed
        // 1 cm when it was listed and strays 5.9 cm now.
        let allowed = let_off("Horns", (0.0, 0.0), (0.06, 0.0));
        let was = [fit("Horns", (0.01, 0.0), (0.06, 0.0))];
        assert!(judge(&was, &["Horns"], &[allowed], &[]).is_empty());
        let now = [fit("Horns", (0.059, 0.0), (0.06, 0.0))];
        let found = judge(&now, &["Horns"], &[allowed], &[]);
        assert!(
            found.len() == 1 && found[0].contains("5.9 cm proud as it stands"),
            "{found:?}"
        );
    }

    #[test]
    fn a_part_astray_alone_is_found_though_the_whole_fits() {
        let gauged = [fit("Horns", (0.0, 0.0), (0.03, 0.5))];
        let found = judge(&gauged, &["Horns"], &[], &[]);
        assert!(
            found.len() == 1 && found[0].contains("50.0 cm sunk"),
            "{found:?}"
        );
    }

    #[test]
    fn a_ceiling_comes_down_as_its_kind_comes_to_fit() {
        let gauged = [fit("Menhir", (0.06, 0.018), (0.0, 0.0))];
        // More than the slack over what it strays.
        let high = let_off("Menhir", (0.151, 0.0), (0.0, 0.0));
        let slack = judge(&gauged, &["Menhir"], &[high], &[]);
        assert!(
            slack.len() == 1 && slack[0].contains("bring its ceiling down"),
            "{slack:?}"
        );
        // A way it no longer strays at all.
        let stale = let_off("Menhir", (0.065, 0.05), (0.0, 0.0));
        let idle = judge(&gauged, &["Menhir"], &[stale], &[]);
        assert!(
            idle.len() == 1 && idle[0].contains("to nothing"),
            "{idle:?}"
        );
        // Let off for nothing.
        let fits = [fit("Menhir", (0.01, 0.01), (0.0, 0.0))];
        let nothing = let_off("Menhir", (0.0, 0.0), (0.0, 0.0));
        let none = judge(&fits, &["Menhir"], &[nothing], &[]);
        assert!(
            none.len() == 1 && none[0].contains("take it off"),
            "{none:?}"
        );
    }

    #[test]
    fn a_kind_not_gauged_is_found_unless_it_is_listed_and_a_stale_line_is_found() {
        let found = judge(&[], &["Piper"], &[], &[]);
        assert!(
            found.len() == 1 && found[0].contains("was not gauged"),
            "{found:?}"
        );
        assert!(judge(&[], &["Piper"], &[], &[("Piper", "a rig draws it")]).is_empty());

        let gauged = [fit("Piper", (0.0, 0.0), (0.0, 0.0))];
        let stale = judge(&gauged, &["Piper"], &[], &[("Piper", "a rig draws it")]);
        assert!(
            stale.len() == 1 && stale[0].contains("take it off"),
            "{stale:?}"
        );

        let gone = judge(&[], &[], &[let_off("Gone", (0.1, 0.0), (0.0, 0.0))], &[]);
        assert!(
            gone.len() == 1 && gone[0].contains("was not gauged"),
            "{gone:?}"
        );
    }
}

/// The catalogue itself: every kind spawned and gauged, which takes most
/// of a minute.
#[cfg(all(test, feature = "fit_scenarios"))]
mod scenarios {
    use super::*;

    #[test]
    fn every_kind_holds_the_tolerance_or_what_it_is_let_off() {
        let judged = catalogue().expect("the catalogue level spawns");
        assert!(
            judged.findings.is_empty(),
            "the catalogue gauge found:\n{}",
            judged.findings.join("\n")
        );
    }
}
