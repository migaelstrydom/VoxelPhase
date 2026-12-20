//! How well each object of a level fits its colliders (no GPU): the level
//! spawned headless, and every body's colliders gauged against what it
//! draws (`docs/COLLIDER_FIT.md`). A solid held to the ground is gauged as
//! the triangles it collides as where it stands, all its bodies together; its
//! parts alone, and whatever is loose, as the solids they collide as then.
//! The terrain itself is not gauged.
//!
//! ```text
//! cargo run --profile quick --bin fit_probe -- levels/test_arena.level.ron --only Outcrop
//! cargo run --profile quick --bin fit_probe -- levels/test_arena.level.ron --spacing 0.02 --parts
//! cargo run --profile quick --bin fit_probe -- levels/test_arena.level.ron --only Outcrop \
//!     --blast -11.5,1.5,46.5
//! cargo run --profile quick --bin fit_probe -- --floor
//! cargo run --profile quick --bin fit_probe -- --catalogue
//! ```
//!
//! - `--only text`: only the objects whose label holds `text` (a kind's
//!   name, or part of a position).
//! - `--spacing m` (default 0.01): how far apart both surfaces are sampled.
//! - `--player x,y,z` (repeatable): where the player's capsule stood, its
//!   middle as `Player/Position` gives it in a snapshot; each object it was
//!   within a metre of says how far it was from the object's colliders and
//!   from what is drawn of it.
//! - `--burst`: each compound as it is once its glass bubbles have burst,
//!   without their colliders or their looks.
//! - `--parts`: under each compound, its parts gauged alone, as the pieces
//!   they would be once loose; without it, only the worst of them.
//! - `--refit HxC`: under each row, what the fitter (`fit::HullFitter`)
//!   makes of that look within H hulls of C corners each: how many hulls,
//!   how they fit, how long it took. `--refit 16x24` is what a spawnable
//!   gets by default.
//! - `--blast x,y,z` (repeatable): a grenade set off there before anything
//!   is gauged, each played out until what it broke lies still. It shoves
//!   and breaks objects and leaves the ground as it was. Each piece broken
//!   off is then a row of its own, with how it lies: how far its colliders
//!   are from the ground (more than a few centimetres and it rests on
//!   something else), how far they stand outside what is drawn of it where
//!   they touch the ground (the gap seen under it), and how deep what is
//!   drawn reaches into the ground. Each blast says what it made and what
//!   it cost (timed in whatever profile this was built with).
//!
//! `--floor` takes no level: it prints the engine floor, how far off the
//! triangles it lies on the engine brings a small ball, capsule, box and
//! hull to rest (set down and thrown) on the physics bench's grounds, and
//! where it stops a ball cast down at each. No collider fits better.
//!
//! `--catalogue` takes no level either: it spawns one of every kind of
//! spawnable (`levels/every_kind.catalogue.ron`, which any of the options
//! above reads as a level), gauges each every 2 cm and holds it to the
//! tolerance (2 cm either way as it stands; each part alone 3 cm proud,
//! 2 cm sunk) or to what `app::colliders` lets it off. A row per kind, the
//! furthest astray first, then what is wrong, and how many lines the lists
//! of what is let off have. It fails if anything is wrong. The same check
//! is `cargo test --profile quick --lib --features fit_scenarios fit_probe`.
//!
//! One row per body, the worst first. *proud* is how far the colliders
//! stand outside what is drawn (what rests on it floats by that much),
//! *sunk* how far what is drawn stands outside its colliders (what rests on
//! it sinks in by that much), each with the world point where. *open* is
//! how many edges of the drawn mesh are open: `proud` means little where
//! there are any.

use std::env;
use std::path::PathBuf;
use std::process::ExitCode;

use nalgebra::Point3;
use voxel_phase::fit::HullLimits;
use voxel_phase::fit_probe::{
    allowance, catalogue, floor, let_off, survey, Aftermath, KindFit, Measured, ObjectFit, Stand,
    Survey,
};

const USAGE: &str =
    "usage: fit_probe <level.ron> [--only text] [--spacing m] [--player x,y,z]... [--blast x,y,z]... [--burst] [--parts] [--refit HxC]\n       fit_probe --floor\n       fit_probe --catalogue";

struct Args {
    level: PathBuf,
    only: Option<String>,
    spacing: f32,
    stands: Vec<Stand>,
    blasts: Vec<Point3<f32>>,
    burst: bool,
    parts: bool,
    refit: Option<HullLimits>,
}

/// Limits written as hulls by corners, `16x24`.
fn limits(text: &str) -> Result<HullLimits, String> {
    let number = |part: &str| {
        part.parse::<usize>()
            .map_err(|error| format!("{text}: {error}"))
    };
    match text.split_once('x') {
        Some((hulls, corners)) => Ok(HullLimits {
            hulls: number(hulls)?,
            corners: number(corners)?,
        }),
        None => Err(format!("{text}: expected hulls x corners, as 16x24")),
    }
}

fn point(text: &str) -> Result<Point3<f32>, String> {
    let numbers: Vec<f32> = text
        .split(',')
        .map(|part| {
            part.trim()
                .parse::<f32>()
                .map_err(|error| format!("{text}: {error}"))
        })
        .collect::<Result<_, _>>()?;
    match numbers[..] {
        [x, y, z] => Ok(Point3::new(x, y, z)),
        _ => Err(format!("{text}: expected x,y,z")),
    }
}

fn parse(args: &[String]) -> Result<Args, String> {
    let (mut level, mut only, mut spacing, mut parts) = (None, None, 0.01, false);
    let (mut stands, mut blasts, mut burst) = (Vec::new(), Vec::new(), false);
    let mut refit = None;
    let mut args = args.iter();
    while let Some(arg) = args.next() {
        let mut value = || args.next().ok_or(format!("{arg} needs a value"));
        match arg.as_str() {
            "--only" => only = Some(value()?.clone()),
            "--spacing" => {
                spacing = value()?
                    .parse()
                    .map_err(|error| format!("--spacing: {error}"))?
            }
            "--player" => stands.push(Stand::player(point(value()?)?)),
            "--blast" => blasts.push(point(value()?)?),
            "--refit" => refit = Some(limits(value()?)?),
            "--burst" => burst = true,
            "--parts" => parts = true,
            other if other.starts_with("--") => return Err(format!("unknown option {other}")),
            path => level = Some(PathBuf::from(path)),
        }
    }
    Ok(Args {
        level: level.ok_or(USAGE)?,
        only,
        spacing,
        stands,
        blasts,
        burst,
        parts,
        refit,
    })
}

/// What one blast made and what it cost.
fn aftermath_row(aftermath: &Aftermath) -> String {
    let still = match aftermath.still_after {
        Some(seconds) => format!("still after {seconds:.1} s"),
        None => "never still".to_owned(),
    };
    format!(
        "blast at ({:.1}, {:.1}, {:.1}): {} pieces, {} flinders, {still}; its frame {:.2} ms of physics and {:.2} ms of breaking, the worst frame after {:.2} ms of physics",
        aftermath.at.x,
        aftermath.at.y,
        aftermath.at.z,
        aftermath.pieces,
        aftermath.flinders,
        aftermath.blast_physics_seconds * 1e3,
        aftermath.blast_break_seconds * 1e3,
        aftermath.worst_physics_seconds * 1e3,
    )
}

fn row(name: &str, measured: &Measured) -> String {
    let fit = &measured.fit;
    let at = |p: Point3<f32>| format!("({:.2}, {:.2}, {:.2})", p.x, p.y, p.z);
    let mut row = format!(
        "{name}\n    proud {:6.1} cm at {:<24} sunk {:6.1} cm at {:<24} {} colliders, {} triangles, {} open",
        fit.proud * 100.0,
        at(fit.worst_proud),
        fit.sunk * 100.0,
        at(fit.worst_sunk),
        measured.colliders,
        measured.triangles,
        measured.open_edges,
    );
    if let Some(refit) = &measured.refit {
        row += &format!(
            "\n    refitted as {} hulls of {} corners in all: proud {:6.1} cm at {}, sunk {:6.1} cm at {}, in {:.2} s",
            refit.hulls,
            refit.corners,
            refit.fit.proud * 100.0,
            at(refit.fit.worst_proud),
            refit.fit.sunk * 100.0,
            at(refit.fit.worst_sunk),
            refit.seconds,
        );
    }
    for stand in &measured.stands {
        row += &format!(
            "\n    player at {}: {:6.1} cm from its colliders, {:6.1} cm from what is drawn",
            at(stand.at),
            stand.from_colliders * 100.0,
            stand.from_drawn * 100.0,
        );
    }
    row
}

/// Prints `object`: every part if `every_part`, or else the worst two and
/// any a capsule stood near.
fn print(object: &ObjectFit, every_part: bool) {
    println!("{}", row(&object.label, &object.whole));
    if let Some(lying) = &object.lying {
        println!(
            "    lies with its colliders {:6.1} cm from the ground, floats {:6.1} cm where they touch it, drawn {:6.1} cm into it",
            lying.colliders_from_ground * 100.0,
            lying.floats * 100.0,
            lying.drawn_in_ground * 100.0,
        );
    }
    if object.open_skin > 0 {
        println!(
            "    {} edges open of the triangles it collides as",
            object.open_skin
        );
    }
    if object.parts.is_empty() {
        return;
    }
    let count = object.parts.len();
    let worst = |by: fn(&Measured) -> f32| {
        (0..count)
            .max_by(|&a, &b| by(&object.parts[a]).total_cmp(&by(&object.parts[b])))
            .expect("parts")
    };
    let (proudest, most_sunk) = (worst(|m| m.fit.proud), worst(|m| m.fit.sunk));
    for (index, part) in object.parts.iter().enumerate() {
        let name = match index {
            _ if every_part => format!("  part {index} of {count}"),
            i if i == proudest => format!("  part {index} of {count}, the proudest"),
            i if i == most_sunk => format!("  part {index} of {count}, the most sunk"),
            _ if !part.stands.is_empty() => format!("  part {index} of {count}"),
            _ => continue,
        };
        println!("{}", row(&name, part));
    }
}

/// Prints the engine floor, a row for each probe brought to each ground.
fn print_floor() {
    for rested in floor() {
        let gap = match rested.gap {
            Some(gap) => format!("{:6.1} mm", gap * 1e3),
            None => "did not stay on it".to_owned(),
        };
        println!(
            "{:<18} {:<8} {:<9} {gap}{}",
            rested.ground,
            rested.probe,
            rested.arrival,
            if rested.at_rest {
                ""
            } else {
                "  (still moving)"
            },
        );
    }
}

/// One kind's row of the catalogue: how far it strays and what it is let
/// off.
fn kind_row(fit: &KindFit) -> String {
    let cm = |m: f32| 100.0 * m;
    let allowed = match allowance(&fit.kind) {
        (Some(exemption), _) => format!(
            "let off {:.1} / {:.1} whole, {:.1} / {:.1} parts: {}",
            cm(exemption.standing.proud),
            cm(exemption.standing.sunk),
            cm(exemption.parts.proud),
            cm(exemption.parts.sunk),
            exemption.why
        ),
        _ => String::new(),
    };
    format!(
        "{:<16}{:>3} bodies   whole {:>6.1} / {:>6.1} cm   parts {:>6.1} / {:>6.1} cm   {allowed}",
        fit.kind,
        fit.bodies,
        cm(fit.whole.0),
        cm(fit.whole.1),
        cm(fit.parts.0),
        cm(fit.parts.1),
    )
}

/// Gauges one of every kind and prints each (proud / sunk), what is wrong,
/// and how much is let off. Fails if anything is wrong.
fn print_catalogue() -> ExitCode {
    let judged = match catalogue() {
        Ok(judged) => judged,
        Err(error) => {
            eprintln!("{error}");
            return ExitCode::FAILURE;
        }
    };
    for fit in &judged.kinds {
        println!("{}", kind_row(fit));
    }
    println!("{} lines let off", let_off());
    for finding in &judged.findings {
        println!("WRONG: {finding}");
    }
    if judged.findings.is_empty() {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    if args == ["--floor"] {
        print_floor();
        return ExitCode::SUCCESS;
    }
    if args == ["--catalogue"] {
        return print_catalogue();
    }
    let args = match parse(&args) {
        Ok(args) => args,
        Err(error) => {
            eprintln!("{error}\n{USAGE}");
            return ExitCode::FAILURE;
        }
    };
    let spec = Survey {
        spacing: args.spacing,
        only: args.only.as_deref(),
        burst: args.burst,
        stands: &args.stands,
        blasts: &args.blasts,
        refit: args.refit,
    };
    let mut surveyed = match survey(&args.level, &spec) {
        Ok(surveyed) => surveyed,
        Err(error) => {
            eprintln!("{error}");
            return ExitCode::FAILURE;
        }
    };
    for aftermath in &surveyed.aftermaths {
        println!("{}", aftermath_row(aftermath));
    }
    surveyed
        .objects
        .sort_by(|a, b| b.whole.fit.proud.total_cmp(&a.whole.fit.proud));
    for object in &surveyed.objects {
        print(object, args.parts);
    }
    ExitCode::SUCCESS
}
