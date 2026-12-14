//! How well each object of a level fits its colliders (no GPU): the level
//! spawned headless, and every body's colliders gauged against what it
//! draws (`docs/COLLIDER_FIT.md`).
//!
//! ```text
//! cargo run --profile quick --bin fit_probe -- levels/test_arena.level.ron --only Outcrop
//! cargo run --profile quick --bin fit_probe -- levels/test_arena.level.ron --spacing 0.02 --parts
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
use voxel_phase::fit_probe::{survey, Measured, ObjectFit, Stand, Survey};

const USAGE: &str =
    "usage: fit_probe <level.ron> [--only text] [--spacing m] [--player x,y,z]... [--burst] [--parts]";

struct Args {
    level: PathBuf,
    only: Option<String>,
    spacing: f32,
    stands: Vec<Stand>,
    burst: bool,
    parts: bool,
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
    let (mut stands, mut burst) = (Vec::new(), false);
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
        burst,
        parts,
    })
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

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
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
    };
    let mut fits = match survey(&args.level, &spec) {
        Ok(fits) => fits,
        Err(error) => {
            eprintln!("{error}");
            return ExitCode::FAILURE;
        }
    };
    fits.sort_by(|a, b| b.whole.fit.proud.total_cmp(&a.whole.fit.proud));
    for object in &fits {
        print(object, args.parts);
    }
    ExitCode::SUCCESS
}
