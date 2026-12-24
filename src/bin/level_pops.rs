//! Which looks visibly change where a coarser level of detail takes over (no
//! GPU): every look of the sculpture catalogue drawn just before and just
//! after, at the size it has there, and compared as an eye would.
//!
//! ```text
//! cargo run --profile quick --bin level_pops
//! cargo run --profile quick --bin level_pops -- --only temple --out scratch/pops
//! ```
//!
//! - `--only text`: only the looks whose name holds `text`.
//! - `--out dir`: also a picture of each change of level from its worst side,
//!   before, after and where they differ, named for the look and the level.
//! - `--least n` (default 0): leaves out changes that show less than this.
//!
//! A row per change of level, the look that changes most first. *change* is
//! how different the sixteen pixels that change most look, at least: 2 can
//! just be told apart side by side, 10 at a glance. *share* is how much
//! of the look is seen to change, and *from* how far off it happens on a
//! screen 1080 px high.
//!
//! It is drawn with each slot in a colour of its own, without textures or
//! cast shadows, and in finer steps than the game draws it in: a line thinner
//! than a pixel, which there breaks up into dots, here only grows faint.

use std::path::PathBuf;
use std::process::ExitCode;

use voxel_phase::level_pops::{sheet, survey};

const USAGE: &str = "usage: level_pops [--only text] [--out dir] [--least n]";

struct Args {
    only: String,
    out: Option<PathBuf>,
    least: f32,
}

fn parse(mut args: impl Iterator<Item = String>) -> Result<Args, String> {
    let mut parsed = Args {
        only: String::new(),
        out: None,
        least: 0.0,
    };
    while let Some(arg) = args.next() {
        let value = args.next().ok_or(format!("{arg} needs a value\n{USAGE}"))?;
        match arg.as_str() {
            "--only" => parsed.only = value,
            "--out" => parsed.out = Some(PathBuf::from(value)),
            "--least" => {
                parsed.least = value.parse().map_err(|error| format!("--least: {error}"))?
            }
            other => return Err(format!("unknown option {other}\n{USAGE}")),
        }
    }
    Ok(parsed)
}

fn run(args: &Args) -> Result<(), String> {
    if let Some(out) = &args.out {
        std::fs::create_dir_all(out).map_err(|error| format!("{}: {error}", out.display()))?;
    }
    println!("{:<28} level  change  share    from", "look");
    for look in survey(&args.only) {
        for pop in look.pops.iter().filter(|pop| pop.change.most >= args.least) {
            println!(
                "{:<28} {:>5} {:>7.1} {:>5.1}% {:>5.0} m",
                look.name,
                pop.level,
                pop.change.most,
                100.0 * pop.change.share,
                pop.distance
            );
            if let Some(out) = &args.out {
                let path = out.join(format!("{}_{}.png", look.name, pop.level));
                sheet(&pop.change)
                    .save(&path)
                    .map_err(|error| format!("{}: {error}", path.display()))?;
            }
        }
    }
    Ok(())
}

fn main() -> ExitCode {
    match parse(std::env::args().skip(1)).and_then(|args| run(&args)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}
