//! Makes the slow steps of every look and fit of a level ahead of time, and
//! keeps them on disk for the game to find (`voxel_phase::baked`,
//! `docs/BAKED_ART.md`). Needs no GPU.
//!
//! ```text
//! cargo run --release --bin bake                                  # every level under levels/
//! cargo run --release --bin bake -- levels/intro.level.ron        # these alone
//! cargo run --release --bin bake -- --check levels/intro.level.ron
//! ```
//!
//! Run it after changing how something looks. Forgetting costs a slow launch
//! and nothing else: what is kept is found by what it was made from, so a
//! changed look is not found, and the game makes it itself. After a change
//! to the code that makes levels or fits, raise `baked::VERSION` first: it
//! lists that code.
//!
//! `--check` says whether a change to that code needs the version raised. It
//! makes everything again, saves nothing, and fails if anything kept is not
//! what the code makes now, or if nothing kept was there to compare: bake
//! with the code as it was, then change it, then check.
//!
//! What was kept for looks since changed stays, unused. Delete the folder it
//! prints whenever it has grown too big, and bake again.

use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

use voxel_phase::baked::{self, BakedTally, Mode};
use voxel_phase::level::{level_files, load_level};
use voxel_phase::level_check::{build_terrain, RestTrial};

const USAGE: &str = "usage: bake [--check] [level.ron ...]";

/// The levels baked when none is named.
const LEVELS: &str = "levels";

struct Args {
    mode: Mode,
    /// Every level under [`LEVELS`] if empty.
    levels: Vec<PathBuf>,
}

fn parse(args: impl Iterator<Item = String>) -> Result<Args, String> {
    let mut parsed = Args {
        mode: Mode::Fill,
        levels: Vec::new(),
    };
    for arg in args {
        match arg.as_str() {
            "--check" => parsed.mode = Mode::Check,
            option if option.starts_with('-') => {
                return Err(format!("unknown option {option}\n{USAGE}"))
            }
            level => parsed.levels.push(PathBuf::from(level)),
        }
    }
    Ok(parsed)
}

/// Makes all the art of the level at `path`: its objects are spawned, as
/// some are sculpted by where they stand.
fn bake(path: &Path) -> Result<(), String> {
    let level = load_level(path).map_err(|error| error.to_string())?;
    RestTrial::spawn(&level, build_terrain(&level));
    Ok(())
}

fn described(mode: Mode, tally: BakedTally) -> String {
    if mode == Mode::Check {
        return format!(
            "{} as kept, {} differ, {} not kept, so not checked",
            tally.found - tally.differing,
            tally.differing,
            tally.made
        );
    }
    let mut text = format!("{} kept already, {} made", tally.found, tally.made);
    if tally.unsaved > 0 {
        text += &format!(", {} NOT SAVED", tally.unsaved);
    }
    text
}

/// What is wrong with a run that came to `tally`, if anything is.
fn fault(mode: Mode, tally: BakedTally) -> Option<&'static str> {
    if tally.differing > 0 {
        Some("raise baked::VERSION and bake again")
    } else if mode == Mode::Check && tally.found == 0 {
        Some("nothing was checked: bake with the code as it was before the change, then check")
    } else if tally.unsaved > 0 {
        Some("not everything made could be saved")
    } else {
        None
    }
}

/// Whether everything asked for was baked, or is as it was kept.
fn run(args: &Args) -> Result<bool, String> {
    let folder = baked::open(args.mode).ok_or("nowhere to keep baked art")?;
    println!("baked art is kept in {}", folder.display());
    let levels = if args.levels.is_empty() {
        level_files(Path::new(LEVELS)).map_err(|error| format!("{LEVELS}: {error}"))?
    } else {
        args.levels.clone()
    };

    let mut failed = 0;
    for path in &levels {
        let (start, before) = (Instant::now(), BakedTally::now());
        let outcome = match bake(path) {
            Ok(()) => described(args.mode, BakedTally::now().since(before)),
            Err(error) => {
                failed += 1;
                format!("FAILED: {error}")
            }
        };
        println!(
            "{:<48} {:>6.1} s  {outcome}",
            path.display().to_string(),
            start.elapsed().as_secs_f64()
        );
    }
    let tally = BakedTally::now();
    println!("{} levels: {}", levels.len(), described(args.mode, tally));
    let fault = fault(args.mode, tally);
    if let Some(fault) = fault {
        println!("{fault}");
    }
    Ok(failed == 0 && fault.is_none())
}

fn main() -> ExitCode {
    env_logger::init();
    match parse(std::env::args().skip(1)).and_then(|args| run(&args)) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}
