//! The folder baked art is kept in: a file for each thing made, named for
//! the step that made it and a hash of what it was made from.

use std::fs;
use std::hash::{DefaultHasher, Hasher};
use std::io;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::OnceLock;

use serde::de::DeserializeOwned;
use serde::Serialize;

/// Raise it by one, and run `bake`, after a change to what the code that works
/// on carved meshes answers. That is, and this is the one list of it:
///
/// - `crates/mesh_simplify`;
/// - `sculpture/levels.rs` and what it calls (`simplify`, `shading`, `seen`,
///   `hairlines`), but not `sculpture/carving.rs`;
/// - `shape/measure.rs`;
/// - `fit/`;
/// - what those call elsewhere: in `collision/`, the hulls (`convex_hull`,
///   `coplanar_faces`, `hull_split`), the triangle tree and the nearest-point
///   and ray tests on triangles; `geometry/convex_hull`; `model/mesh.rs`;
/// - the types kept: a field added, taken out or moved.
///
/// A change to a look needs nothing: other meshes have other keys. `bake
/// --check` says whether what is kept is still what the code makes.
pub const VERSION: u32 = 2;

/// Names the folder to keep art in, where the system's own for caches will
/// not do.
const FOLDER_VARIABLE: &str = "VP_BAKED_ART";

/// What a program does with the art kept.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Takes what is there and makes the rest, saving nothing.
    Read,
    /// Takes what is there, makes the rest and saves it.
    Fill,
    /// Makes everything, saving nothing, and compares it with what is there.
    Check,
}

/// What the run has asked for so far.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BakedTally {
    /// Found on disk.
    pub found: u64,
    /// Not there, or damaged, and made: in [`Mode::Check`], what there was
    /// nothing to compare with.
    pub made: u64,
    /// Made, and could not be saved.
    pub unsaved: u64,
    /// Found, and not what is made now ([`Mode::Check`]).
    pub differing: u64,
}

impl BakedTally {
    /// The run's so far: nothing if no art is kept.
    pub fn now() -> Self {
        STORE.get().map(Store::tally).unwrap_or_default()
    }

    /// What was asked for between `earlier` and this.
    pub fn since(self, earlier: Self) -> Self {
        Self {
            found: self.found - earlier.found,
            made: self.made - earlier.made,
            unsaved: self.unsaved - earlier.unsaved,
            differing: self.differing - earlier.differing,
        }
    }

    /// Logs how much had to be made for not being kept, if any, and what
    /// would keep it: for a launch, whose time that is.
    pub fn log_made(self) {
        if self.made > 0 {
            log::info!(
                "Baked art: {} found, {} made now; `cargo run --release --bin bake` keeps them for the next launch",
                self.found,
                self.made
            );
        }
    }
}

/// The run's, once a program has opened it.
static STORE: OnceLock<Store> = OnceLock::new();

/// Uses the art kept on disk from here on, and says which folder it is in;
/// `None`, and none is used, if the system names no folder for caches. For a
/// program's `main`, before it makes anything.
///
/// # Panics
///
/// If it is already open.
pub fn open(mode: Mode) -> Option<&'static Path> {
    let Some(folder) = folder() else {
        log::warn!("no folder for caches: baked art is not used");
        return None;
    };
    let folder = folder.join(format!("v{VERSION}"));
    assert!(
        STORE.set(Store::new(folder, mode)).is_ok(),
        "baked art is opened once"
    );
    STORE.get().map(|store| store.folder.as_path())
}

/// What `make` makes from `input`, by the step called `step`: taken from disk
/// if it is kept there. `input` must hold everything the outcome depends on
/// but the code itself ([`VERSION`]): give whole things, not chosen fields of
/// them, so that a field added to one is in the key from the start.
pub fn kept<T: Serialize + DeserializeOwned>(
    step: &str,
    input: &impl Serialize,
    make: impl FnOnce() -> T,
) -> T {
    match STORE.get() {
        Some(store) => store.kept(step, input, make),
        None => make(),
    }
}

/// Where every version's folder goes.
fn folder() -> Option<PathBuf> {
    let named = |variable: &str| {
        std::env::var_os(variable)
            .filter(|value| !value.is_empty())
            .map(PathBuf::from)
    };
    if let Some(folder) = named(FOLDER_VARIABLE) {
        return Some(folder);
    }
    let caches = if cfg!(target_os = "macos") {
        named("HOME")?.join("Library/Caches")
    } else {
        named("XDG_CACHE_HOME").or_else(|| Some(named("HOME")?.join(".cache")))?
    };
    Some(caches.join("voxel_phase/baked_art"))
}

/// A folder of art kept, and what is done with it.
struct Store {
    folder: PathBuf,
    mode: Mode,
    found: AtomicU64,
    made: AtomicU64,
    unsaved: AtomicU64,
    differing: AtomicU64,
}

impl Store {
    fn new(folder: PathBuf, mode: Mode) -> Self {
        Self {
            folder,
            mode,
            found: AtomicU64::new(0),
            made: AtomicU64::new(0),
            unsaved: AtomicU64::new(0),
            differing: AtomicU64::new(0),
        }
    }

    fn tally(&self) -> BakedTally {
        BakedTally {
            found: self.found.load(Ordering::Relaxed),
            made: self.made.load(Ordering::Relaxed),
            unsaved: self.unsaved.load(Ordering::Relaxed),
            differing: self.differing.load(Ordering::Relaxed),
        }
    }

    fn kept<T: Serialize + DeserializeOwned>(
        &self,
        step: &str,
        input: &impl Serialize,
        make: impl FnOnce() -> T,
    ) -> T {
        let key = written(input);
        let file = self
            .folder
            .join(format!("{step}-{:016x}-{:x}", hash(&key), key.len()));
        drop(key);

        let there = load(&file);
        if self.mode != Mode::Check {
            if let Some(kept) = there.as_deref().and_then(read) {
                self.found.fetch_add(1, Ordering::Relaxed);
                return kept;
            }
        }
        let made = make();
        match (self.mode, there) {
            (Mode::Check, Some(there)) => {
                self.found.fetch_add(1, Ordering::Relaxed);
                if there != written(&made) {
                    self.differing.fetch_add(1, Ordering::Relaxed);
                    log::warn!("{} is not what is made now", file.display());
                }
            }
            (mode, _) => {
                self.made.fetch_add(1, Ordering::Relaxed);
                if mode == Mode::Fill {
                    if let Err(error) = save(&file, written(&made)) {
                        self.unsaved.fetch_add(1, Ordering::Relaxed);
                        log::error!("{} could not be saved: {error}", file.display());
                    }
                }
            }
        }
        made
    }
}

/// `thing` as bytes: every float by its bits, so what is read back is exactly
/// what was written.
fn written(thing: &impl Serialize) -> Vec<u8> {
    postcard::to_stdvec(thing).expect("plain data can always be written")
}

/// What `bytes` say, if they say it and nothing more.
fn read<T: DeserializeOwned>(bytes: &[u8]) -> Option<T> {
    let (read, left) = postcard::take_from_bytes(bytes).ok()?;
    left.is_empty().then_some(read)
}

/// `thing` as it comes back from being kept.
#[cfg(test)]
pub(crate) fn reread<T: Serialize + DeserializeOwned>(thing: &T) -> T {
    read(&written(thing)).expect("what was written is read")
}

/// Another release of Rust may hash otherwise. Nothing kept is found then,
/// and `bake` makes it again.
fn hash(bytes: &[u8]) -> u64 {
    let mut hasher = DefaultHasher::new();
    hasher.write(bytes);
    hasher.finish()
}

/// What [`save`] wrote to `file`; `None` if it is not there, or cannot be
/// read, or is damaged.
fn load(file: &Path) -> Option<Vec<u8>> {
    let mut bytes = match fs::read(file) {
        Ok(bytes) => bytes,
        Err(error) if error.kind() == io::ErrorKind::NotFound => return None,
        Err(error) => {
            log::warn!("{} could not be read: {error}", file.display());
            return None;
        }
    };
    let whole = bytes
        .split_last_chunk()
        .filter(|(thing, sum)| hash(thing) == u64::from_le_bytes(**sum))
        .map(|(thing, _)| thing.len());
    if whole.is_none() {
        log::warn!("{} is damaged", file.display());
    }
    bytes.truncate(whole?);
    Some(bytes)
}

/// Writes `bytes` and then their hash to `file`, whole or not at all: another
/// program may be reading or writing the same one.
fn save(file: &Path, mut bytes: Vec<u8>) -> io::Result<()> {
    static WRITTEN: AtomicU64 = AtomicU64::new(0);
    bytes.extend(hash(&bytes).to_le_bytes());
    if let Some(folder) = file.parent() {
        fs::create_dir_all(folder)?;
    }
    let unfinished = file.with_extension(format!(
        "{}-{}.unfinished",
        std::process::id(),
        WRITTEN.fetch_add(1, Ordering::Relaxed)
    ));
    fs::write(&unfinished, bytes)
        .and_then(|()| fs::rename(&unfinished, file))
        .inspect_err(|_| {
            // Whatever was written of it is no use; the first error is the one to report.
            let _ = fs::remove_file(&unfinished);
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A folder of its own for the test called `name`, empty.
    fn empty_folder(name: &str) -> PathBuf {
        let folder =
            std::env::temp_dir().join(format!("voxel_phase_baked_{name}_{}", std::process::id()));
        let _ = fs::remove_dir_all(&folder);
        folder
    }

    /// What `store` gives for `input`, which makes `outcome`; and whether it
    /// had to make it.
    fn ask(store: &Store, input: u32, outcome: f32) -> (Vec<f32>, bool) {
        let mut made = false;
        let given = store.kept("step", &input, || {
            made = true;
            vec![outcome; 3]
        });
        (given, made)
    }

    fn only_file(folder: &Path) -> PathBuf {
        let mut files = fs::read_dir(folder).unwrap();
        let file = files.next().unwrap().unwrap().path();
        assert!(files.next().is_none(), "one file");
        file
    }

    #[test]
    fn what_was_filled_is_found_by_what_it_was_made_from() {
        let folder = empty_folder("found");
        assert_eq!(
            ask(&Store::new(folder.clone(), Mode::Fill), 1, 0.1),
            (vec![0.1; 3], true)
        );
        let reading = Store::new(folder.clone(), Mode::Read);
        assert_eq!(ask(&reading, 1, 9.0), (vec![0.1; 3], false));
        assert_eq!(ask(&reading, 2, 9.0), (vec![9.0; 3], true));
        let tally = reading.tally();
        assert_eq!((tally.found, tally.made), (1, 1));
        fs::remove_dir_all(folder).unwrap();
    }

    #[test]
    fn reading_saves_nothing() {
        let folder = empty_folder("reading");
        ask(&Store::new(folder.clone(), Mode::Read), 1, 0.1);
        assert!(!folder.exists());
    }

    #[test]
    fn a_damaged_file_is_made_again() {
        let folder = empty_folder("damaged");
        let filling = Store::new(folder.clone(), Mode::Fill);
        ask(&filling, 1, 0.1);
        let file = only_file(&folder);
        let whole = fs::read(&file).unwrap();
        let mut flipped = whole.clone();
        flipped[10] ^= 1;
        for damaged in [&whole[..whole.len() - 4], &flipped, &[]] {
            fs::write(&file, damaged).unwrap();
            assert_eq!(ask(&filling, 1, 0.1), (vec![0.1; 3], true));
            assert_eq!(fs::read(&file).unwrap(), whole, "and mended");
        }
        fs::remove_dir_all(folder).unwrap();
    }

    #[test]
    fn checking_counts_apart_what_it_has_nothing_to_compare_with() {
        let folder = empty_folder("unchecked");
        let checking = Store::new(folder.clone(), Mode::Check);
        assert_eq!(ask(&checking, 1, 0.1), (vec![0.1; 3], true));
        let tally = checking.tally();
        assert_eq!((tally.found, tally.made, tally.differing), (0, 1, 0));
        assert!(!folder.exists(), "and saves nothing");
    }

    #[test]
    fn checking_finds_what_is_made_otherwise_now() {
        let folder = empty_folder("checking");
        ask(&Store::new(folder.clone(), Mode::Fill), 1, 0.1);
        let checking = Store::new(folder.clone(), Mode::Check);
        assert_eq!(ask(&checking, 1, 0.1), (vec![0.1; 3], true));
        assert_eq!(checking.tally().differing, 0);
        assert_eq!(ask(&checking, 1, 0.2), (vec![0.2; 3], true));
        assert_eq!(checking.tally().differing, 1);
        assert_eq!((checking.tally().found, checking.tally().made), (2, 0));
        fs::remove_dir_all(folder).unwrap();
    }
}
