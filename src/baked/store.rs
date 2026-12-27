//! The folder baked art is kept in: a file for each thing made, named for
//! the step that made it and a hash of what it was made from.

use std::fs;
use std::hash::{DefaultHasher, Hasher};
use std::io;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::OnceLock;

use super::words::{Reader, Words};

/// Raise it by one, and run `bake`, after a change to the code that works on
/// what is already carved: `crates/mesh_simplify`; in `sculpture/`,
/// everything but the shapes' placing, tints and splits; the measuring in
/// `shape/measure`; the fitter, the reducer and the gauge in `fit/`, and the
/// hulls they build; and how anything is written as [`Words`]. A change to a
/// look needs nothing: other meshes have other keys. `bake --check` says
/// whether what is kept is still what the code makes.
pub const VERSION: u32 = 1;

/// Names the folder to keep art in, where the system's own for caches will
/// not do.
const FOLDER_VARIABLE: &str = "VP_BAKED_ART";

/// What a program does with the art kept.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Use {
    /// Takes what is there and makes the rest, saving nothing.
    Read,
    /// Takes what is there, makes the rest and saves it.
    Fill,
    /// Makes everything, and reports what is there and differs.
    Check,
}

/// What the run has asked for so far.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BakedTally {
    /// Found on disk.
    pub found: u64,
    /// Not there, and made.
    pub made: u64,
    /// Made, and could not be saved.
    pub unsaved: u64,
    /// There, and not what is made now ([`Use::Check`]).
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
pub fn open(usage: Use) -> Option<&'static Path> {
    let Some(folder) = folder() else {
        log::warn!("no folder for caches: baked art is not used");
        return None;
    };
    let folder = folder.join(format!("v{VERSION}"));
    assert!(
        STORE.set(Store::new(folder, usage)).is_ok(),
        "baked art is opened once"
    );
    STORE.get().map(|store| store.folder.as_path())
}

/// What `make` makes from what `input` writes, by the step called `step`:
/// taken from disk if it is kept there. `input` must write everything the
/// outcome depends on but the code itself ([`VERSION`]).
pub fn kept<T: Words>(
    step: &str,
    input: impl FnOnce(&mut Vec<u32>),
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
    usage: Use,
    found: AtomicU64,
    made: AtomicU64,
    unsaved: AtomicU64,
    differing: AtomicU64,
}

impl Store {
    fn new(folder: PathBuf, usage: Use) -> Self {
        Self {
            folder,
            usage,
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

    fn kept<T: Words>(
        &self,
        step: &str,
        input: impl FnOnce(&mut Vec<u32>),
        make: impl FnOnce() -> T,
    ) -> T {
        let mut words = Vec::new();
        input(&mut words);
        let file = self
            .folder
            .join(format!("{step}-{:016x}-{:x}", hash(&words), words.len()));
        drop(words);

        let there = load(&file);
        if self.usage != Use::Check {
            if let Some(kept) = there.as_deref().and_then(read_whole) {
                self.found.fetch_add(1, Ordering::Relaxed);
                return kept;
            }
        }
        let made = make();
        match (self.usage, there) {
            (Use::Check, Some(there)) => {
                self.found.fetch_add(1, Ordering::Relaxed);
                if there != written(&made) {
                    self.differing.fetch_add(1, Ordering::Relaxed);
                    log::warn!("{} is not what is made now", file.display());
                }
            }
            (usage, _) => {
                self.made.fetch_add(1, Ordering::Relaxed);
                if usage == Use::Fill {
                    if let Err(error) = save(&file, &written(&made)) {
                        self.unsaved.fetch_add(1, Ordering::Relaxed);
                        log::error!("{} could not be saved: {error}", file.display());
                    }
                }
            }
        }
        made
    }
}

fn written(thing: &impl Words) -> Vec<u32> {
    let mut words = Vec::new();
    thing.write(&mut words);
    words
}

/// What `words` say, if they say it and nothing more.
fn read_whole<T: Words>(words: &[u32]) -> Option<T> {
    let mut reader = Reader::new(words);
    let read = T::read(&mut reader)?;
    reader.is_done().then_some(read)
}

fn hash(words: &[u32]) -> u64 {
    let mut hasher = DefaultHasher::new();
    for &word in words {
        hasher.write_u32(word);
    }
    hasher.finish()
}

/// The words in `file`; `None` if it is not there, or damaged: they follow
/// their own hash.
fn load(file: &Path) -> Option<Vec<u32>> {
    let bytes = fs::read(file).ok()?;
    let (sum, words) = bytes.split_first_chunk::<8>()?;
    if words.len() % 4 != 0 {
        return None;
    }
    let words: Vec<u32> = words
        .chunks_exact(4)
        .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        .collect();
    (hash(&words) == u64::from_le_bytes(*sum)).then_some(words)
}

/// Writes `words` to `file`, whole or not at all: another program may be
/// reading or writing the same one.
fn save(file: &Path, words: &[u32]) -> io::Result<()> {
    static WRITTEN: AtomicU64 = AtomicU64::new(0);
    let mut bytes = Vec::with_capacity(8 + 4 * words.len());
    bytes.extend(hash(words).to_le_bytes());
    bytes.extend(words.iter().flat_map(|word| word.to_le_bytes()));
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
        let given = store.kept(
            "step",
            |words| input.write(words),
            || {
                made = true;
                vec![outcome; 3]
            },
        );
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
            ask(&Store::new(folder.clone(), Use::Fill), 1, 0.1),
            (vec![0.1; 3], true)
        );
        let reading = Store::new(folder.clone(), Use::Read);
        assert_eq!(ask(&reading, 1, 9.0), (vec![0.1; 3], false));
        assert_eq!(ask(&reading, 2, 9.0), (vec![9.0; 3], true));
        let tally = reading.tally();
        assert_eq!((tally.found, tally.made), (1, 1));
        fs::remove_dir_all(folder).unwrap();
    }

    #[test]
    fn reading_saves_nothing() {
        let folder = empty_folder("reading");
        ask(&Store::new(folder.clone(), Use::Read), 1, 0.1);
        assert!(!folder.exists());
    }

    #[test]
    fn a_damaged_file_is_made_again() {
        let folder = empty_folder("damaged");
        let filling = Store::new(folder.clone(), Use::Fill);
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
    fn checking_finds_what_is_made_otherwise_now() {
        let folder = empty_folder("checking");
        ask(&Store::new(folder.clone(), Use::Fill), 1, 0.1);
        let checking = Store::new(folder.clone(), Use::Check);
        assert_eq!(ask(&checking, 1, 0.1), (vec![0.1; 3], true));
        assert_eq!(checking.tally().differing, 0);
        assert_eq!(ask(&checking, 1, 0.2), (vec![0.2; 3], true));
        assert_eq!(checking.tally().differing, 1);
        fs::remove_dir_all(folder).unwrap();
    }
}
