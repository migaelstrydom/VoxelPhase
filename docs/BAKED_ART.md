# Baked art: the slow steps of making looks, kept on disk

Status: built, 2026-12-27.

Every launch used to make every look again. Now a tool, `bake`, keeps the
slow steps on disk, and the game takes them from there.

```text
  Sculpture ──▶ carve: every shape at its finest, tinted ──▶ hash
                                                              │
  drawn triangles, tolerance, limits ─────────────────────▶ hash
                                                              ▼
                                   <cache>/v<VERSION>/<step>-<hash>
                                     ├─ there ──▶ read
                                     └─ not ────▶ simplify, measure, see; or fit
                                                  (saved only by `bake`)
```

## Working with it

1. **After changing how something looks, run `bake`** on the levels it is in.
   Forgetting costs a slow launch and nothing else.
2. **After changing the code that works on what is carved**, raise
   `baked::VERSION` and run `bake`. The list of that code is on `VERSION`
   itself (`src/baked/store.rs`). Forgetting this one leaves the old code's
   levels and fits in use. If in doubt: bake before the change, and after it
   `bake --check` says whether anything kept differs from what the code makes
   now, and how much there was nothing kept to compare with.

The game logs how many levels and fits it had to make itself, if any: once
when a level is prepared (`src/level/prepared.rs`), and once when its objects
are spawned, for the rocks and menhirs, whose looks wait for the ground they
stand on. `level_viewer`, `character_viewer` and `render_perf` read what is
kept too. The tools that
judge art (`level_pops`, `visual_bench`, `level_check`, `fit_probe`) and every
test make it afresh, so none of them passes on old work.

## Decisions

- **Found by what it was made from, not by name.** The key is a hash of the
  carved meshes, or of the triangles a fit is made to. A changed look is
  another key, so it cannot be drawn stale, whoever changed it and through
  whatever shared shape. Names would also have to say everything a look is
  made from, and some of today's cache keys do not: a stone block's rounds
  its corners to the millimetre and sculpts the exact ones. Descriptions
  cannot be hashed instead, as many hold closures.
- **The game never saves.** Filling is the tool's work, not a launch's.
- **One folder for every worktree and session**, in the system's place for
  caches (`~/Library/Caches/voxel_phase/baked_art`, or under
  `$XDG_CACHE_HOME` or `~/.cache`), or where `VP_BAKED_ART` says. Different
  art has different keys, so sessions cannot disturb one another. Not in the
  repository, which is synced between machines.
- **What goes in the key is derived** (serde, written by `postcard`), so a
  field added to a fitter, a tolerance or a carving is in it from the start,
  with no list to keep up.
- **A file is written whole or not at all**, and carries a hash of itself. One
  that is damaged counts as not there.
- **Nothing is pruned.** What changed looks leave behind stays until the
  folder is deleted, which is always safe.
- **The levels are made by a function of the carving alone**
  (`Carving::levels`), so nothing can enter them that the key does not see.

## What it gives

The intro on Armadillo (4 cores, release, `level_viewer`, two runs each):

| | Before | Baked |
|---|---|---|
| Whole run, to a picture | 90 to 94 s | 51 to 54 s |
| Sculpting looks | 64 to 69 s | 27 to 28 s |

Baking all 61 levels from nothing took 4.5 minutes there, beside a build, and
114 MB.

On the Mac (M1 Pro, release, `level_viewer`, whole run to a picture; two or
three runs each, 2026-12-28), with every picture byte-identical:

| | Before | Baked | of which sculpting |
|---|---|---|---|
| `intro` | 21.3 s | 11.7 s | 13.9 → 4.5 s |
| `test_arena` | 15.8 s | 6.4 s | 12.9 → 3.8 s |
| `cavalcade` | 21.0 s | 11.4 s | 17.6 → 8.1 s |

Baking all 63 levels from nothing took 68 s there, and 128 MB.

Both tables are from when the sculpting ran alone. It now runs beside the
painting, the terrain and the water, so its time is no longer a share of the
whole run. That took the baked `intro` from 11.5 to 9.1 s, `test_arena` from
6.8 to 5.5 s and `cavalcade` from 11.5 to 11.2 s (medians of three, the same
Mac and day).

Reading all 239 things the intro keeps takes 0.4 s, summed over threads, and 47 MB of
disk. All 218 sculptures read back were bit-identical to those the code before
this made.

What is left of the sculpting is carving, which is made at every launch
because the key is made from it. The tables above are from before it was made
cheaper, in two ways that leave every mesh as it was:

- Clay asks, at each place, only the lumps and cuts that count there, and
  samples only near the surface (`Clay::near`, `src/shape/clay/`). Sculpting
  every look of `intro`, one after another, went from 39 to 18 s of processor
  time, and `cavalcade`'s from 45 to 25.5 s.
- Outcrops are cut into their tiles on every core, and the edges round a cut
  are found by place (`src/tiling/`, `src/model/slice.rs`). The slowest, in
  `cavalcade`, went from 5.1 to 0.9 s.

These are single runs on a busy Mac. What they take off a whole start has not
been measured; it is less, as the sculpting runs beside the other work.

## Not built

- **A pack to ship**: whole looks by name, carving skipped too, loaded only by
  the build it was made for. For when there is a build to share.
- **Art-making code taken out of the game**: every spawnable split into recipe,
  bake and spawn, over three crates. It gains little speed over a pack, and
  cannot be complete, since pieces cut in play are sculpted in play. The full
  design, with worked cases and a review's findings, is in this file's history
  (`66ecb270`).
