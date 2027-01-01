# Voxel Phase

[![CI](https://github.com/migaelstrydom/VoxelPhase/actions/workflows/ci.yml/badge.svg)](https://github.com/migaelstrydom/VoxelPhase/actions/workflows/ci.yml)

A 3D game engine in Rust and Vulkan, built around destructible voxel terrain. It
has its own rigid-body physics engine, procedural character animation, water
simulated as a hydrological network, fracturing glass and ice, and fire that
spreads and burns what it touches to ash.

![The test arena: the player in front of a stone arch, a temple, a wall of ice blocks knocked down, and an igloo](VoxelPhase.png)

It is an experimental engine, not a finished game: some systems are more
finished than others, and several have been verified through the headless tools
below rather than played by hand.

It is developed on macOS through MoltenVK, and also runs on Linux: it has been
played on Ubuntu 24.04 with an NVIDIA GTX 760 (driver 470, Vulkan 1.2). Windows
has not been tried.

## Building

You need:

- **Rust**, stable, via [rustup](https://rustup.rs).
- **glslc and the Vulkan loader.** The build compiles the GLSL shaders with
  `glslc`. On macOS both come with the Vulkan SDK, from
  [LunarG](https://vulkan.lunarg.com/sdk/home), and so does MoltenVK, which the
  game runs on. On Linux they are packages, and the driver is the GPU's own.

### Linux

On Ubuntu 24.04:

```bash
sudo apt-get install glslc libvulkan-dev
sudo apt-get install vulkan-validationlayers   # debug builds load it
cargo run --release
```

On a slow machine the window stays unpainted while a big level loads (a minute
and a half for the test arena on four 2014 cores), and the desktop may offer to
close it. `levels/test_empty_small.level.ron` loads at once.

### macOS

The simplest setup is to source the SDK's environment script in the shell you
build and run from:

```bash
source ~/VulkanSDK/<version>/setup-env.sh
cargo run --release
```

That sets `VULKAN_SDK`, which is where the build looks for `glslc`, and puts the
loader and MoltenVK where the game finds them at runtime. `glslc` can also be
put on `PATH`, or named directly with `GLSLC=/path/to/glslc`.

To avoid sourcing the script every time, put the same variables in a
machine-local `.cargo/config.toml`:

```toml
[env]
VULKAN_SDK = "/Users/you/VulkanSDK/<version>/macOS"
DYLD_FALLBACK_LIBRARY_PATH = "/Users/you/VulkanSDK/<version>/macOS/lib"
VK_ICD_FILENAMES = "/Users/you/VulkanSDK/<version>/macOS/share/vulkan/icd.d/MoltenVK_icd.json"
VK_LAYER_PATH = "/Users/you/VulkanSDK/<version>/macOS/share/vulkan/explicit_layer.d"
```

## Running

```bash
cargo run --release                                   # levels/test_arena.level.ron
cargo run --release -- levels/wrecking_yard.level.ron # any level in levels/
```

| Input | Action |
|---|---|
| W A S D / arrow keys | Move |
| Mouse | Look |
| Space | Jump |
| Left Shift | Sprint |
| Left Ctrl | Crouch |
| E / Q | Zoom in / out |
| Left mouse | Throw a grenade, or what is held |
| Right mouse (hold) | Aim, or grab an object |
| R | Restart the room |
| Esc | Release the mouse; again to quit |
| F3 | Print the debug log (physics, render and system timings) to stdout |

### Gamepad

On macOS a gamepad plays too, by cable or Bluetooth, and can be connected while
the game runs. To pair a DualSense, hold its create and PS buttons until the
light flashes, then connect it in System Settings → Bluetooth.

| DualSense | Action |
|---|---|
| Left stick | Move; part-way over walks slower |
| Right stick | Look |
| Cross | Jump |
| L1 | Sprint |
| R1 or circle | Crouch |
| L2 (hold) | Aim, or grab an object |
| R2 | Throw a grenade, or what is held |
| D-pad up / down | Zoom in / out |
| Options | Restart the room |

## Tools

Most subsystems have a headless tool for looking at or measuring them without
playing. Their options are documented at the top of each source file in
`src/bin/`.

| Binary | What it is for |
|---|---|
| `level_check` | Validates a level offline and exports an SVG schematic |
| `level_viewer` | Renders a level to a PNG contact sheet |
| `visual_bench` | Renders material and prop scenes to a PNG contact sheet |
| `bench_viewer` | Physics test scenarios in a window |
| `anim_viewer` | Character gait, measured and drawn as a filmstrip |
| `character_viewer` | The real game, headless, with a scripted player |
| `water_viewer` | Scripted water scenarios, measured and drawn |
| `physics_perf`, `terrain_perf`, `render_perf`, `water_perf` | Where a frame's time goes |

```bash
cargo run --bin level_viewer -- levels/subsidence.level.ron
cargo run --release --bin physics_perf
```

## Tests

```bash
cargo test                                         # unit tests
cargo test --release --features bench_harness      # plus the physics scenarios
```

## Layout

The design notes behind most subsystems are in [`docs/`](docs).

| Path | Contents |
|---|---|
| `src/physics/` | Rigid bodies, narrowphase, constraint solver, CCD |
| `src/terrain/` | Sparse voxel octree, marching-cubes meshing, destruction |
| `src/water/` | Hydrology: basins, reaches and falls, solved as a network |
| `src/animation/` | Procedural humanoid animation and foot placement |
| `src/rendering/` | Vulkan renderer, post-processing, profiling |
| `src/app/` | ECS wiring and the library of spawnable objects |
| `shader/` | GLSL, compiled to SPIR-V by `build.rs` |
| `levels/` | Levels, in RON |

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option.

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall be
dual licensed as above, without any additional terms or conditions.

The JetBrains Mono font in `assets/fonts/` is licensed separately under the SIL
Open Font License 1.1; see [`assets/fonts/OFL.txt`](assets/fonts/OFL.txt).
