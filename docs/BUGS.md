# Bugs

What is broken, a line or two each, newest last. Fixed apart from level work;
an entry goes when its fix lands. What is yet to be built is in [TODO.md](TODO.md).

- **A particle at no real place (NaN).** One crashed the Cavalcade once. It is now dropped, with a warning in the log that says which; what makes it is not known, and some 90 headless runs did not show it.
- **A turned body pushed against a stop rests a degree or two off square.** A contact within the margin is stopped outright, before the faces meet; letting it close fails ten physics tests.
- **What a blast throws at something it all but touches is taken to have stood still.** `burst/system.rs` and `foliage/systems.rs` keep the speed of the frame before (`last_velocity`): a fruit's or jar's pieces then fly as if it had been at rest, and a clump sheds too few leaves. `RigidBody::set_out_velocity` is the speed to read.
- **Water runs at over 20 m/s through a slot a few centimetres high.** Where a blast leaves a face between two cells open by 5 to 7 cm under a deep pool, the discharge over it can be more than the head there could drive: 25 m/s under 13 m of water, which could drive 16. `water_fuzz` reports it in about one seed in a hundred; the slot is too thin to see.
- **Who hangs from the floating shell is struck dead.** A swimmer beside a shell held up in High Water's flume caught hold of a ledge there and at once took a deadly blow (12 m/s), nothing near them moving faster than 3. Seen once in 268 scripted rides, the only one of them with a hang in it.
- **A fast hit is recorded short of what it struck.** A grenade's contact point lay 11 cm before the surface at 6.6 m/s and 23 cm at 13 m/s (`PhysicsWorld::hits`), so its blast begins that much short.
- **A blast's first frame runs over where voxels are fine.** In the Fire Garden (0.25 m) `ExplosionSystem` takes 13 to 17 ms in the frame it carves (`render_perf --level levels/fire_garden.level.ron --at -9.5,37 --worst 300`), and that whole frame's simulation 19; the Cavalcade and the intro (0.5 m) are fine. What is left: [R8](terrain_rubble/ISSUES.md#r8).
