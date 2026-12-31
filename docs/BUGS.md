# Bugs

What is broken, a line or two each, newest last. Fixed apart from level work;
an entry goes when its fix lands. What is yet to be built is in [TODO.md](TODO.md).

- **A particle at no real place (NaN).** One crashed the Cavalcade once. It is now dropped, with a warning in the log that says which; what makes it is not known, and some 90 headless runs did not show it.
- **A turned body pushed against a stop rests a degree or two off square.** A contact within the margin is stopped outright, before the faces meet; letting it close fails ten physics tests.
- **What a blast throws at something it all but touches is taken to have stood still.** `burst/system.rs` and `foliage/systems.rs` keep the speed of the frame before (`last_velocity`): a fruit's or jar's pieces then fly as if it had been at rest, and a clump sheds too few leaves. `RigidBody::set_out_velocity` is the speed to read.
- **A jet that stops under a full roof comes down as a column.** Water bursting out of a tunnel into a cell full to its roof stays in the air, and when the jet stops its last 3 to 7 m³ are set down in a step (`set_down`, `falls/coming_down.rs`), some 30 m deep on one open cell. `water_fuzz` reports it as water at over 20 m/s, in about one seed in a hundred.
