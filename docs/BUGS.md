# Bugs

What is broken, a line or two each, newest last. Fixed apart from level work;
an entry goes when its fix lands. What is yet to be built is in [TODO.md](TODO.md).

- **Platforms flying over water stir it.** In the Cavalcade, water splashes under them where they dip in the bends. `WaveBodyCoupler::update` takes a body's width for its height.
- **Enemies go over edges.** Nothing in `creature/brain.rs` looks for a drop. The bell-carrier should go on doing it: that is how it is beaten.
- **The mussel's bite does nothing.** It takes hit points, which the player no longer has.
- **Black spots on bushes.** Seen in the Cavalcade.
- **A rare crash in the Cavalcade:** "comparison function does not correctly implement a total order", once in some thirty headless runs. Perhaps a particle at no real place (NaN), in the sort in `particles/renderer.rs`.
- **Legs drag running up a steep bank.** In the Banquet, up the incline the roller comes down: at least one leg usually drags.
- **Breaking is unpredictable.** It seems one spiky frame can snap a thing; the impact should probably be summed over time. Seen on the Banquet's peach.
- **High CPU ms in the Cavalcade.** Needs a profile to say why.
- **An egg walker spins where it cannot fit.** In the Banquet, chasing the player into a space too low for it (`debug_snapshots/snapshot-1798389487728`).
- **An outcrop collides as hulls in the Banquet.** The log warns that its surface "could not be divided" (`app/spawnables/outcrop/laid`).
