# Bugs

What is broken, a line or two each, newest last. Fixed apart from level work;
an entry goes when its fix lands. What is yet to be built is in [TODO.md](TODO.md).

- **Platforms flying over water stir it.** In the Cavalcade, water splashes under them where they dip in the bends. `WaveBodyCoupler::update` takes a body's width for its height.
- **Black spots on bushes.** Seen in the Cavalcade.
- **A rare crash in the Cavalcade:** "comparison function does not correctly implement a total order", once in some thirty headless runs. Perhaps a particle at no real place (NaN), in the sort in `particles/renderer.rs`.
- **Legs drag running up a steep bank.** In the Banquet, up the incline the roller comes down: at least one leg usually drags.
- **Breaking is unpredictable.** It seems one spiky frame can snap a thing; the impact should probably be summed over time. Seen on the Banquet's peach.
- **High CPU ms in the Cavalcade.** Needs a profile to say why.
- **An outcrop collides as hulls in the Banquet.** The log warns that its surface "could not be divided" (`app/spawnables/outcrop/laid`).
- **A blow that tips a thing reads too hard.** `physics/hit` multiplies the fastest corner's speed by the mass at the patch's centre: a jump off a mussel's rim read 3.9 m/s for a true 0.8.
- **Archimedes' balance beam doesn't fall far enough on Linux.** The test `it_falls_when_a_column_goes` fails on Armadillo and passes on the Mac: the beam ends 1.58 m up, where the limit is 1.5.
