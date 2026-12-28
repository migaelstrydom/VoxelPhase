# Bugs

What is broken, a line or two each, newest last. Fixed apart from level work;
an entry goes when its fix lands. What is yet to be built is in [TODO.md](TODO.md).

- **A particle at no real place (NaN).** One crashed the Cavalcade once. It is now dropped, with a warning in the log that says which; what makes it is not known, and some 90 headless runs did not show it.
- **Legs drag running up a steep bank.** In the Banquet, up the incline the roller comes down: at least one leg usually drags.
- **An outcrop collides as hulls in the Banquet.** The log warns that its surface "could not be divided" (`app/spawnables/outcrop/laid`).
- **Archimedes' balance beam doesn't fall far enough on Linux.** The test `it_falls_when_a_column_goes` fails on Armadillo and passes on the Mac: the beam ends 1.58 m up, where the limit is 1.5.
- **A running jump falls short of its target.** The target is 8.75 m/s, but the body gets no push in the air, so it never reaches it; `level_check` judges jumps by the target.
