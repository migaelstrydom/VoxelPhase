# Bugs

What is broken, a line or two each, newest last. Fixed apart from level work;
an entry goes when its fix lands. What is yet to be built is in [TODO.md](TODO.md).

- **A particle at no real place (NaN).** One crashed the Cavalcade once. It is now dropped, with a warning in the log that says which; what makes it is not known, and some 90 headless runs did not show it.
- **A turned body pushed against a stop rests a degree or two off square.** A contact within the margin is stopped outright, before the faces meet; letting it close fails ten physics tests.
