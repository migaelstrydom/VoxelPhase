# Bugs

What is broken, a line or two each, newest last. Fixed apart from level work;
an entry goes when its fix lands. What is yet to be built is in [TODO.md](TODO.md).

- **A particle at no real place (NaN).** One crashed the Cavalcade once. It is now dropped, with a warning in the log that says which; what makes it is not known, and some 90 headless runs did not show it.
- **A light outline round things seen against water.** Seen round a jar on the shore, only where the water behind it is in the sun. Likely cause, read from the code and not yet tested: a pixel on the edge averages the jar with the bright bed behind it, but keeps one sample's depth (`SAMPLE_ZERO` in `rendering/pipeline.rs`); where that is the jar's, no water is drawn over the bed's share.
