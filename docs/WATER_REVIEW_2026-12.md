# Water review, December 2026

A review of the water code as of d681e2a9: `src/water/`, `src/rendering/water/`, the
water's shaders, its systems and its tools, about 18,000 lines without tests.

The findings were then fixed on this branch in the order of section 10, which says what was
done and what was left. A finding that is fixed ends with a line that says how; the rest of its
text is as the review found it.

**How to read it**

- **✔** means that the finding was seen by running the code or measured, or, for the
  findings on code quality, checked by hand. Anything unmarked is from reading only.
- **☑** means that it is fixed.
- `file:line` references are as of d681e2a9 and will drift.
- D, F, B, P and Q number the findings on the drawing, the simulation, bodies and
  tools, performance and quality.
- The probes, a patch with every prototype, the raw results and the photographs are in
  `scratch/water-review/` (not in git), with a read-me.

## 1. Summary

**What you see in fast water is real.** It has five causes, four in the drawing or in how a
blast is taken in and one in the simulation, and each can be seen with one command:

- **Holes in a torrent (D1).** Where four squares of water meet, the mesher decides which
  belong together by sorting their heights. A ledge beside a current can then part two
  squares whose water runs straight from one to the other, and nothing covers the hole.
  With four grenades at the intro's lake 29 % of frames show one over 5 cm, up to 2.3 m
  tall, half of them for less than a tenth of a second. A 90-line prototype that follows
  the edges instead of the heights brings that to 4 %.
- **Holes and torn tongues in a waterfall (D2).** A trickle that hides 60 % of what is
  behind it removes the fall behind it altogether, so the ground shows through. Raising
  that one number to 97 % takes both away.
- **Falls that come away from their water (D4).** The surface rides the ripples and the top
  of its fall does not, so at a rippled lip they part by up to 10 cm, in levels left alone
  too; and water bursting from a hole it does not fill gets no surface, so the sheet
  behind it ends in the air.
- **A piece missing from a waterfall (F2).** A grenade near a fall takes part of it off in
  one frame, cut along a straight vertical line, and it grows back from the top in about a
  second. The white water round it goes too, in 8 m squares.
- **A stream that heaves by itself (F1).** Room w4's stream, left alone, grows waves after
  40 s, up to 60 cm in 1 m of water, and they never stop. The solver's own smoothing feeds
  them: it lends a thin fast film's speed to all the deep water beside it, which makes
  momentum out of nothing. With one line changed the stream lies still, the deep currents
  it drove are gone, and cavalcade, which never goes quiet today, falls asleep.

**The seams between squares have one root.** Every square works out its own corners and
trusts that its neighbours come to the same numbers. They do not along shores (D3), where
the pieces part by millimetres to centimetres with every wave and wherever the water
slopes, with no blast needed; nor along the 8 m grid (D5), by under a millimetre, in every
frame. Laying each corner once, shared, would rule both out.

**They were hard to catch because nothing looks for them (D6).** Every check skips the
frames on which they happen, and the audit asks whether water is drawn where there is
none, never the other way round.

**About a third of the water's CPU time can go without splitting the simulation.** On
island_sea and water_park the water takes 7 ms a frame. Reading the drawn surfaces again
costs about as much of that as the solver, on one thread; on six it falls from 2.3 to
0.5 ms, and nothing in the simulation changes. With four small savings that leave the
water as it is, 7 ms becomes 4.3 to 5. The solver's largest pass can go to threads as
well, before any split, and what then needs the split is worth about 1 ms (P1, P2).

**For the split itself the code is not ready.** Three of the solver's five phases write
into their neighbours' cells, and one unit test guards the solver. Section 7 has the
steps, in order; none is large.

| | Finding | Seen as | Effort |
|---|---|---|---|
| D1 ✔ ☑ | A third cell parts two squares that are one water | holes in fast water | medium; prototype |
| D2 ✔ ☑ | A thin fall removes the fall behind it | holes and torn tongues in falls | one number, then check the GPU |
| D3 ✔ ☑ | Shore pieces laid by two squares do not meet | bright lines along shores | medium; prototype |
| D4 ✔ ☑ | Falls come away from the water they leave | slits at lips, sheets ending in the air | small; prototypes |
| D5 ✔ ☑ | Chunks lay shared corners from different moments | seams on the 8 m grid | small; prototype |
| D6 ✔ ☑ | No check looks for holes | the above going unseen | small; probes exist |
| D9 ✔ ☑ | Water in a full hole keeps its old shape | wrong surfaces in tunnels; not seen in a picture | two lines |
| F1 ✔ ☑ | The solver's smoothing makes momentum from nothing | a stream that heaves and never stops; currents in still, deep water | one line; tried |
| F2 ✔ ☑ | A blast drops falls and wipes foam | a piece of a waterfall gone for a second | small |
| F3 ✔ ☑ | The water depends on the frame rate | other levels and less foam at 120 fps and in slow motion | one line; tried |
| F4, F5 ✔ ☑ | Sleeping chunks go out of step, or flap | steps of up to 16 mm; cost | small |
| F6 ✔ ☑ | A pump fills a pocket past its roof | none in a shipped level yet | small |
| B1 ✔ ☑ | A block's splash goes past its cap | spikes that strobe | one line; prototype |
| B2 ✔ ☑ | Bobbing and wakes act per frame | floats hang instead of bobbing | small, then a play test |
| B4 ✔ ☑ | Water wakes bodies it does not touch | nothing over the sea ever rests | small; tried |
| P1 ✔ ☑ | Work that could go to threads today runs on one | 2 to 3 ms a frame on the heavy levels | small |
| P2 ✔ ☑ | The same things worked out several times | 6 to 12 % of the water's time | small; prototypes |
| P3 ✔ ☑ | The sea never sleeps | 9 to 22 % on the heavy levels | medium; a choice |
| Q1–Q4 ✔ ☑ | One rule in three places; a shared blackboard | what the bugs come from | medium |


## 2. Correctness: what is drawn

**The seams have one root.** Each square of water works out its own four corners
(`corner`, `field_mesher.rs:229`), so a corner is worked out up to four times, and skirts
and lips lay the same places again. The mesh is whole only where all of them come to the
same number, which is what several of the fixes since November have been about. D1, D3 and
D5 are the ways they still differ. The fix for each is given below, but the one that rules
them all out is to **lay each corner once** per body of water, in a table the squares,
skirts and lips of a chunk share, and to read a border's corners from one snapshot.
It would also halve the mesh: island_sea is drawn from 162,000 vertices, of which 85,000
differ.

### D1 ✔ ☑ Holes in fast water: a third cell parts two squares whose water runs straight across

**Where the tall holes in rapidly running water come from.** Where four cells
meet, `gather` (`field_sources.rs:303`) sorts their surfaces by height and starts
a new sheet wherever one stands enough above the next, and on a high enough
floor, to fall to it. The test is right for the two cells it compares, but those
are neighbours in height, not in space. A cell on a ledge can come between two
cells that are one body of water:

```text
   water level (floor)             sorted:  A 15.3 | C 17.1, on a ledge at 17.0 | B 17.4
   ┌───────────┬───────────┐
   │ C  17.1   │ B  17.4   │       A to C: C's floor stands over A's water, so a fall. Parted.
   │   (17.0)  │   (15.3)  │       C to B: 0.3 m apart, so one sheet.
   ├───────────●───────────┤
   │ D         │ A  15.3   │       B is lifted away from A at ●, although B's water
   │           │   (14.0)  │       runs into A over their shared edge at 2 m²/s.
   └───────────┴───────────┘
```

The simulation has no fall between A and B, so there is no curtain there either,
and the player looks through a wedge up to half a metre wide and as tall as the
step. A tall one is a hole in the torrent; a low one looks like a slit along one
square, open at one end and closed at the other. It takes a ledge beside a current,
which is what a fresh crater gives.

The same disagreement also goes the other way: the field has water falling over an
edge, and the corners stay joined, so the surface is drawn as one slanted sheet
through the air behind the curtain.

A probe that walks every shared edge of the drawn mesh, each frame, as the game would
have it on screen, and measures what neither a curtain nor the ground covers (16 s at
60 fps; "fixed" is a prototype, below):

| Scene | Frames with a hole over 5 cm, now | fixed | Hole area a frame, now | fixed | Tallest, now | fixed | Frames with a slanted sheet, now | fixed |
|---|---|---|---|---|---|---|---|---|
| intro, four grenades at the lake's lip | 29 % | 4 % | 0.044 m² | 0.004 | 2.26 m | 0.28 | 56 % | 22 % |
| room w1, one grenade | 48 % | 5 % | 0.408 m² | 0.005 | 1.65 m | 1.55, one frame | 16 % | 1 % |
| water_park, two grenades at the dam | 23 % | 1 % | 0.060 m² | 0.002 | 2.61 m | 0.52 | 11 % | 1 % |
| water_viewer `dam_break` | 9 % | 4 % | 0.024 m² | 0.003 | 2.81 m | 0.63 | 12 % | 1 % |
| water_viewer `grenade_spam` | 13 % | 5 % | 0.022 m² | 0.006 | 2.40 m | 0.52 | – | – |
| `steep_chute`, `river_blast`, `cliff_fall` | 0 % | 0 % | 0 | 0 | – | – | – | – |

The probe takes an edge with a curtain on it for covered, so it sees none of D2 and D4.

Most holes last 2 to 30 frames, which is why they are hard to catch: at the intro's
breach 17 of 110 lasted one frame, 37 two to five, 49 six to thirty, and 7 longer.

**See one.** Slits right across the stream at the intro's breach, open for two and a half
seconds; with the prototype the same moment is unbroken water. (On the Mac, with the
Vulkan environment from CLAUDE.md.)

```bash
target/quick/level_viewer levels/intro.level.ron --blast 10.5,18,-120 --blast 12,16.8,-120 \
  --blast 13.5,15.4,-120 --blast 11,16,-120 --run 9.5 --eye 12.9,17.4,-119.8 \
  --look 10.8,16.6,-120.2 --width 1200 --height 750 --out /tmp/breach.png
```

**Fix.** Ask the edges, not the heights. A corner's group is the cells reached
from the cell being drawn across shared edges that no water falls over, and the
field already holds the list of falls. The prototype (about 90 lines) parts an
edge if the field has a fall there, or if nothing runs across it and the drawn
levels would fall. What it leaves is films a centimetre deep or less trickling
over ledges, too slow for the field to make a fall of (D7).

**☑ Fixed**, with D3, D4, D5, D8 and D9, by laying the surface out afresh
(`src/rendering/water/README.md`, "The field"). Everything it shows is read from one
snapshot of the field (`water::drawn`), which also says across which faces the water runs
on: unless a fall flies over the face, one side stands well over the other's roof, or
next to nothing runs down a step. The cells round a corner joined across such faces are
one water there, and lay the corner once.

The audit of D6, on every frame of water_viewer's 41 scenarios (the old surface judged by it as
it now stands):

| Scene | Standing open a frame, before | now | Edges a ripple would part, before | now |
|---|---|---|---|---|
| island_sea, left alone | 11.1 m² | 0.31 | 3,552 | 1 |
| water_park, two grenades at the dam | 16.2 m² | 0.12 | 2,759 | 2 |
| intro, four grenades at the lake's lip | 5.5 m² | 0.89 | 2,368 | 5 |
| room w1, one grenade | 0.90 m² | 0.28 | 225 | 0 |
| water_viewer `spring_rock` | 10.0 m² | 0.01 | 626 | 0 |
| water_viewer `dam_break` | 3.8 m² | 0.40 | 401 | 0 |
| water_viewer `grenade_spam` | 3.8 m² | 0.22 | 451 | 1 |
| all 41, added up | 88 m² | 4.1 | 17,406 | 16 |

What is left lies where a hole's broken rim and the water in it part, and at the ends of lips
beside a bank. Rooms w2 and w4 are in the sum too: a sink cut their water off short of the
room's edge, in a wall of water up to 1.4 m high, and now it runs off the edge and falls.

That let one thing through at first. Where nothing falls over an edge the surface ran on over it,
so a film a millimetre deep on a ledge was joined to the deep water under it through the next
square along, and the water was drawn climbing the rock: pale wedges beside the intro's breach.
What is left on a ledge when the rest has run off is now taken for what it is, and its column is
drawn as the shore of the water below (`drawn::cell::perched`, with a test). A shore over a step
also ends in the rock where most of its column is rock, not only the middle.

### D2 ✔ ☑ A thin fall cuts a hole in the fall behind it

Falls are blended in no particular order, so a depth pass goes first and marks where a
fall hides at least 60 % of what is behind it (`SHEET_SOLID`, `water.frag:71`,
`:547-553`). Everything behind that mark is then left out, other falls included, and the
40 % that still shows through shows the ground. So a trickle in front of a torrent cuts a
hole in it, with a hard edge where the trickle's cover passes 0.6. A breach throws
trickles in front of its main fall all the time. In the pictures from the Mac the holes
are up to 60 pixels wide from 4 m away.

```bash
target/quick/level_viewer levels/intro.level.ron --blast 10.5,18,-120 --blast 12,16.8,-120 \
  --blast 13.5,15.4,-120 --blast 11,16,-120 --run 3 --eye 14.8,18.4,-118 \
  --look 11,16.8,-120 --width 1200 --height 750 --out /tmp/fall.png
```

**Fix.** Raise the bar until a fall that hides another is really opaque. With 0.97 in place
of 0.6, and nothing else changed, the holes at 3 s turn into soft spray, and the torn
tongues that hang over the torrent at 2 s are gone. More falls are then shaded behind one
another, so check the GPU time of a close view. If half-clear falls then show in the wrong
order, which is what the bar was put in for (c4319c3b), sort the curtains by distance.

**☑ Fixed** by sorting, not by the bar: the depth pass is gone, and falls and jets are
blended the farthest first (`Sheet`, `far_to_near`), so every one of them shows through
those in front of it. Shading every layer cost 1.5 ms more in a close view of W1's breach
(gpu/water at 2400×1600: 11.3 ms before, 12.8 after). Falling water was paying for the
shore, the wind and the refraction of a surface, none of which it uses, so it now has a
fragment shader of its own (`fall.frag`): 8.7 ms, and `water.frag` no longer asks what it
is drawing.

### D3 ✔ ☑ The pieces of a shore do not meet

Water is carried out over the dry columns beside it, so that the ground cuts it and not
the lattice. Each dry column is laid in quarters by the wet squares nearest to them
(`skirt`, `field_mesher.rs:376-463`), and each square carries its own surface on flat
past its edge (`skirt_vertex` clamps to the square). Two things then keep the pieces
apart:

- **Where the water slopes**, two squares carry different heights to the same place. At
  water_park's dam, 2.5 s after two grenades, they stand 1 to 3 cm apart beside a column
  at the corner of the bank, for as long as the water runs:

  ```bash
  target/quick/level_viewer levels/water_park.level.ron --blast -49,8,40 --blast -49,6.5,40 \
    --run 2.5 --eye -46.8,9.6,40.6 --look -49.8,7.9,41.8 --width 1200 --height 750 --out /tmp/slit.png
  ```

- **Where there are waves**, the vertices halfway along a square's edge leave it. A
  quarter has one, and so has a lip (`lay_cell`, `:662`), but the square's own triangles
  run straight past it. `river.vert` lifts each vertex where it stands, so the two part,
  and the two owners' vertices, with different depths, are lifted differently as well.
  This needs no blast and no current: on island_sea, left alone, the lit sand shows
  through as a thin bright line that comes and goes with the swell.

  ```bash
  target/quick/level_viewer levels/island_sea.level.ron --run 14.8333 \
    --eye 38,0.9,9.5 --look 38,0,8 --width 1200 --height 750 --out /tmp/shore.png
  ```

A probe that compares every edge of every square and skirt with the piece on its other
side, and counts a gap only where at least 3 cm of water stands over the ground:

| Scene | Gaps over 5 mm a frame, now | laid once | over 2 cm, now | laid once |
|---|---|---|---|---|
| island_sea, left alone | 265 | 1 | 49 | 0.8 |
| water_park, left alone | 124 | 0.1 | 30 | 0 |
| water_park, two grenades at the dam | 133 | 1.7 | 37 | 1.5 |
| intro, four grenades at the lake's lip | 46 | 20 | 22 | 16 |

**Fix.** "Laid once" is a prototype of about 90 lines: a dry column is one piece, laid by
the first wet square round it from the column's own four corners, each as the water
touching it lays it. It takes the place of the quarters, their owners and
`skirt_vertex`, closes both views above, and costs fewer vertices. The breach needs more:
there a dry column often stands between two waters at different heights. The prototype
lays a slanted pane from one to the other; it wants a piece for each.

**☑ Fixed.** A dry column is laid by its own chunk, one piece for each water that washes it,
from the very vertices the water lays at its corners, and thins to nothing on the way
across. Where the middle of the column is rock at that height it goes just past the middle,
so it no longer comes out through the far side of a thin wall.

### D4 ✔ ☑ Where a fall leaves its water, the two come apart

Three ways, each seen in the pictures and counted by the probes:

- **Its top does not ride the ripples.** The surface is drawn with its chunk's ripples and
  the falls with none (`-1.0`, `renderer.rs:589`), so at a rippled lip the surface moves
  and the fall hung from it stays. In water_park, left alone, the fall hangs over 5 mm
  below its lip at 43 of 219 points along the lips in any one frame, over 2 cm at 18, and
  up to 9 cm; in island_sea at 14 of 69, and up to 10 cm. Seen level with the water, what
  lies behind shows in a long wedge between a pool and its fall:

  ```bash
  target/quick/level_viewer levels/water_park.level.ron --run 5.2167 \
    --eye 45.25,5.59,-28.23 --look 44.75,5.29,-26.63 --width 1200 --height 750 --out /tmp/lip.png
  ```

  Lifting each strand by the ripple where it left its lip closes the wedge (four lines in
  `river.vert` and the draw's constants). It is not enough where two chunks share a
  fall: each one's ripples end at its own edge, so the halves part by a thin slit. A
  strand's lift has to be worked out once, for both.
- **A jet's square has no surface**, because a jet "comes from the middle of the hole it
  fills" (`drawn` and `bursts`, `field_sources.rs:100-147`). But `leaving` makes a jet of any
  water with open water standing over the hole's roof behind it, whether or not it reaches
  the roof itself: it works that out (`pressed`, `falls.rs:1617`) and uses it only for
  `fills`. A second after the intro's breach the water at the mouth stands 0.6 m under its
  roof, so it has no surface, and the surface behind it stops in the air half a metre over
  the top of the jet. That is so in 28 % of the frames of the first 8 s. Letting only a
  jet that fills its hole go without a surface closes the gap (one line in the prototype,
  drawing only). A second later it leaves a small stray piece at the edge of the fall, so
  it wants a look at the rest of the breach before it lands.
- **A square lays its shore out over its own fall.** `beside` asks how far the ground below
  lies under the water (`field_mesher.rs:358-366`), not whether the field has a fall over
  that edge, so a column whose ground comes partly up to the water gets both, and the
  shore piece shows in front of the fall as a pale patch with straight edges. Seen on
  island_sea, left alone, along the lip at (16, 9.5, −5.25), and at the intro's breach
  after 6 s. water_park has about 100 such pieces in any one frame, island_sea 20 and the
  breach 19; I did not check how many of the rest can be seen. Asking the field instead
  (12 lines in the prototype) takes the patches away in both views.

**☑ Fixed**, all three. Falling water has vertices of its own, each with the point of the
surface it hangs from, and `fall.vert` lifts its top by the very function that lifts the
surface there (`river_lift.glsl`), from the surface's own ripple tile. Only water that fills
its hole goes without a surface. No shore is laid under a fall, nor past the end of its lip.
And where a lip is carried out past its cell, the open side of that stretch is closed by the
curtain's end.

### D5 ✔ ☑ Hairline seams along every 8 m chunk border, and a few inside chunks

A chunk whose water has moved draws its new depths at once, but tells its
neighbours only when a border cell has drifted a millimetre since it last told
them (`versions.rs:102-108`). In between, the two chunks lay their shared corners
from different numbers. This happens in every frame, wherever water moves:

| Scene | Border corners a frame over 0.1 mm apart, now | with the prototype |
|---|---|---|
| island_sea | 189 | 0 |
| water_park | 80 | 0 |
| intro, breached | 9 | 0 |

Where the water is deeper than about 4.5 cm the step stays under 1 mm: a faint
broken line that shimmers when the camera is close to the surface. In films
thinner than that, which the shader has all but faded out, it can reach 5 mm.

Inside a chunk the numbers are of one moment, but two squares can still pick different
waters where a column holds more than one (`round_corner` asks for the one nearest each
square's own level). At the intro's breach that lays one corner at 17.186 and 17.185 m,
seen on the Mac as a row of single light dots along the edge between them.

**Fix.** Draw a border cell at the depth its neighbours were last told, not its
newest one, so both sides read one number. The `passed` depths then become the
drawn ones and the second copy goes. The prototype is 15 lines in `versions.rs`
and costs no extra rebuilds.

**☑ Fixed** that way: a cell, or a fall, on a border stays in the snapshot as its neighbours
were told it is until it has moved by enough to tell them again.

### D6 ✔ ☑ Nothing looks for holes

Every check of the drawn water passes over the moments that go wrong:

- `audit.rs` asks whether water is drawn where there is none, never whether there
  is a hole where there is some.
- `water_fuzz` audits only on frames when no surface waits to be rebuilt
  (`water_fuzz.rs:182`).
- `refreshed_surfaces_match_fresh_builds` and `corners_laid_apart` skip any
  surface that is not up to date (`river_parts.rs:296`, `:448`).
- `neighbouring_surfaces_meet` looks only at chunk borders and only at the squares' own
  corners, never at a skirt or a lip; it allows 2.1 mm, and takes a gap over 0.25 m for a
  fall (`river_parts.rs:336`).
- `level_viewer` sets no rebuild budget (`viewer.rs:130`) and draws one moment, so it
  never shows a stale surface; `water_viewer` shows stale ones the game would not
  have (B6). Only `render_perf --snapshot` draws what the game would.

That is why these were so hard to catch in play. **Fix.** Make the probe a
permanent audit beside `audit.rs`, run by `water_fuzz` on every frame and by a
scenario test over the breaches above.

**☑ Fixed.** `rendering::water::gaps` walks every edge of the drawn surface that no second
triangle shares, reading triangles, falls' lips and the ground and nothing of how they were
laid, and `water_viewer <scenario|all> --seams` runs it over every frame of a scenario. As
the review found things, 34 of 41 scenarios show a hole of over 5 cm at some time, 28 of them
in more than half their frames, and island_sea, left alone, has 16 m² standing open in every
frame: most of it shores laid out over their own falls (D4). `water_fuzz` audits every frame
of its blasts, and two scenario tests hold the drawing to it: undisturbed water has no hole and
no loose edge on any frame, and five breaches stay under a limit.

### D7 ✔ ☑ Corners jump when their group changes

The grouping has no memory. The field holds on to a fall with a margin
(`HELD_STEP`) and for a while (`GRACE`, 0.15 s), but a corner regroups the moment
a drawn depth crosses a threshold, and its height jumps from the mean of one set of
cells to the mean of another. At the intro's breach 37 corners a second move more
than 10 cm in one frame; 29 of those are regroupings, and 5 go back within ten
frames, which reads as flicker. In room w1 it is 51 and 15 a second. Reading the
groups from the field's falls (D1) lends the drawing the field's margin and
brought these down to 23 and 30; the rest are cells turning wet or dry.

What is left after D1 is of the same kind: a film a centimetre deep on a ledge,
which the drawn depths call a fall and the field, with nothing to speak of running
over it, does not. The two need one rule (Q1).

*Since D1's fix the corners go by the field's falls, with its margin and its patience, and
a corner is weighed by depth, so a cell turning wet moves it by next to nothing.*

**☑ Settled** with D1. In the ten seconds after a blast 0.02 to 0.13 joins a frame part and join
again within a frame, in a whole level.

### D8 ✔ ☑ A flood over dry ground outruns the rebuild budget

`RiverParts` builds at most 8 surfaces a frame (`river_parts.rs:22`). On the
shipped levels, blasts included, no surface was ever behind for more than one
frame, so the budget is not behind the holes above. In water_viewer's `dam_break`,
where the flood spreads over open ground, 59 % of frames had surfaces waiting, 18
at most, up to 3 frames old. On average 7 squares a frame there were already wet
and still drawn as bank.

**☑ Fixed.** The budget is gone: every surface that moved is brought up to date in its frame,
on threads (P1).

### D9 ✔ ☑ Water in a full hole keeps the shape it had

Water that fills a hole to its roof is drawn at its head. When a head moves, `note_heads`
(`world.rs:236-276`) moves the version of the chunks round it, but `refresh` passes over
every corner whose cells' *depths* were not replaced (`field_sources.rs:554`). So nothing is
read again, and the surface is marked up to date in its old shape. Held against surfaces
built afresh from the same water, cavalcade, left alone, had a wrong one in 71 of 79
samples, up to 14 at once; room w1 after its blast in 776 of 2,199, by up to 13 cm in
height. Most of it lies under rock, and I have not seen it in a picture.

`refreshed_surfaces_match_fresh_builds` tests exactly this, on water_park and thin_ice, and
water_park has none. **Fix.** Where a head moves, mark the chunk's depths as replaced too
(about two lines, not tried), and add cavalcade and room w1 to that test.

**☑ Fixed** by not drawing it: such water has no surface, and the open water at either end is
carried out over it as over rock. What was kept in the field only to draw it is gone. Every
surface read again is now the one that would be built afresh, to the last bit, tested on
water_park, thin_ice, cavalcade and room w1 through a blast.

### D10 Smaller things in the shader and the versions

- ☑ Room w1's exit island is drawn with two surfaces 2 mm apart once the pit floods over it.
  The water under the slab is drawn at its head, which stands above the slab's top; the
  comment at `field_sources.rs:91-93` counts on rock to hide it. ✔ Faint flecks in a still.
  *Water under a full roof is no longer drawn (D9).*
- Rows of light dots run down falling water, along single strands of it. They look like
  seams and are not: they lie well inside the triangles, and are the sun's highlights,
  narrower than a pixel. ✔ Six seconds after the intro's breach a patch of 240 × 270
  pixels has 289 of them, and 4 without the two highlight terms of `shadeSheet`. The
  strands' relief is the difference between neighbouring pixels (`embossed`); widening
  the highlight by how far the normal turns across a pixel would melt them.
- ☑ Flow is read as it is now and nobody is told of it (Q2), so two chunks can carry
  different flow along one border, and the pattern of the water breaks there. ✔
  Rare: on a 40 s run of water_park 13 % of frames had a border corner more than
  5 cm/s apart, 0.31 m/s at worst; on the other levels almost none.
- ☑ A fall's change is told to the four chunks beside it and only if they hold falls
  (`world.rs:215-225`), and `perched` and `bursts` read cells one further in than
  the border. A curtain or a corner that depends on the diagonal chunk, or on a
  cell in the second row, can stay as it was until something else moves it.
- In water thinner than its edge softness, the shader's fade uses
  `fwidth(fragWetDepth)` (`water.frag:555`), which is constant over a triangle and
  switches between two sources at `:565-568`. It could show the triangles; I found
  no picture where it did.
- The finest band of chop is cut off at a threshold (`chop.glsl:101`) instead of
  fading, which could leave a faint line where the water speeds up.

*Looked at again at the end.* The rows of dots are gone: two views of the intro's breach have
three and two lone bright pixels, and the rest that my count took for them was a crystal
sparkling. Fading the finest band of chop out in place of cutting it changes one pixel in 500 by
more than 4 of 255 where water speeds up most, and I see no line in either picture. That and the
fade in thin water stay as they are.

## 3. Correctness: the simulation

The books balance: over 300 s runs of three levels, blasts included, the ledger
is out by about 1e-11 m³ of tens of thousands. No run gave a NaN or a negative
depth. What follows is water in the wrong place, not water lost.

### F1 ✔ ☑ The solver's smoothing makes momentum out of nothing: a stream heaves by itself

Left alone at 60 fps, the stream of room w4 ("Turn the Stream") is calm for half a minute.
From about 40 s it grows waves of its own, and from 90 s on its cells range over 25 cm
every five seconds, 60 cm at the worst, in water 1 m deep that nothing touches:

```bash
target/quick/level_viewer levels/rooms/w4_turn_the_stream.level.ron --run 100 \
  --eye 11,11.7,5.5 --look 11,9.3,20 --width 1200 --height 750 --out /tmp/stream.png
```

(`--run 30` for the same view, calm.)

**The cause.** Once a substep the solver blends each face's flow with a tenth of its
neighbours', behind and ahead, to damp an oscillation of the grid in deep water
(`blended`, `solver.rs:450-475`). What it blends are speeds, and it applies the outcome at
the face's own depth (`q * depth / d`, `:470`). Beside a thin fast film, then, water 6 m
deep takes up the film's speed over all its depth, while the film loses only what its own
centimetres hold. That is momentum from nothing, 60 times a second. It has been so since
9d58002f, which had a good reason: blended as discharges, a river's flow went into the films
on its banks and pushed them up.

It drives deep water too. In water_park, left alone, the sea at the foot of the staircase
runs in from both sides at 2 m/s, 6 m deep, some 12 m³/s in all, where the staircase brings
1; the lake under the river's mouth runs at 2.9 m/s.

**Fix.** Exchange at the shallower of the two depths, so that one face loses what the other
gains; a film beside a river fares as it does now. One line:
`own + (q / d - own / depth) * depth.min(d)`. Tried, beside halving the blend (0.95):

| | now | blend halved | even exchange |
|---|---|---|---|
| room w4's stream, mean range over 5 s, after 30 s | 3 cm | 1.1 | 0.1 |
| after 60 s | 16 cm | 0.5 | 0 |
| after 2 min | 25 cm | 0.2 | 0 |
| water_park's sea at the foot of the staircase | 2.2 m/s | 1.9 | 0.04 |
| its lake under the river's mouth | 2.9 m/s | 2.8 | 1.1 |
| unevenness of deep water, island_sea after 2 min | 0.027 mm | 0.016 | 0.021 |
| the same, water_park | 0.124 mm | 0.081 | 0.030 |
| the same, intro | 0.077 mm | 0.039 | 0.024 |
| cavalcade, chunks still awake after 2 min | 21 | 0 | 0 |
| the heap over the spring that feeds w4's stream | 5 cm | 1 | 8 |

(Unevenness: how far a cell over 1 m deep stands from the mean of the four round it, which
is what the blend is for.) Halving treats the symptom, the even exchange the cause: the
stream lies still at 30, 60, 120 and 240 fps, and cavalcade, which now never goes quiet,
falls asleep whole. The one thing that gets worse is the heap a source stands in, which the
blend also makes (`WATER_FIELD_SPIKE.md:259`); with both changes it is 2 cm.

**What it changes besides.** How rivers run. The one I measured, below island_sea's cascade,
stands 7 to 13 cm lower and runs at 2.8 m/s instead of 2.4, and it is steady as the level
opens, where now it is still sinking. So look at every room whose play hangs on a stream's
height. Of the 257 water tests, scenarios included, 256 pass. The other,
`a_splash_on_a_river_is_carried_downstream`, is in that same river: ripples of 1.6 mm reach a
metre upstream of the splash, where it allows 1, against 107 mm downstream.

**☑ Fixed**, by the even exchange (`FieldSolver::mixed`). A test runs W4's stream for 90 s and
holds it to a centimetre; with the old exchange it ranges over 18. The splash's upstream
ripples turned out to be the cascade's, which come down that river with or without it, so the
test now measures what the splash adds. In the rooms: W1's and W2's promises hold (tests), the
raft room plays through, W4's breach fills the pit as before and no longer rocks by 3 cm all
the while, W3's west pit stands 9 cm lower after four minutes, and C11's flood runs 9 cm
deeper where the stalker stands.

### F2 ✔ ☑ A blast takes a piece out of a waterfall, and the foam off every chunk it touches

An edit lays the touched chunks out afresh and carries over depths and discharges
only (`remap.rs:62-90`). Two things are lost that need not be:

- **Falls** lose the margin and the grace they are held by (`Falls::was`, `held_faces`
  and `keep_lapsed` all skip a chunk laid out again, `falls.rs:649-741`). One that needs
  them is dropped, its water lands at once (`carry_on`, `:1254`), and a step later it
  begins again from the lip. A grenade under island_sea's waterfall takes two thirds of it
  off in one frame, along a straight vertical line, and it grows back from the top in
  about a second. The 0.9 m³ that was in the air lands in two cells, one of which stands
  2.7 m higher for that frame and is down again within five.

  ```bash
  target/quick/level_viewer levels/island_sea.level.ron --blast 7.25,10.83,-13.25 --run 0.034 \
    --eye 13,15.5,-9 --look 8.75,12.5,-13.25 --width 900 --height 600 --out /tmp/fall.png
  ```

  Without `--blast` it shows the fall as it was. Four grenades dropped 0, 5, 5 and 8 falls
  with up to 1.7 m³ in the air.
- **Foam** starts at nothing. On the chunk with the most white water in water_park it
  fell to 0 in the frame of the edit, was back to 42 % after 1 s and 79 % after 7 s. It
  goes at once, with straight edges on the 8 m grid. A grenade in the bank by the river's
  bend, at (23.25, 6.68, 36.75), shows it: the bend's white water is gone in one frame
  and still missing 2 s later, and the next chunk keeps its own.

**Fix.** Look the old fall up by its lip, as `carry_on` already does, before judging it
afresh; and carry `foam` with `depth`, one more line in the same loop.

**☑ Fixed**, a little further down than suggested. Falls were dropped because an edit counts a
chunk's cells afresh, and nothing said which was which. The edit now says what each cell is
called afterwards (`remap::Renames`), the falls go on under the new names, and the
generations, the search by lips and the special case for a relaid chunk are gone. Foam and
velocity go with the water. A re-paired column used to stop dead even where its ground had
hardly changed, which dropped falls too; water now runs on over every face its two cells
still share. Tests: a renamed fall is the same fall, and a grenade beside `cliff_fall`'s
waterfall takes nothing from it.

### F3 ✔ ☑ The water depends on the frame rate

At 120 fps, which a 120 Hz display may give, three levels stand 2 cm off where they do at
60, their heaps under falls 3 to 9 cm higher, with 6 to 20 % less foam, and the stream of
F1 heaves sooner and higher. The slowest slow motion (the F9 key; a step of 1/600 s) is
another water altogether, and slow motion is where one goes to look at a glitch: 56 to
69 % less foam, room w1 running at 44 % of its flow, island_sea's heap 35 cm higher.

- **The main cause is the same blend** (F1): it is a share per substep, so half the step
  blends twice as much a second. **Fix**, one line where the substep's length is known
  (`solver.rs:260`): `theta = 1 - share * 60 * h`, which changes nothing at 60 fps. Tried
  with the present share: at 120 fps and at 600 the levels and the flow come back to what
  they are at 60, and so does over half of the lost foam. By itself it does not cure F1:
  every frame rate then heaves as 60 fps does.
- **Foam** that a step leaves under `GONE` in a cell is dropped (`foam.rs:185`), so it gets
  into the next cell only if a single step brings more than that. Made on a line across a
  current of 2 m/s, it shows 13 m downstream at 30 fps, 9.5 m at 60, 6 m at 120 and not at
  all in the slowest slow motion; by its life alone it would reach 15 m. **Fix.** Drop it
  only where no more is arriving (not tried).
- Two more things run once a frame and are not the cause: breaking (held to 60 times a
  second at 120 and 600 fps, nothing changed) and the kick a landing gives the ripples
  (13 to 41 % weaker at 30 fps, no trend above 60).

**☑ Fixed.** The blend is a rate per second (`FlowParams::mixing`), and foam is gone when there is
less of it than a rate times the step's length, so that it spreads as far downstream at any frame
rate and at 60 as it did (test). It matters more than it did: the heavy levels now take under the
8.3 ms that a 120 Hz display gives a frame.

### F4 ✔ ☑ Sleeping chunks go out of step with their neighbours

Both ways come of a chunk owning the faces to its +x and +z neighbours:

- **The water itself.** When a chunk is awake and such a neighbour sleeps, its faces drain
  or fill the neighbour's border column, but the neighbour's own faces do not run, so the
  rest of that chunk stays where it was. Only a flux of more than 1e-5 m of depth in one
  substep wakes it (`solver.rs:779-787`), which a slow change never reaches, the less so
  the shorter the step. Three ponds in a row, the first drained at 0.1 mm/s: after 300 s
  the far chunk stands 43 mm high one cell in from its border, after 900 s 129 mm. Drained
  at the far end instead they stay level: the fault has a direction.
- **What is drawn of it.** The other way about, a sleeping chunk whose +x or +z neighbour
  is awake is stepped with it and stays level, but only awake chunks are handed to
  `SurfaceVersions::update` (`world.rs:134-139`), so its surface is never told. On the
  intro, whose lake sinks a millimetre a minute, the drawn step grows to 6 mm in 5 minutes
  and 16 mm in 15, while the water itself steps 0.3 mm.

On the shipped levels the water's own step stays in millimetres (3 mm in room w1 at 60 fps,
8 mm at 120), and I could not see the intro's in a picture. It goes in one jump when
anything wakes the chunk.

**Fix.** Wake a chunk on the depth it has drifted since it slept, not on one substep's
flux; and tell the surface of every chunk the solver stepped.

**☑ Fixed**, with F5. A sleeping chunk remembers how deep each cell stood as it fell asleep, and
wakes once one has risen or sunk 2 mm from that, whatever brought it about: a neighbour's flow,
a pump, a fall. The three ponds in a row stay within 6 mm of each other, whichever end is
drained. The drawn half went with Q2: what is drawn is taken again in all eight chunks round
one that was stepped.

### F5 ✔ ☑ Chunks fall asleep and wake again without end

A chunk sleeps once all its faces run below 1e-3 m²/s for 2 s, but a flux worth
about 3e-4 m²/s wakes it (`activity.rs`, `solver.rs:779`): the waking bar is
below the sleeping one. On the intro there were 998 wakes and 970 sleeps in 300 s;
four chunks of its largest pool woke 137 to 150 times each and were awake more than
90 % of the time. Of all awake chunk-frames 22 % on the intro, 23 % on cavalcade and 34 %
in room w1 after its blast go to wakings that never came up to the sleeping bar (3 % on
water_park, 0.5 % on island_sea). A cost, not a glitch.

**Fix.** Put the waking bar above the sleeping one, together with F4.

**☑ Fixed.** That bar, in millimetres of depth, lies above what a calm chunk's last ripples come
to. A sleeping chunk runs only the faces it shares with a waking one, not all of its own, and a
chunk counts as calm by every face round it, those of its neighbours too.

| 300 s left alone | wakes before | after | chunks awake a frame before | after |
|---|---|---|---|---|
| intro | 1,746 | 81 | 31.5 | 23.1 |
| cavalcade | 153 | 6 | 2.8 | 1.7 |

Water between two sleeping chunks may stand up to 2 mm apart until one wakes. With a bar of 1 mm
the intro wakes 144 times, with 4 mm 45.

### F6 ✔ ☑ A pump pours over a full pocket's roof without limit

`Pump::run` adds its share to each landing cell without asking for room
(`pumps.rs:170-174`). Springs had the same fault and were fixed in 1f1bfbec;
pumps were not. A pump into a closed pocket 1 m high for 30 s left the water
standing 9 m over the pocket's roof, and there it stays: the water has no way out.
No shipped level has a roof within reach of a pump, so this waits for one that
does.

**Fix.** Give pumps the springs' room check.

**☑ Fixed** so: what there is no room for where a pump pours, it does not draw.

### F7 ✔ ☑ An opening below a column's usual floor passes no water

Two spans are joined if there is room between the higher of their *lowest* floors
and the lower ceiling (`span_graph.rs:77`), but the flow through the face is
measured from the higher of their *usual* floors, the median over the column
(`flow_depth`, `solver.rs:791`). Where the opening's roof lies between the two,
the depth comes out negative and nothing flows, whatever stands behind it. Seen
at the water park's dam: 4.9 m of water beside a hole at (−52.25, 50.25) with no
flow for 36 frames, until the ground changed again.

**Fix.** Measure such a face from the saddle that joined it.

**☑ Fixed.** A face keeps the floor of its opening, made with the face: the higher usual floor,
or, where the lower ceiling comes down to that floor or below it, what leaves the opening a
quarter as high as the dip is deep there, a dip lying under less than half of its column. The
jets, falls and full tunnels that leave by such an opening measure from it too. A cell whose
floor lies over the opening puts no more head on it than its water fills the dip to: as if a dry
ledge stood full, a tunnel would pump the water beside it round in circles. `water_fuzz` found
that, and nothing now.

### F8 ✔ ☑ Relaying a chunk stalls the full tunnels through it

Laying a chunk out again with nothing changed in it halved the speed of the water
in room w1's tunnel (9.4 to 5.3 m/s) and took 20 frames to come back; 1.2 m³
less went through. The conduit is found afresh from the faces, whose discharges
are those of single cells rather than of the one column of water they make.

**☑ Fixed.** For the step after an edit there were no conduits at all, so the flow law, which
passes at most critical flow, took the water over. They are now found again with the edit
(`conduits::find_after_edit`), and the hole's water runs on as it did (test).

A fault next door came out of it: a tunnel that is full in one cell and not in the one beside it,
as w1's is after a grenade, lost water sideways that nothing made up. It came off its roof and was
filled again on every other step, in half of all frames before this work and in nine out of ten
after F1's fix. A conduit now makes up what its cells lose (`conduits::keep_full`), and is one only
while the water at one end covers its mouth, so a tunnel drains when what feeds it has sunk below
that; before, once full it stayed full. Nor does it lift water to a cell from an end lower than
that cell's roof, which ran round for ever in cavalcade's caves. Each has a test. Cells under w1's
roofs that swing back and forth: 4.7 a frame then, 0.1 now.

### F9 ✔ Levels open well off steady

`WaterField::settle` calls the water still when its whole volume, the sea's
included, changes by less than a ten-thousandth in 5 s (`field.rs:275`). On
island_sea that is 6.5 m³ of 65,000, so it stops after 10 of the 30 s it may take,
and four pools then drop 3, 17, 20 and 29 cm in the first minute of play.
water_park runs into the 30 s limit: one pool rises 39 cm in its first minute and two
drop 8 and 12. On the intro the worst is 2.5 cm. The comment on `SETTLE_LIMIT`
(`world.rs:38`) promises centimetres.

Part of that is only the step: the opening settles in steps of 0.1 s, and room w4's stream
moves 4 cm by the change to 1/60 s alone, so it has to settle at the step it is played at.

By the same rule, but for the inland water alone, they would need another 40 s
(intro), 75 s (island_sea) and 90 s (water_park). At the present cost that is about 1,
10 and 9 s more of loading. **Fix.** Settle once and keep the result on disk, as looks
are kept (`src/baked/`), or author the pools at the levels they settle to.

## 4. Correctness: bodies, blasts and the tools

### B1 ✔ ☑ A body going in lifts the drawn water far past its cap, on alternate frames

Ripples are capped at 0.4 m or half the depth (`ripple_tiles.rs:189`), but only in
their own step. The coupler runs after that step (`systems/water.rs:96`, then
`:110-111`), and its push is added with no cap (`ripple_tiles.rs:375`), drawn and
felt that way for a frame, then clamped by the next step and pushed again. Dropped
into the water park's lake, with the game's own physics, buoyancy and coupling:

| Body | Drawn corners rise to | Frames past the cap, of 150 |
|---|---|---|
| 1 m stone cube at 5 m/s | +1.72 m | 5 |
| 1 m pine cube at 5 m/s | +1.45 m (and −0.54 m) | 99 |
| 0.5 m stone cube at 5 m/s | +0.63 m | 2 |
| 0.4 m pine crate at 3 m/s | +0.19 m | 0 |

For the stone cube the highest corner reads 1.63, 0.40, 1.72, 0.40, 1.71, 0.40 m on
successive frames: a spike of water that strobes at 30 Hz. The player's own figure
is too narrow to do it (0.26 m at most, falling off the pier in `character_viewer
fall_in`); blocks and boulders do.

**Fix.** Clamp in `disturb`, one line. With it every case above stays within
0.40 m, and how the bodies float is unchanged.

**☑ Fixed** so. No corner of the table's four drops stands past 0.40 m on any frame now.

**☑ Also fixed:** a hard impact held its dent at the 0.4 m cap for up to 4 s, as the ripples' step
held the height there and not the motion. What meets the cap stops, so the dent closes within a
second and rebounds.

### B2 ✔ ☑ Floats hang in the water instead of bobbing, more so at a higher frame rate

Bobbing and wakes push the surface by metres per frame, not per second
(`coupling.rs:291`, `:324`), so their strength goes with the frame rate, and at
60 fps it is enough to hold a float where it is: the water it pushes down follows
it and carries it. A 1 m pine cube let go 5 cm above the line it floats at:

| Case | Within 1 cm of its line after | Off it after 2 s |
|---|---|---|
| no coupling | 1.0 s, 8 swings | 0.1 cm |
| 30 fps | 2.4 s | 1.6 cm |
| 60 fps | 3.7 s, 3 swings | 2.7 cm |
| 120 fps | 4.6 s | 3.5 cm |
| slow motion at a tenth | over 12 s, none | 4.4 cm |

The comment on `HEAVE_DAMPING_RATIO` promises 2 to 4 bobs (`buoyancy.rs:51`).

**Fix.** Scale both by `dt` and retune in play. A tenth of the present strength at
60 fps settles in under a second in a model of the same loop.

**☑ Fixed.** Both are rates now, and so is the spray a wake throws. Bobbing moves the surface at
0.6 m/s for each m/s of the body's, a sixtieth of what it did at 60 fps, and the damping of
its heave is 0.2 of critical in place of 0.3, as the ripples it makes take the rest. The cube
above swings 1.1 cm past its line at 0.7 s, and is within 0.5 cm of it from then on, at 30,
60 and 120 fps and in slow motion alike; a 0.4 m crate bobs three times. A test in the game's
own water holds it to that. *Wants a look in play.*

### B3 ☑ Heave damping brakes sideways motion too

The damping meant for bobbing goes into the one drag that resists motion in every
direction (`buoyancy.rs:183-195`, `:220-228`). By the code's own constants, a 1 m
pine cube let go at 1 m/s stops within 0.4 m and a 3 × 3 × 0.3 m raft within 0.2 m.
By the drag law alone they would still have a third of their speed after 2 and 6 m.
If rafts do not glide in play, this is why. From the code and by arithmetic, not
measured. **Fix.** Apply it along gravity only; it changes how pushing a float
feels, so it needs a play test.

**☑ Fixed.** The damping is a force along gravity, towards the surface's own rise, so a float
also rides the swell instead of dragging behind it. Let go at 1 m/s, the cube glides 1.4 m in
2 s and 3.1 m in 8, the raft 1.7 and 4.9. Swimming is as it was, and the raft room plays
through as before. *Wants a look in play.*

### B4 ✔ ☑ Bodies that do not touch the water are woken by it

`WaterSleepTracker` compares the water's level under every sleeping body with the
level when it fell asleep (`sleep_tracker.rs:54-72`), and the query answers at any
height above the water. A crate resting on a pier 1.5 m over the sea, with the game's own
check in the game's order:

| Woken | Wakes in 60 s | Awake |
|---|---|---|
| as the game judges it, island_sea | 307 | 60 % of frames |
| the same, over water_park's sea | 301 | 59 % |
| only while the water reaches it | 0 | 0 % |

So nothing that stands over the sea ever comes to rest, which costs the physics.
Bodies near a fall are tested by one sphere round the whole body, so a long one is
woken by a stream that misses it (from reading). The audit has the half of this about
sunken bodies (item 9). **Fix.** Wake a body only while the water, then or now, reaches
up to it.

**☑ Fixed** so, and from above too: water counts between a body's underside and its top, so a
boulder on a lake's bed no longer minds the lake's level. The crate on the pier now sleeps
through the whole minute, on both levels. Falling water is tried against each of a body's
parts, by the spheres buoyancy tries it against.

### B5 ☑ A body first seen under water splashes at the surface

A body the coupler has not seen before counts as having been dry
(`coupling.rs:238`), so a boulder a blast cuts loose on a lake's bed throws a crown
at the surface far above it if it sinks faster than 0.5 m/s. **Fix.** No impact on
first sight.

**☑ Fixed** so.

### B6 ✔ ☑ `water_viewer` shows old water from its second tile on

Every capture hands the mesher new versions but the same time stamps, all zero
(`src/bin/water_viewer.rs:128`, `:135`, `:147`), and a surface reads its heights
again only where its stamp has moved (`field_sources.rs:64`, `:554`). So from the
second tile on, a chunk keeps the water of the first tile unless an edit or a fall
has changed it. In the last tile of `cliff_fall` the brook that feeds the fall is
missing and half the pool is cut off along a chunk border; in `dam_break` the flood is
drawn in some 8 m squares and not in others. Drawn as the only tile (`--tiles 1
--from 1`), the same moments are right.

**This matters beyond the tool**: it is what water changes are judged by, and what it
shows looks just like seams on the 8 m grid. The probe levels and the ledger come from
the field and are right, and the game is not affected. **Fix.** Pass the capture's
number as `replaced` and `now`. Until then, judge the drawn water by the first tile only.

**☑ Fixed**, so.

### B7 Smaller things

- ☑ Two waters in one column, a cave pool under a lake, share their ripples
  (`waves.rs:117-126`), though `coupling.rs:33-35` says they do not. *It now says that they do.*
- ☑ A restart after editing the level can keep the old wind map: `forget_water` does
  not reset `wind_written` (`renderer.rs:345-355`, `:769`), and a new map always
  starts at version 1.
- `ANGULAR_DRAG_FLOOR` is one number for a body of any size (`buoyancy.rs:58`), so
  small debris stops turning within milliseconds of touching water.
- ☑ No tool or test runs the two frames by which the water follows a blast in play,
  slow motion, or the coupler together with buoyancy. *`water_fuzz` and `water_viewer --seams`
  now take blasts in as the game does, and `character_viewer --audit-water` audits the game's
  own loop. Once the water has caught up it is drawn as whole as after a blast done at once, in
  all 41 scenes. For the two frames before that it stands over a crater already drawn, with up
  to 18 m² of its cut side open; the fireball covers them.*

## 5. Performance

### Where the time goes

Release build, alone on the Mac, 60 fps, mean µs a frame for stepping the water and
bringing its mesh up to date. "Quiet" is the first four seconds of a level left alone;
"after a blast" is 3 s to 10 s after one grenade by its water.

| | island_sea, quiet | after a blast | water_park, quiet | after a blast | intro, quiet | after a blast | cavalcade, quiet | after a blast |
|---|---|---|---|---|---|---|---|---|
| **Step and mesh** | 6,980 | 9,550 | 6,660 | 7,290 | 1,120 | 2,890 | 2,020 | 4,010 |
| solver | 2,730 | 2,740 | 2,070 | 2,160 | 430 | 540 | 1,270 | 1,420 |
| **surfaces read again** | 2,130 | 4,120 | 2,640 | 2,710 | 160 | 850 | 130 | 1,680 |
| surfaces built again | 480 | 490 | 60 | 100 | 10 | 610 | 10 | 160 |
| meshes joined and copied | 350 | 360 | 150 | 160 | 10 | 90 | 10 | 80 |
| currents (`currents::refresh`) | 490 | 500 | 520 | 530 | 140 | 170 | 230 | 260 |
| ripples and wind | 420 | 910 | 600 | 1,000 | 160 | 280 | 10 | 10 |
| everything else | 370 | 430 | 610 | 640 | 200 | 350 | 350 | 400 |

The game spends another 0.5 to 0.9 ms a frame on uploads, patches, wind and chop. The
frame of a blast, with the terrain's edit, costs 12.5 ms on island_sea, 12.2 on
water_park, 7.9 on cavalcade and 4.0 on the intro. The solver takes one substep a frame
on all of them; a face costs it 17 to 29 ns.

**On the two heavy levels, reading the drawn surfaces again costs about as much as the
solver, and after a blast more. Splitting the simulation alone would leave that as it is.**

Not every millisecond saved shortens the frame. In the view measured of island_sea
(2400 × 1600) the GPU sets the pace, and 0.9 ms less on the CPU made the frame 0.06 ms
shorter. In water_park's, 1.1 ms less made it 1.1 ms shorter.

### P1 ✔ ☑ Three quarters of the water's work could go to threads without the split

On the heavy levels 75 % of the time is in passes that write only their own chunk's data,
and all of it runs on one thread. The two largest were tried on rayon:

| Pass | 1 thread | 2 | 4 | 6 |
|---|---|---|---|---|
| surfaces read again, island_sea (62 of them) | 2.30 ms | 1.20 | 0.66 | 0.50 |
| the same, water_park (74) | 2.38 ms | 1.29 | 0.68 | 0.53 |
| the solver's momentum pass, island_sea | 1.53 ms | 0.80 | 0.41 | 0.29 |
| the same, water_park | 1.00 ms | 0.72 | 0.28 | 0.21 |

- **Reading surfaces** (`river_parts.rs:103-125`), one surface a task. Each reads only the
  field and writes only its own mesh, so the simulation is not touched. Waking the threads
  costs under 0.1 ms, though one time in ten a millisecond more after they have been idle,
  as they will be: `prepare` runs on the main thread and wakes rayon's global pool, not the
  one the systems run on. That leaves 1.7 to 1.8 ms a frame. The surfaces built afresh in
  the frame of a blast, 3 to 4 ms, should go the same way (not tried). (`WaterScene` has to
  be `Sync` for it: ask that of the argument, because as a supertrait it breaks the test
  scene in `patches.rs:60`.)
- **The momentum pass** (`solver.rs:293`), one chunk a task, once `brinks` is a list per
  chunk: about 1.1 ms on island_sea and 0.7 on water_park. Faces read each other's flow
  from `previous`, never from one another, so the order they are taken in does not matter.

Both were timed on their own, not in the game, and that they give the same result to the
bit follows from the code and was not compared: make that a test.

**☑ Done**, both: reading the surfaces, with the snapshot (Q2), and the momentum pass. A test holds
the water to the bit on one thread and on four. The currents, the ripples and the maps they read
went the same way at the end, each with such a test, and a chunk is looked at again only for what
moved in the four chunks at its sides, where it was the eight round it.

### P2 ✔ ☑ The same things are worked out several times

Four changes that leave the water the same: every depth, flow and velocity to the bit and
the height of every drawn vertex, compared at the end of a run through a blast on at least
one level each. Together they save 6 to 12 % of the water's time on all four levels.

- `Meeting::of` is worked out for every corner a cell touches (`field_sources.rs:561`).
  Once a cell, in a table, takes 13 to 18 % off the reading.
- The outflow limits are worked out in chunks where none can bind (`limit_outflows`,
  `solver.rs:486`). Skipping those takes 10 % off the solver, 4 % on cavalcade.
- `currents::refresh` allocates its arrays afresh every frame: 0.1 to 0.15 ms.
- A run of a conduit that leads nowhere is walked again for each of its faces: 0.12 ms on
  cavalcade, whose tunnels stand still.

**☑ Done.** Shares are worked out only where they can bind, `Meeting` went with the old mesher,
the currents keep their arrays, and a blind tunnel is followed once. With the momentum pass on
threads the solver's step takes 2.7 ms on island_sea in place of 3.8, 2.5 on water_park in place
of 3.3 and 1.7 on cavalcade in place of 2.0, and `water_perf`'s fingerprint of the water was the
same to the bit on nine levels.

### P3 ✔ ☑ The sea never sleeps

A chunk sleeps once no face in it carries 1e-3 m²/s (`activity.rs:8`). The springs' 4 m³/s
cross the whole sea to the map's edges, and in 8 m of water that bar is an eighth of a
millimetre a second. Twenty seconds after island_sea opens, 40 % of the faces stepped are in
chunks where nothing happens that could be seen; left alone for over a minute, 84 %. With
the springs shut, every chunk on both heavy levels is asleep within 20 s.

Tried: open sea that stays within 2 mm of sea level and under 2 cm/s for 2 s is laid at
sea level and sleeps, and what flows into it is booked as sunk. It wakes at 4 cm/s or 5 mm.

| | island_sea, quiet | after a blast | water_park, quiet | after a blast |
|---|---|---|---|---|
| Step and mesh | −22 % | −16 % | −16 % | −9 % |

Depths end up to 9 mm apart, and the slow drift across the far sea stops. It stays asleep:
in the last 20 s of two minutes no chunk of either level woke, against 10 and 28 wakings
as it is. Nobody has looked at it drawn. It is a choice about the sea, not only a saving,
so I would leave it until P1 and P2 are in.

**☑ Done** (`water/field/open_sea.rs`), by those bars. A pond, a stream or a dry pit in a chunk of
the sea keeps the ordinary rule, so that none is laid at sea level. Over the first minute left
alone 61 chunks of island_sea are awake a frame in place of 168, and 33 at its end; on water_park
86 in place of 135, and 65. No chunk woke twice. The step falls to 1.5 ms on island_sea. Drawn
side by side with the sea awake, calm and after a splash, I can see no difference; it wants a
look in play.

### P4 ✔ In quiet water the shores are still being rebuilt

island_sea, left alone, builds one to two surfaces a frame from nothing, 0.5 ms, because a
cell at the water's edge has turned wet or dry or a corner has changed its group (D7).
A margin between wet and dry would stop most of it. Building only every fourth frame saved
5 %, but draws shapes up to three frames old.

*Left as it is.* With the chunks read on threads, bringing the whole mesh up to date costs 0.4 ms a
frame on the two heavy levels, quiet, shores and all.

### What it comes to

Each saving measured by itself, in runs beside an unchanged one, and added up; the set
was never run together.

| | Now | with P2 | and surfaces read on threads | and the momentum pass |
|---|---|---|---|---|
| island_sea, quiet | 7.2 ms | 6.4 | 5.0 | 3.9 |
| after a blast | 8.8 | 7.9 | 5.7 | 4.6 |
| water_park, quiet | 6.8 | 6.2 | 4.3 | 3.6 |
| after a blast | 8.4 | 7.6 | 5.3 | 4.6 |
| cavalcade, quiet | 1.9 | 1.7 | 1.7 | – |
| after a blast | 3.2 | 2.8 | 2.3 | – |
| intro, after a blast | 2.3 | 2.2 | 1.9 | – |

**So the split proper**, the passes that write into their neighbours (limits, moving the
water, currents: 1.2 to 1.3 ms on the heavy levels), is worth about 1 ms a frame there, by
arithmetic.

Two more, outside that sum. Joining, copying and uploading every surface when one changes,
the TODO at `docs/TODO.md:65`, takes 0.7 ms a frame on island_sea and 0.5 on water_park.
And cavalcade may do better than the table: with F1's fix all of it falls asleep within
two minutes, which should take most of its 2 ms away (not timed).

**☑ As it came out**, before this branch → at its end, ms a frame, both builds in turn and alone
on the Mac. The first three rows are `water_perf`'s, the rest the game's at 1920 × 1200, where
the mesh is part of the renderer's work.

| | island_sea | water_park | cavalcade |
|---|---|---|---|
| Step and mesh, quiet | 6.3 → 2.3 | 5.8 → 3.4 | 1.9 → 1.8 |
| after a blast | 8.4 → 2.9 | 6.9 → 3.7 | 3.3 → 1.7 |
| the blast's own frame | 12.5 → 4.9 | 10.8 → 6.7 | 7.7 → 4.8 |
| The renderer's work on the water, quiet | 4.1 → 1.1 | 4.2 → 1.2 | 1.1 → 0.7 |
| GPU, scene and water, quiet | 7.1 → 6.2 | 6.4 → 4.9 | 5.8 → 5.7 |
| **The whole frame**, quiet | 11.2 → 7.4 | 9.6 → 6.0 | 8.6 → 8.2 |
| after a blast | 12.6 → 7.8 | 10.2 → 6.7 | 8.9 → 8.2 |

More than the table above promised, though the split was not made: the sea sleeps (P3), and the
currents, ripples and masks run on threads too (P1). Close up at w1's breach, where falls lie one
behind another (D2), the GPU's water pass takes 8.9 ms at 2400 × 1600 where it took 10.9.

### Tried and not worth it

- **Reading only the surfaces in view.** `prepare` reads them all before it works out what
  the camera sees (`renderer.rs:418-420`); in one view of water_park 60 to 90 were read a
  frame and none was on screen. Skipping those saved 0.9 to 1.1 ms (tried together with the
  `Meeting` table), but on threads it would be 0.2 or 0.3, a quick turn of the camera would
  cost a frame of some 6 ms, and it left out one surface of the 76 the game draws.
- A cube root for `powf` in the friction (1 % of the momentum pass), a face's fields in
  separate arrays by themselves (3 %), ripple masks a quarter at a time (2 %).
- **Eight faces at a time (SIMD)** in the momentum pass: 3 % of the whole to the bit, 9 %
  with an approximate friction, for a more complicated solver. After the threads, if ever.

## 6. Code quality

The bones are good: momentum on faces and volume in cells, a ledger that is
checked, rules stated in the module headers, and comments that say why each
constant is what it is. What has suffered is what usually suffers when a design
moves under the code: one question is now answered in several places, and state
that belongs to one pass is readable, and writable, by all.

### Q1 ✔ ☑ "Does water fall here?" has three answers

- The field: `Falls::find` (`falls.rs:494`), with a least discharge
  (`MIN_POUR`), a held margin (`HELD_STEP`) and a grace period (`GRACE`).
- The mesher, at a corner: `gather` (`field_sources.rs:303`), from drawn depths
  alone, with no discharge, no margin and no memory.
- The mesher, at an edge: `off_the_top` (`field_sources.rs:114`) and
  `Beside::Below` (`field_mesher.rs:350`), each with a threshold of its own.

`field_mesher.rs:26` says the mesher does not decide where water falls. It does,
in `gather`, and where the answers differ there is a hole (D1) or an overlap.

**☑ Done.** The field finds the falls; the snapshot says from them where the surface runs on
(`water/drawn/joins.rs`) and which falls leave by their water's top (`water/drawn/falls.rs`);
the mesher reads both and compares no heights to tell a fall.

### Q2 ✔ ☑ What is drawn is read from two moments at once

A surface takes depths from a snapshot (`SurfaceVersions::drawn`), but flow,
foam, falls and the heads in full tunnels from the field as it is now. Each
therefore needs its own way of telling a chunk and its neighbours that it has
changed, and each has another rule for which neighbours:

| What changed | Told by | Neighbours told |
|---|---|---|
| depth | `SurfaceVersions::update` | those a border cell has drifted 1 mm for |
| jet | `note_jets` (`world.rs:165`) | none |
| fall | `note_falls` (`world.rs:196`) | the 4 beside it, if they hold falls |
| head | `note_heads` (`world.rs:236`) | all 8 |
| foam | `note_foam` (`world.rs:281`) | all 8, if any border cell holds foam |
| flow | nobody | none |

One snapshot of everything a surface draws, taken when its chunk's version moves,
would replace five rules with one. It would also cut the drawing loose from the
simulation, which section 7 needs.

**☑ Done** (`water::drawn::DrawnWater`), and the five rules are one: a chunk is taken again
when it or a neighbour was stepped, and tells the neighbours on whose side what changed lies.

### Q3 ✔ ☑ `falls.rs` is five modules in one file

2,802 lines, 1,973 of them code; `find` alone is 141. It finds falls and holds on
to them, evens out a row of them, follows an arc to where it lands, settles falls
that meet over a gap, shares out the room under a roof, brings water down, and
pushes the water it lands in. `Fall` has 20 public fields, some of which mean
something only for a jet (`opening`, `fills`, `drowned`), only for a spent fall
(`spent`, `settling`), or only to the drawing. Two functions need
`allow(clippy::too_many_arguments)`. The arc itself is worked out three times
over: `sources::trace`, `falls::land` and `FallPath`.

**☑ Split**, into `field/falls/`: a fall, what it goes over, how water leaves, its arc, falls side by
side, falls that meet, the water coming down, the room under a roof, and the keeping of them all. No
part is over 500 lines, `find` asks one question of each face (`over_face`), a fall is made in one
place, and neither `allow` is left. The water is the same to the bit. A spring's arc keeps its own
trace: it is thrown upwards, and it asks where the ground is, not the water.

### Q4 ✔ ☑ `FieldCells` is a blackboard

Every field of `FieldCells` and `FieldChunk` is `pub`, and sixteen other files
index into them. Faces hold indices into the shared `flights` and `conduits`
lists. The solver leaves `brinks`, `pressed` and `fast` behind for later passes,
which must run in the right order to read them before they go stale. A stale
`FaceRef` is skipped in silence wherever one is met
(`let Some(face) = … else { continue }` in the solver, breaking, conduits, foam
and falls), so a mistake here shows up as water behaving oddly, not as a panic. A
`debug_assert!` at each of those would turn it into one.

**☑ Done.** A chunk's cells are its ground, which only an edit changes, its water, and its flow,
each a list of its own (`FieldCells`), written only from within the field. The solver returns what
it met (`Stepped`), a flight is kept with the chunk whose face it goes over, and a stale face is
no longer passed over in silence.

### Q5 ✔ ☑ Dead code

The crate is a library, so the compiler does not report these:

- **The fine ripple grid**: `WaterSurface::Ripples`, `fine_pipeline`,
  `fine_grid()`, `FineVertex`, all of `ripple.vert`, `fragMasked`, the `sealed`
  edges, and the floors and corners uploaded with every awake tile. It is drawn
  only for ripple tiles with no river surface, and there are none:
  `FieldScene` gives every tile one (`field_mesher.rs:102`), and it is the only
  scene with ripples. `FieldMasks::mask` still works out 17 × 17 corners for it,
  per awake tile, per frame (`waves.rs:275`).
- **What is left of the network**: `Swell::for_basin` and its constants,
  `SpanGraph::borders_void` and `slot_count`, `RippleTiles::retain`, and body ids
  threaded through ripples and queries where there is only ever `FIELD_BODY`. The
  headers of `swell.rs` and `ripple_tiles.rs` still describe a swell per body that
  grows with its fetch, and bodies that merge and split.

**☑ Gone**, both, 440 lines in all, and with the network's body ids the last word of it in the
ripples and the queries. An awake tile's mask is read from 18 × 18 columns in place of 20 × 20 and
works out no corners.

### Q6 ✔ ☑ Constants with several homes

- Gravity is defined seven times in Rust and twice in the shaders.
- `MEASURED_DEPTH`, the least depth a discharge is divided by for a speed, has five
  homes and three values: 0.01 (`field.rs:502`, `currents.rs:17`), 0.02
  (`falls.rs:93`) and 0.05 m (`foam.rs:55`, `fronts.rs:26`). The same trickle has a
  different speed for the currents, the falls and the foam.
- `WAKE_DEPTH` (`solver.rs:779`, `cells.rs:30`) and `FOOTPRINT_RISE`
  (`falls.rs:1781`, `sources.rs:24`) are each defined twice.
- `FILM_DEPTH` names two unrelated things: 5 mm in `field.rs:56`, 0.3 m in
  `field_mesher.rs:546`.

**☑ One home each**: `water::GRAVITY` for all the Rust code, `FOOTPRINT_RISE` with the arcs, and
`WAKE_DEPTH` and the second `FILM_DEPTH` are gone. `MEASURED_DEPTH` is down to three, one to a
purpose: what a current is (1 cm), how fast water leaves a lip (2 cm), and whether water is a
torrent, for foam, fronts and breaking (5 cm).

### Q7 ✔ ☑ Docs that no longer hold

- `WATER_FIELD_SPIKE.md`: "on branch `water-field`" (line 3); "the mesh is rebuilt
  on every draw" (328); "only the sea's ring is in `WaterDivide`" (468); and "chunks
  are independent within a substep's phases" (465), which is the one that matters,
  because it is not true yet (section 7).
- `src/rendering/water/README.md:43-46`: running water is in the divide now, and
  `WaterScene::still_water` no longer exists.
- `cells.rs:39`: `bed` is the floor under most of the column, not at its centre.
- `span.rs:261`: a doc comment with nothing under it.
- Sections of removed documents: `rasteriser.rs:37` and `:450` (§3.2),
  `ocean_ring.rs:1` (§12); and `path.rs:74` refers to `lip::thrown`, which is gone.

**☑ Put right**, all of them.

### Q8 ✔ ☑ The files that go wrong most have the fewest tests

Since October, 111 commits touched the water; `field_mesher.rs` was in 39 of them,
`field_sources.rs` in 28, `falls.rs` in 19. `field_mesher.rs` (990 lines),
`field_sources.rs` (670) and `renderer.rs` (913) have no tests of their own, and
`solver.rs` has one. `falls.rs` has 28 and shows it: the faults found there are
small ones. The scenario tests are good, but see D6 for what they step round.

**☑ Better.** The mesher is six smaller files, and what holds them is the seam audit (D6): a test
that undisturbed water is drawn whole on every frame, one that keeps what stands open in five
breaches under a bar each, and the fuzz. The field has 72 tests of its own where it had 57, among them that a
stream lies still, that threads change nothing, and what conduits, breaking, the open sea and
sleeping chunks promise. A long fuzz at the end (20 to 40 seeds a room) found one more old fault: a
jet kept on for a moment after its pond has sunk past the hole's roof was evened out with the jet
beside it afresh on every step, and sank by up to a quarter of a metre each time. It now stays as
it was. Two of the fuzz's own measures were wrong as well, at the mouths of tunnels.

## 7. Is it ready to be split up?

**In part.** Reading the surfaces and the momentum pass, the two largest pieces, can go to
threads now (P1). The rest cannot yet, and by arithmetic is worth about 1 ms a frame on
the heavy levels. The steps below are worth taking anyway, for the bugs they rule out.

I took the TODO you mention to be the item at `docs/WATER_FIELD_SPIKE.md:465`;
`docs/TODO.md` has none by that name. It says the chunks are independent within a substep's
phases. They were meant to be, but a chunk owns the faces to its +x and +z neighbours, and
three of the five phases write through them into the neighbour's cells:

| Phase | Reads | Writes | Safe per chunk today? |
|---|---|---|---|
| `previous` (`solver.rs:275`) | depths | own scratch | yes |
| momentum (`:293`) | depths, every chunk's `previous` | own faces; pushes to the shared `brinks` | yes, but for the list |
| demand, offered (`:492`, `:506`) | faces, flights | **neighbours' cells**; the shared `cut` | no |
| takes, refit (`:532`, `:569`) | demand, offered | own cells; a work list over chunks | takes yes, refit no |
| move (`:680`) | shares, flights | **neighbours' depths and awake flags**; `flights` | no |
| `breaking::settle` (`breaking.rs:28`) | depths | **both sides, one face after another, each reading what the last left** | no, and the result depends on the order (below) |

Between steps it is the same: `currents::refresh` (`currents.rs:66-76`) and the foam that is
carried (`foam.rs:314-318`) add into the cell across the border, and a conduit marks every
face it runs through, in whichever chunk (`conduits.rs:193`).

Breaking is the only step found whose result depends on the order faces are taken in. With
it off, scenes that are their own mirror image stay so to 0.06 mm; with it they come out up
to 8 cm lopsided in the first second, and about 30 % of the water it moves in a frame lands
in other cells if the faces are taken in reverse. Averages over many seconds hardly change.

What to do first, in this order. Each step can land by itself, and each either
leaves the results as they are or changes them once, on purpose.

1. **Pin the results down.** A test that steps a river, a breach, a full tunnel and
   a sea for a few hundred frames and compares a hash of every depth and discharge
   with a recorded one. The solver has one unit test today, so nothing would notice
   a refactor that changed its answers. This is what made threading the physics
   solver safe to land.
2. **Have each chunk gather its own flows.** Give every chunk a list of the faces
   that reach into it from its −x and −z neighbours, made where faces are linked
   (`link_faces`). Demand, inflow and the change of depth are then sums a cell's own
   chunk makes over faces it only reads, and no phase writes across a border.
   Summed owner by owner, as they are visited today, even the last bits should stay the
   same, and on any number of threads. The currents and the foam can use the same list.
3. **Separate what never moves from what does.** A face is a 64-byte record, most
   of it fixed between edits (`a`, `b`, `axis`, `roof`, `behind`, `ahead`), with one
   field that changes every substep (`q`). Split into a geometry, shared and
   unchanging while stepping, and a state per chunk, the borrow checker can hand each
   thread its own chunk, and the momentum update reads half the memory.
4. **Give the lists an owner.** `brinks`, `pressed`, `fast` and `cut` become one
   list per chunk, joined in slot order and returned from the step instead of left
   in the solver. A flight belongs to one face, so it can live with that face's chunk.
5. **Make breaking a phase like the others**: work out every transfer from the
   depths as they stood, then apply them. This one changes the results, on purpose.
6. Then run the phases over chunks in parallel, and leave the refit on one thread:
   it only runs where water fills a space to its roof.

**☑ Steps 1 to 5 are done.** `water_perf` prints a fingerprint of the water, by which steps 2 to 4
were seen to change nothing on nine levels. Breaking works out every transfer from the depths as
they stood, a cell with several steep faces giving or taking less over each; taken in reverse,
the faces give the same water to a rounding. Every pass of a substep now writes only its own
chunk's faces or cells, so step 6 would be a small change to `solver.rs` and `limits.rs`, if it
is ever wanted.

The drawing needs one thing of its own first: the snapshot of Q2, so that a surface
never reads the field while it steps.

## 8. Checked and ruled out

So that nobody spends time on them again:

- **The rebuild budget** as the cause of the holes. On the shipped levels no surface
  waits for more than a frame; only open floods outrun it (D8).
- **The change to four samples a pixel** (caef8be9, 29 December). It gave the terrain
  shader `centroid` inputs and not the water's, which looked like a cause of pinholes
  along the squares' edges. Views of the sea drawn on the Mac before and after it
  show fewer lone pixels now than then, and `centroid` on the water's inputs changes
  nothing. The rows of light dots the Linux box draws on the distant sea are that
  card's own.
- **Black pixels on falling water.** A line of 29 in a picture of the breach drawn on
  Armadillo. They come and go with unrelated changes to the shader, no value there is
  NaN, and the Mac draws none at six moments of the same scene: that card's own.
- **Ripples across the 8 m tiles.** Each tile carries its neighbours' outer cells, so two
  tiles interpolate their shared edge from the same numbers; over a sleeping neighbour
  the edge comes to rest at the still surface (`ripple_tiles.rs:610`).
- **The blend as what keeps the raft room's ring current going**, the guess at
  `WATER_FIELD_SPIKE.md:369`. After 40 rounds of random blasts 12 still ran two minutes
  later, 12 with F1's fix and 22 with no blend at all: the blend damps it. *Since the fixes it is
  gone: `water_fuzz` found it in 7 of 40 rounds before this branch and in none at its end. Which
  fix ended it was not traced.*
- **Lost or invented water.** The ledger balances to about 1e-11 m³ on every run.
- **Foam taken twice.** A cell can hand out more foam than it holds only when water
  leaves it by all four sides at more than about 8 m/s (`foam.rs`); on three levels over
  300 s no cell ever did.
- **A blast's hand-over** from terrain to water, two frames later, two blasts close
  together, and a restart: read through and sound, but for B7.

## 9. What was not checked

- The water's cost on the GPU, before or after any of the fixes. *Measured since (section 5).*
- The pictures with the prototypes were drawn on Armadillo. Each fault with a command
  above was seen on the Mac as well.
- F1's fix in play. It was judged by numbers on five levels and by pictures of one stream.
- Live play. Every number comes from the headless tools, at 60 fps unless it says so.
- The look of things (colour, foam patterns, spray), except where a picture showed a
  fault.
- Findings without ✔ are from reading only.

## 10. Suggested order of work

1. ☑ **Three small ones, for what is seen most**: F1 with F3's line (one line each,
   then a look at the rooms with streams); F2 (falls looked up by their lip, foam carried
   over); and D2 (one number, after a look at the GPU time of a close view).
2. ☑ **Make the rest visible (D6, B6).** The two probes as permanent audits, and the viewer's
   stamps. Everything after this can then be judged by a number and a picture.
3. ☑ **The seams (D1, D3, D4, D5).** One question, "does water fall over this edge?", asked of
   the field and of nobody else (Q1); each corner laid once and shared; border cells read
   from one snapshot (Q2). Prototypes exist for all four.
4. ☑ **The small faults that are sure**: B1 (one line), D9 (two), B4, F6, F7, B5, then F4 with
   F5.
5. ☑ **The performance work that needs no split**: surfaces read on threads (P1), the four
   savings of P2, then the momentum pass on threads (P1). Each with a test that the result
   is the same to the bit. Then measure again.
6. ☑ **The clean-up that splitting needs (section 7)**, starting with the test that pins
   the solver's results down. Worth doing for its own sake: Q2 and Q4 are where new bugs
   would come from.
7. **The split itself**, for the last millisecond, if it is still wanted by then.
   *Decided: not needed for a millisecond.*
8. ☑ **For you to decide**: B2 and B3 change how floating things feel, and P3 how the sea
   behaves. Each wants a play test. *Decided: all three are to be made.*

### What is left, and why

Looked through at the end. I would do none of it now:

- **The split (7).** The whole step takes 1.2 ms on island_sea and 2.1 on water_park, the momentum
  pass on its threads included. Spreading the passes still on one thread, the limits and the moving
  of the water, can save only a part of that.
- **Levels that open off steady (F9).** Of the 16 levels with pools, two still drift in the first
  minute: one of island_sea's drops 30 cm, and in water_park one rises 40 cm and one drops 8.
  Settling for longer costs loading time, and three ways of finding the steady level directly have
  failed before. Keeping the settled water on disk, as looks are, would do it: for when a level's
  play hangs on it.
- **What the seam audit still counts**, 3.2 m² a frame over all 41 scenes. Most of it is the thin
  end of a shore beside a lip. It lies along the flank of the falling curtain a few centimetres
  off, and the audit does not look for cover there; no picture shows a gap.
- **Uploading all the water when one surface changes** (`docs/TODO.md`), and the shores built again
  in quiet water (P4): all the renderer does for the water takes about 1.1 ms a frame.
- **Small things**: debris that soon stops turning in water (B7); two thresholds in the shader
  that no picture shows (D10).

What wants a look in play: floats, which bob now (B2, B3); the sea, which sleeps (P3); streams,
which stand 7 to 13 cm lower where I measured one (F1); and foam at 120 Hz (F3).
