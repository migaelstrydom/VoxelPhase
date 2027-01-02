# Water as a Shallow-Water Field: Spike

Status: the game runs the field (§7). Play-tested and adopted; the hydrology
network (`archive/WATER_HYDROLOGY_DESIGN.md`) it replaced has been removed, and the
water tools run the field.

## 1. Why

Rivers in the network misbehave where stores meet. A grenade in a riverbed shows it
(`river_blast`, network):

| t (s) | above the crater | below the crater | what the network did |
|---|---|---|---|
| 0 | 8.738 | 7.324 | steady river |
| 10 | **9.454** | 7.271 | blast; the crater is a basin, the river above is cut to end in it |
| 14–32 | 9.454 | **dry** | the reaches below have no inflow and drain; the network is laid again 4 times as the crater's basin climbs the channel |
| 60 | 9.454 | 7.322 | the river above never comes back to its level |

Both causes are structural. A reach does not feel the level of the water below it,
and every span belongs to one store. A boundary that moves therefore changes the
topology, and the topology is rebuilt each time. Patching that took easing,
drowned/exposed relays, hysteresis bands, and exceptions to the "laid again"
invariant.

Decision 2 of the hydrology design ("no shallow-water dynamics") is dropped
(2026-10-08).

## 2. The idea

One cell per span, holding a depth. Faces join spans in orthogonally adjacent columns,
by the span graph's own rule, and carry a discharge. Nothing else is state: there are
no stores, links, routes or topology.

A cell's depth stands on its span's *bed*: the median height of the span's floor over
the column's 0.5 m square, by area seen from above. The span itself is found, and
remapped across edits, at the column's centre, but a centre sample on a terrace can
land on a riser and make a shelf the column mostly lacks, which held water up to
0.8 m above the drawn terrain and poured it as a sheet. An edit holds the bed at or
below its old height.

```text
  TerrainWorld ──▶ SpanRasteriser ──▶ SpanGraph ──▶ FieldCells (+ faces)
       │ edit           │ re-pair         │ remap        │
       └────────────────┘                 └── carry ─────┤
  Sources ── pour ──▶                                    ▼
  Sinks   ◀─ drain ──                         FieldSolver (awake chunks)
  Pumps   ── draw, pour ──▶                              │
                                       FieldScene ──▶ river pipeline
```

- **Pumps** (`water/field/pumps.rs`). A pump draws the water standing over its
  intake, up to its rate, and pours the same volume where its jet lands, so it
  makes no water and stops when its intake is dry. Its owner names it and moves
  it (`WaterWorld::set_pump`): `src/pump/` keeps one on each body that carries a
  `WaterPump`, wherever the body lies. A pump's jet is drawn and strikes bodies
  as a spring's does (`WaterField::jets`), and pushes the pump's own body back
  in the physics step (`pump::PumpRecoil`).

- **Flow law** (`water/field/solver.rs`). The local inertial scheme (Bates et al.
  2010), each face's water evening out its speed with that of the faces behind
  and ahead of it, after de Almeida et al.'s θ (2012). Momentum lives on faces, volume in
  cells. Each face moves the same volume out of one cell and into the other, so
  the ledger balances to rounding (1e-13 m³).
- **Limits.** A cell never gives more than it holds, nor takes more than fits
  under its ceiling, so a cave fills to its roof and no further. A full cell
  has room only for what it passes on, and that is cut where the cell beyond
  is full too, so where an inflow is cut the cells that give to it are fitted
  again, a cell further back along a run of full cells each time. Only the
  chunks round a cut are visited, and only for cuts of a centimetre's depth
  or more, which is the most a cell can stand over its roof. A face never
  runs faster than Froude 1, which stands in for critical flow over an edge.
- **A chunk gathers its own** (`cells.rs`, `flows.rs`). A chunk's cells are its
  ground, which only an edit changes, its water, and the flow over the faces it
  owns, to its +x and +z. It also lists the faces that reach into it from its
  −z and −x neighbours, so each pass of a substep writes only its own chunk's
  faces or cells and reads the rest as the last pass left it. The momentum
  pass, most of the work, runs on threads; the water is the same to the bit on
  any number.
- **Breaking** (`breaking.rs`). The flow law turns a slope into speed and
  loses none of its energy on the way, so a wave run up a wall comes back as
  high as it went. Where open water stands steeper than 0.6 across a face,
  deep on both sides and with no ledge between (the faces the solver found a
  step across are the only ones asked), half of what stands over that slope
  goes to the lower side each step and gains no speed by it: what a
  breaking wave loses to its own turbulence. What comes down over each face is
  worked out from how the water stood, so it does not matter which is taken
  first. Falls, fronts running out over
  a film and water under roofs are left alone.
- **Conduits** (`conduits.rs`). Water pressed against a roof has no surface
  slope for the flow law to read: two full cells stand level whatever pushes on
  them, so left to it a drowned tunnel passes nothing and two ponds joined
  under water never come level. A straight run of faces through full cells,
  from one cell with a free surface to another, is a conduit: its water moves
  as one column by the head between its ends against the loss at its mouth
  (Torricelli with a discharge coefficient of 0.8), and every face of it
  carries the same discharge. Its low end counts as no lower than the middle
  of the mouth there, so a hole that opens on air runs by the head over its
  middle. What a cell of it loses sideways, as beside a pocket that is not
  full, the faces before it bring in besides and those after it lack: left to
  drain, the cell came off its roof and the flow law filled it again, on every
  other step. It is not made up where water would have to climb to that cell
  from an end that stands lower than its roof: it would run round for ever.
  The solver notes the faces whose water stands against their roofs, and
  conduits are found again from those after each step. A run is one only while
  the water at one of its ends covers the mouth there; once it has sunk below
  that, air gets in and the flow law drains the tunnel. One that bends or ends
  blind is left to the flow law too.
- **Falls** (`falls/`). Water going over an edge flies. After each step the
  field finds its falls: every face pouring from water that `falls` to what lies
  across it (a step over 0.5 m off a floor standing 0.2 m or more above the water
  or the dry ground below), with the velocity it leaves at (its discharge over
  its depth, and the drift of the water behind it, evened out along the lip) and
  its arc followed column by column down to the water, the ground or the wall it
  meets. The solver sends a falling face's water into the air
  (`Face::flight`), not into the cell at the foot of the cliff, and the fall
  brings it down in the cells it lands in once the first of it has had time to
  get there: a breach's torrent lands metres out, a thick stream over the
  length of ground between where its underside and its top come down, and a
  ledge the arc clears stays dry. The water in the air is part of the field's
  volume. A fall has a life: found again where it was, it is the same fall,
  older; no longer found, it is *spent* and kept until the last of its water is
  down. So a new fall's curtain runs down from its lip, nothing lands or sprays
  before its water does, and one that stops falls away from the top. Landing
  water pushes the faces beyond where it lands the way it flies
  (`FieldCells::pushes`), to a metre a second at most and no harder than a 1 in
  20 slope would push back: the scheme carries no momentum downstream, so more
  would only heap the pool at the fall's foot. The solver notes the faces with a
  step across them as it steps, so levels without falls pay nothing. Water in a
  roofed cell with open water standing over its roof behind it is *driven*: it
  bursts out as a jet from the middle of the opening at the speed its head
  gives it, thinner than the opening by as much; jets side by side even out
  how thick they are and how high their tops stand, as falls do their
  velocities, though none is drawn down below its own hole's floor (round a
  corner, a jet's neighbour may come out of a hole a metre lower). A jet that meets the water outside before its top has dropped a
  quarter metre does not fly: its water runs on into that water, which the
  hole's head must then push aside. While the top of the hole it fills
  still stands clear of that water it is kept as a fall that is *drowned*
  (`Fall::drowned`), for the drawing alone: nothing of it goes into the
  air, and what it threw while it flew comes down first, where it was
  going. A fall knows how much of its opening it fills behind its mouth
  (`Fall::opening`): the whole hole, where it runs full. Open water standing over the top of the
  opening it leaves by drives itself the same way: a slot at the foot of a
  lake is a jet from the slot, not a fall off the top of the lake. What
  leaves over any face is no higher than the opening's roof. What draws a
  fall, what it strikes and where it sprays all read the same `Fall`.

  Falls that fly at each other across a gap, as water pouring into a hole off
  all its sides does, meet in the air and come down together (`Falls::meet`):
  each is slowed to land no further out than a point across the gap that
  splits it as their level momenta do. Flown through each other, they crossed
  and landed beyond the far side: out under the roof, where the hole opens
  into a cave, as a fan of arcs.

  A fall is judged afresh each step against a few lines (a least step, a
  jet's clearance over the water outside, whether the water behind a jet
  stands against its hole's roof), and the field at a brink rocks across them
  from step to step: by centimetres, and by tens of centimetres where a
  torrent bursts out into the water heaped at its mouth. Judged so, a fall was
  drawn one way and the other on alternate frames. So a fall found again is
  held to what it was by a margin past each line (`HELD_STEP`, `JetLines`);
  one whose face still pours its way, though it no longer meets its lines, is
  kept on as it was for 0.15 s (`GRACE`); and a fall found again takes up the
  discharge over its face over 0.05 s (`POUR_EASE`), since that rocks by a few
  hundredths on alternate steps and a jet's thickness and top are taken from
  it. Easing the fall's whole shape instead fed what its neighbours had evened
  it to back into it, and a jet's top crept down under its hole's floor.

  Water in the air comes down where there is room for it. Nothing falls into
  a cell filled to its roof, an arc that meets such water under a roof comes
  down before it as it would before a wall, and a cell under a roof takes no
  more than it has room for: the rest goes to the other cells the fall lands
  in, or stays in the air. A face sends no more into the air than has room
  to land (`Flight::room`): the falls landing in one body of roofed cells
  (those where they land and the roofed cells with room joined to them, but
  for the cells the falls leave and fly through) share its room as they ask
  for it, each less what it already has in the air; a body that opens onto a
  cell under the sky has room without end. So a jet into a full cave stops
  as any face into a full cell does, while a fall into a cave that carries
  off what lands in it pours unchecked. Counted only in the cells it lands
  in, the room choked every fall into a cave: a second's water in the air is
  more than a few cells hold, so the solver cut the face to nothing, the fall
  was not found the next step, and it came back the step after. The
  last water of a fall that has stopped backs up into the nearest cells with
  room, as a sheet a hand deep ring by ring (`BACKED_UP`), and what they
  still have no room for is shared out over all of them: poured whole into
  the first open cell it reached, it stood there as a column metres high. It
  does so as it comes due, a little each step: held until the fall's last
  step, all of it rose out of the cave at once. A
  fall holds its water in the air as one amount,
  brought down over the time it takes to fall; when its landing comes
  suddenly nearer that time shrinks no faster than time passes
  (`Fall::settling`), or seconds' worth of a torrent would come down in one
  step as a column of water.
- **Foam** (`foam.rs`). One number per cell, read only by what draws the
  water. It is made where water loses speed all at once: where a fall lands (by
  the power it lands with), where fast water runs into slower (the solver notes
  the faces running at 0.5 m/s or more, and only those are asked), and at the
  front of a surge over dry ground. It is carried cell to cell by the faces'
  discharges and fades to a third in 2.5 s. Only chunks that hold foam, or have
  something making it, are touched.
- **Edges.** The void takes a free overfall. The sea is a radiating (Flather)
  edge, so waves leave the map. A closed edge of a map with a sea is a wall below
  sea level and void above it.
- **Edits** (`remap.rs`). The rasteriser re-pairs the columns a blast touched.
  Each old span's water moves into the new span it has become: the one that
  holds its old floor, or, where the re-mesh has lifted that floor over the
  roof of a pocket under it, the one sharing most of its air. A blast only
  removes ground, so a floor that comes back higher, or a ceiling lower, was
  only triangulated differently, and both are held where they were: the
  water under a roof still fits there. What a new span still has no room
  for goes to the span above it. Foam and velocity go with the water. Faces
  are laid again only in the rebuilt chunks and the chunks owning faces into them,
  and carry what ran between the same two cells before. A rebuilt chunk's cells
  are counted afresh, so the edit says what each old one is called now
  (`remap::Renames`), by which the falls go on over their edges.
  Where a blast breaks through a pond's floor into a cave, two old spans
  become one, and nothing holds the upper one's water but the cave's floor
  metres down. Where it has further to fall than it is deep, that water falls (`dropped.rs`): it is in the air, part of the
  field's volume but in no cell, until it has had time to come down, and lands
  with the falls off the hole's edges, which are what is seen of it. The water
  at the hole's edges is still, and a fall is found by the water pouring over
  it, so it is set going (`set_off`): else a whole step's worth of it went
  straight to the foot of each before its fall was found. At a crater's edge
  it is not: the crater fills as deep water runs in, and slows it, where a
  fall would have thrown it all into the air first.
  An edit costs 1.7–2.2 ms: about 1 ms re-pairing, the rest carrying water.
- **Sleep** (`activity.rs`). An 8 m chunk sleeps after 2 s calm, and wakes
  once the water in any of its cells has risen or sunk 2 mm from where it went
  to sleep, whatever brought that about, or on an edit. Asleep it runs only
  the faces it shares with a chunk awake. Still water costs nothing.
- **The open sea** (`open_sea.rs`). What an island's springs pour out crosses
  the sea to the map's edge, too slowly to be seen, and would keep all of it
  awake. Chunks joined to the sea's edge by deep water sleep below 2 cm/s
  within 2 mm of sea level, and hold that level asleep: what runs into them
  counts as let out to the sea. They wake at 4 cm/s or 5 mm.
- **Load** (`fill.rs`). Every span's *spill level* is found first: the lowest
  surface it could keep, by Priority-Flood inward from every way off the map.
  A pool fills everything joined to its seed under `min(authored, spill)`, so
  a pool authored above its rim opens at its rim. The sea fills everything
  joined to its open edges below sea level. A level with springs then fills
  each hollow below each spring to the level of the pool authored in it, where
  that lies over its crest, or else to its crest plus a guessed weir head over
  its lip; wets the channel between them at normal depth; and runs (at most
  30 s in the game) to settle what those guesses got wrong. The authored pools
  are then stood at their levels again, since they took in and lost water while
  the streams filled, and the streams get 3 s to follow. The guess can be
  40 cm out, and a lake drains that for a quarter of an hour, so a fed pool is
  authored at the level `level_check` says it comes to rest at.

## 3. Results

`river_blast` on the field, against the table above:

| t (s) | upper | above | crater | below | lower |
|---|---|---|---|---|---|
| 0 | 9.544 | 8.832 | 8.261 | 7.401 | 6.687 |
| 10–40 | 9.544 | 8.832 | filling | 7.11 → 7.40 | 6.40 → 6.67 |
| 60+ | 9.544 | 8.832 | 7.895 | 7.404 | 6.687 |

The river above the crater does not move. The river below runs thin while the
crater takes the inflow, which is real: a fresh hole takes the flow until it is
full. It then comes back to its own level. The crater settles 0.37 m below the
old surface there because the blast lowered the bed, and its downstream rim is the
control now. The network gets that part right too.

On `river`, field and network agree within 4 cm everywhere: lake 3.299 vs 3.297,
upper 0.687 vs 0.679.

`cargo test --release --lib water_viewer::field_tests -- --ignored` checks:

- the river above a crater stays within 3 cm, and the river below returns within 2 cm;
- on every scenario, the ledger balances, no cell goes negative, and everything stays finite;
- still water does not move and sleeps;
- disturbed water (`sea_wall`, `spill_merge`) comes to rest and sleeps;
- a cave fills to its roof and no further;
- a pool fills its own hollow.

**Cost** (release, one thread, M-series): stepping takes 0.08–0.7 ms mean and
0.8 ms p99 at worst (`dam_break`, 64 chunks awake). Still water sleeps and costs
nothing.

## 4. What the bug hunt found

`water_viewer`'s catalogue now ends with eleven scenarios aimed at where a field
breaks (`water_viewer/hunt.rs`): a cliff fall, a dam break over dry land, a 30 %
chute, a diagonal channel, a one-column slot, a cave pool, eight blasts in fifteen
seconds, a sheet on a flat plain, a spring on a ridge, an island waterfall, and a
seiche.

| Found | Cause | Fix |
|---|---|---|
| The sea drained to −2 m | Closed edges drained the sea into the void | Below sea level a closed edge is a wall |
| The sea sloshed ±0.5 m for minutes | A fixed-level edge reflects every wave | Flather radiating edge |
| A lake authored above its rim filled the valley (19,000 m³) | The fill followed every span below the level | Priority-Flood that stops at the crest |
| The island's pond was never filled | A seed on a slope read as beyond a crest | Start the flood from the bottom of the seed's hollow |
| The tunnel's water stood at 4.35 m under a 3 m roof | Inflow was not limited by the ceiling | Each cell's inflow is limited to the room under its ceiling |
| Unlimited outflow from some cells | The limiter skipped cells in chunks just past the stepped ones | The limiter covers every cell a stepped face touches |
| Lakes jittered ±1.5 cm and shattered when drawn | The local inertial scheme oscillates over deep, slow water | Each face's water evens out its speed with that behind and ahead of it (θ) |
| A centimetre's seiche for minutes, never asleep | Nothing in the scheme stops a pond sloshing | A linear drag on slow, deep water that fades out with speed and depth |
| Films crept down slopes for ever | Friction grows without bound as a film thins | Water under 5 mm (never drawn) seeps away at 0.5 mm/s, booked as lost |
| A 30 cm mound under a source | θ cancels the outflow at a point source | A source pours over its landing cell and the cells around it |
| Films stood on steep banks beside a river, 15–30 cm above it | θ blended the river's discharge into the film's shallow face every substep, pushing water up the bank | Faces trade speed, not discharge |
| A river running diagonally stood 11 cm deeper than the same river along the lattice | θ blended each face towards the dry bank ahead of it | A dry neighbour face counts as the face itself, as a wall does (`bearing` scenario) |
| A stream left alone began to heave after a minute, by up to 60 cm (room W4), and deep, still water ran at 2 m/s (water_park) | Each face took up its neighbours' speed over its own whole depth, so a thin fast film set all the deep water beside it moving: momentum from nothing | Two faces trade speed over the shallower of their depths, so what one gains the other loses (`room_w4_stream` scenario) |
| A grenade beside a waterfall took part of it away for a second, and the foam off every 8 m chunk it touched | An edit counts a chunk's cells afresh, and the falls could not tell which of the new cells was theirs | The edit says what each cell is called now (`remap::Renames`); falls, foam, velocities and discharges go with the water |
| Water ran at other levels at 120 fps, and in slow motion was another water altogether | Faces evened out a share of their speed each substep, however short | They do so at a rate per second (`FlowParams::mixing`) |
| A cave filling from its blind end stood up to 16 cm over its roof | A full cell's room counted what it passed on, though the cell beyond took none | Inflows are fitted again against what the cells beyond take |
| Metres of water stood over the roof of a hole in a dam (`water_fuzz`) | A jet shut in by rock kept sending water into the air with nowhere to land, and its last water was forced into a full cell | A face sends up no more than has room to land; a spent fall's last water backs up to the nearest room |
| When a jet into a full cave stopped, up to 12 m³ rose at once out of the cave's mouth, a hand deep over some 200 cells (`water_fuzz` on W1 and W3) | A cell with no room took none of the fall's last water as it came due, so all of it was left for the fall's last step | What a spent fall's landing has no room for backs up as it comes due |
| Blowing through a pond's floor stood its water on the floor of the cave below at once, 2.5 m deep, 1.4 s before the falls came down (water_park's undercroft, in play) | An edit moved each span's water into the span that took it in, however far down its floor; and the first step's water over the new edges went straight to their foot | That water falls (`dropped.rs`); still water at the hole's edges is set going, so its falls are found at once |
| Water draining through a hole in a pond's floor into the cave below was drawn as a fan of arcs flying out under the roof, flickering, and on some frames not at all (water_park's undercroft, in play) | Streams off the hole's opposite sides flew through each other; landing under the roof, each fall's room was only that of the few cells it landed in, so the solver cut its face to nothing every other step | Falls flying at each other meet; the room is that of the body of roofed cells the water spreads through |
| A pocket a blast carved under W4's spring filled over its roof at the spring's rate (`water_fuzz`) | A source poured its share into each landing cell whatever room it had | A source pours as falls do, no deeper than a cell's roof; a pocket full to its roof chokes it, and it pours only as fast as the pocket lets water out |
| A hairline crack ran across the water from a cave's mouth (water_park's courtyard, in play), and dark wedges opened under W1's breach | A cell found the diagonal across a corner by its x side first: where a column round the corner held water under a roof and dry ground over it, one cell met the corner's water and its neighbour the ground, and the two laid their shared corner apart, by 0.4 mm to 0.8 m | Each column round a corner is reached from either side, and the soonest met taken |
| A breach's jets flickered at 30 Hz (W1, in play) | The water at the hole's mouth rocks by centimetres to tens of centimetres from step to step, across the lines a jet is judged by | A fall found again is held to by a margin, kept on through a surge for 0.15 s, and eases into its new shape |
| A cave's water stood 20 cm over its roof after a blast nearby | The re-mesh brought its ceiling back lower | A re-paired span's ceiling is held, as its floor is |
| A lake poured into a slot at its foot for ever and the pocket beyond never filled | The water left as a fall off the top of the lake and was set down on the lake again | Water leaves no higher than the opening's roof, as a jet where open water stands over it |
| The curtains' index list grew with every rebuild of the drawn rivers, six times too long after ten seconds over a breach, and all of it was uploaded (`water_fuzz`'s mesh audit; on main since 2026-10-12) | `RiverParts::join` cleared every list but the sheets' | It clears that one too |
| A sheet of falling water stood from a lake's surface down to a slot at its foot; a pocket's surface ramped up 12 m to the lake's (the mesh audit) | The slot's fall hung its curtain from the surface, and the two waters shared corners | A fall with its lip under the surface hangs from its own arc; water under a roof shares no corner with water over it |
| Water set down on top of a dam, over a hole 12 m below (the mesh audit, while trying a change) | A spent fall's landing was looked up by height, and a height inside the ground is answered with the span above it | The landing must have its floor under the water that lands; else the column the water came from takes it |
| Water ran over the top of W1's dam after a breach 12 m below it, and fell back down its face in thin falls | A jet's top, evened with its neighbours', stood in its own hole's roof, so its arc met a wall at once and all of it landed in one cell | The arc starts under the roof of the cell it comes out into |
| A lake's 11 m of water stood in a pocket a quarter metre high under it after a blast (`water_fuzz`, one seed in sixteen) | The re-mesh lifted the lake's floor over the pocket's roof, and the lake was mapped to the span holding its old floor's height: the pocket | An old span becomes the new one sharing most of its air; what a span has no room for goes to the span above |

## 5. Rendering

The field is drawn from a snapshot of what of it is seen (`water/drawn/`), one
surface per 8 m chunk; how is told in `rendering/water/README.md`, "The field".
In short:

- one quad per wet cell, between corners that every quad and shore of one water
  shares: a corner stands at the mean of the cells the surface runs on between
  there, each weighed by its depth. It does not run on across an edge water falls
  over, so a front running out over a floor slopes down to it and a step parts
  it;
- a curtain for each of the field's falls (section 4), hung from the cell's
  edge along the fall's arc down to where it lands, out at the lip where the
  lower column's own floor carries the ledge on (each span keeps a bed per
  quarter of its square for this). A fall's curtain shares its end strands
  with the falls its lip runs on into, so a lip's falls are one body
  (`rendering/water/curtain.rs`);
- a curtain shows only the stretch of its fall that holds water: each vertex
  carries when its fall began and when it stopped pouring, on the water's
  clock, and the draw cuts it ahead of its first water and behind its last;
- the foam riding each cell (section 2), carried on its corners and drawn as
  billows laced inside over water turned pale by the air in it;
- a curtain off the world's edge (the map's, or a floating island's rim)
  where a cell's water leaves through it: down to the sea's level past an
  open edge, or into the void where there is no sea, followed 30 m down
  (`VOID_DROP`) while it breaks up in the air from 14 m (`SHEET_BREAKUP`),
  with no foam under it and a haze where it is gone (the same `falls` rule,
  so water level with the sea draws none);
- a shore over each dry column beside the water, which the terrain rising through
  it cuts to the pixel.

Looked at and fixed:

- shards on a sloshing lake (corner heights disagreed between neighbours);
- stripes on a film on a slope;
- steps along a sloping bank;
- a staircase at every thin front;
- white "shore foam" over draining riverbeds (the cells read as still).

Open:

- **Shore foam covers wide shallow sheets.** It is the shader's rule for basins,
  where shallow means near a shore.
- **A sheet spreads as a diamond at first.** That is 4-connectivity showing; it
  rounds out within a minute.

## 6. Known gaps in the physics

- **Supercritical flow is capped at Froude 1.** A 5 m dam break's front runs
  4.5 m/s instead of about 14 m/s. The scheme is unstable above 1 without a
  better limiter or a Riemann-solver scheme. It is also why a fall's water
  cannot run away from its foot as a fast thin sheet: on a shallow floor it
  piles up there until it is deep enough to leave at Froude 1, and a narrow
  channel below a hole run full backs up to the hole.
- **A big breach throws the pool below it about.** Two grenades in W1's dam
  let some 37 m³/s into a hollow ten metres across. Its jets land in a few
  square metres, which stand a metre or two proud to shed that much, and the
  hollow sloshes from wall to wall every three seconds, a metre up and down,
  running up the dam and into the corners two to four metres over the pool.
  As each wave reaches the hole the jets drown, the column in the hole, still
  moving at the jet's speed, piles into the cells at its mouth, and the heap
  falls back as the next wave. Measured (`scratch` probe, 2026-11-19): the
  worst heap 4.2 m. Setting a drowned hole's water down along the jet's way
  through the pool, fanned out over eight metres, made that 3.5 m and the
  usual peaks a quarter lower; a quadratic drag a hundred times Manning's
  made them higher, since a heap sheds slower through it. Neither was kept.
  Letting water that stands too steep break (`breaking.rs`) is: over four
  such breaches, five centimetres apart, the worst heap came down from
  4.7 m to 3.4 m on average, and nothing reached the top of the dam. What
  is left is the slosh itself. What is missing is what a real plunge pool
  does with a jet: it takes its water in under the surface and loses its
  energy to turbulence. The scheme can only set water down on top.
- **Only a straight tunnel runs under pressure.** A conduit is one run of full
  cells along one axis. Round a bend, or through a flooded cave wider than a
  run, the water moves by the flow law alone, which passes at most Froude 1
  over the opening and nothing between two full cells.
- **The still drag is a gameplay term, not physics.** It is tuned so a
  centimetre's slosh dies in tens of seconds while rivers and sheets keep their
  speed.
- **Seep loss is always on**, against the hydrology design's decision 5 (loss off
  by default). It takes only water too thin to draw.
- **A sheet on open flat ground spreads for ever, and costs as it spreads.**
  A spring of 1 m³/s on a flat plain (measured 2026-12-07, release) wets a
  disc whose radius grows with √t: 31 m at two minutes, 52 m at five, 74 m
  at ten, a sheet some 4 cm deep. Every wet chunk stays awake, since the
  flow per metre of rim, Q / 2πr, stays above the calm threshold out to
  about 160 m, so the field costs about 0.1 µs a frame per wet cell: 8.5 ms
  a frame at ten minutes. Seeping deeper films would stop it, but not
  cheaply. With the film depth at 1, 2 and 3 cm the disc reached 70, 57 and
  45 m at ten minutes, the last nearly at rest (about 47 m). Still pools
  sleep and so never seep, and rivers lost at most 1 % of their water (intro's
  lake and swim pool stood within a millimetre), but sheets meant to run go:
  `w11_jet_lift`'s jet lands on a flat island top and runs off its edges as a
  sheet 1–3 cm deep, of which 6 %, 39 % and 99 % seeped away. And a seep caps
  the wet area in proportion to the inflow, not the cost. So the film depth
  stays at 5 mm; a level gives broad flat ground a way out (an open edge, a
  sink, a fall), and what would bound the cost is stepping far water at less
  fidelity (§8).
- **Sources pour into a 3 × 3 footprint** at the arc's end. There is no momentum
  from the jet.

## 7. In the game

`WaterWorld` holds the field; `WaterQuery` samples it (surface, bed, the cell's
velocity); the renderer draws it through `FieldScene` and the sea past the
map's open edges as the ocean ring. `water_perf` measures it on every water
level (release, one thread):

| level | opening | quiet, mean / p99 | blast frame | after the blast, mean / p99 |
|---|---|---|---|---|
| island_sea | 1.0 s | 5.2 / 6.2 ms | 9.5 ms | 6.0 / 7.8 ms |
| water_park | 2.7 s | 3.8 / 4.6 ms | 4.3 ms | 4.0 / 4.8 ms |
| thin_ice | 36 ms | 0.6 / 1.4 ms | 6.7 ms | 1.4 / 2.3 ms |
| swim_test | 15 ms | 0.2 / 0.6 ms | 3.2 ms | 1.8 / 2.7 ms |
| test_arena, subsidence, wrecking_yard | ≤ 0.12 s | ≤ 0.8 / 1.4 ms | ≤ 2.1 ms | ≤ 0.7 / 1.0 ms |

Each figure is stepping, carrying the water over the edit, and bringing the
drawn surface up to date.

Found getting there:

| Found | Fix |
|---|---|
| Rebuilding the whole surface took 86 ms a frame | A per-cell velocity table read once a step (it was quadratic per chunk); a one-way neighbour lookup in the mesher; per-chunk versions |
| `water_park` took 23 s to open (250 s of settling) | Fed hollows filled to a weir head and channels wet at normal depth before the run; a 0.1 s settle step |
| Pools authored above their rim drained at load; water behind a shoal was left empty | Spill levels from the map's edges in place of the crest rule |
| A spring's 3 × 3 footprint wet the bank above the channel it fell into | A jet's footprint spreads level and down, not up |
| A river between high walls was not drawn | A dry cell counts at most 10 cm below the water in a corner's depth |

Waves over the field (`water/waves.rs`): the network's ripple tiles and the
sea's swell, laid over the field's surface and carrying no water. A ripple
tile wakes on any of the field's water and is drawn on that chunk's own
surface. The current under it carries its ripples downstream
(MacCormack-corrected semi-Lagrangian, at most a cell a step), so on a
river faster than the waves a splash's ripples never reach upstream; they
die where the surface steps more than 15 cm between columns, down a fall
or through rapids. Bodies stir the water by how fast they move through it,
so one held in a river leaves a wake and one it carries does not. Water takes the sea's swell by how near sea level it stands, all of
it there and none 0.5 m above or below, so a lake above the sea stays still
and a river takes the swell up over its last stretch. The query adds both to
the surface, so floats ride what is drawn. A sample's surface is otherwise
its cell's, flat across the 0.5 m cell.

`skyway`'s pool was authored at 3.0 m in a channel that ran off both ends of
the map at its 1.0 m bed (the network found the same outlet and drained it
slowly; the field opened it empty). A sill across each end, level with the
canyon floor, now holds it: 1756 m³.

## 8. Not done

- a swell on lakes (the network gave large ones one);
- carried ripples ride at 70–85 % of the current and the shortest die
  sooner than on still water: what keeps them from smearing costs that;
- grenades do not ripple the water, only bodies moving in it;
- the GPU heightfield path for drawing;
- parallel stepping (what stands in its way is told in
  `WATER_REVIEW_2026-12.md`, section 7);
- far water stepped at less fidelity (half rate, or coarser cells): the only
  bound on what an ever-wider sheet costs (§6).
