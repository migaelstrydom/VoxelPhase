# Introductory level: brief

The first full level. It teaches the basics and is a demo of what is to
come: every core system is on show, at its simplest. The world and the goal
are in [WORLD_AND_STORY.md](WORLD_AND_STORY.md); the rules of play are in
[GAME_DESIGN.md](GAME_DESIGN.md).

## Shape

A main island with the hub in the middle and two areas on it, and two areas
on islands of their own, floating off its edge. All four are open in any
order.

```
                        WATER island (high)
                        icosahedron
                          ·  ·  hops up from the hub's north shore,
                           ·  ·    its falls pour into the void
                     ┌──────┴──┐
   EARTH island ·· · │   HUB   ╞══ BLOCKS (level)
   cube in a cave    │  lake,  │   octahedron
   (later; for now   │ temple  │
    on the main      │ island  │
    island)          └────╥────┘
             ARRIVAL ╱    ║
            (start) ╱     CREATURE (sunken)
                          tetrahedron
```

`══` ground the player walks, shaped by massifs; `·` a route of hops.

The empty space of the greybox goes: the islands float apart across the
void instead of standing apart across lawn, and the main island shrinks to
what the hub and its two grounded areas need.

Which areas float, and why:

| Area | | Why |
|---|---|---|
| Water | Floats | The highest area. A breached reservoir pours off the island's edge into the void, not down a moat |
| Earth | Floats | A rock in the sky with a cave in its side reads from the hub |
| Blocks | Grounded | Its solid asks for a 1.6 m hamper to be shoved to a ledge: ground to push across |
| Creature | Grounded | The roller must stay in its hollow |

The greybox is `levels/intro.level.ron`; its header has the map and how each
solid is had.

## Routes and pacing

**Falling is a restart,** as on every floating island. A beginner is served
by choice, not by a net: each floating area will be reached by several
routes, and the player takes the one that suits them, say a bridge the long
way round, a platform-fish to ride, and a run of hops. Several routes also
mean no blast can cut an area off. **The first route built is the Water
area's hops;** the others are added once its difficulty has been judged in
play.

**The hop route.** Mini-islands, platforms and short bridges from the hub's
north shore up to the Water island. Each hop holds something: a bauble, a
scroll, a sculpture, a shrub, a creature. It starts easy and ends harder:

- the first hops are over ground or a terrace below, so a miss costs a walk
  back, not the level;
- rises of 1.5 m or less (a jump catches 3.2 m), gaps well inside a standing
  jump at first, nothing that needs the running jump (over 9 m) at all;
- hops over open void come last, once the player has made a few.

**Pacing,** on every route, grounded or not:

1. Something to notice every 25 to 40 m of route: 5 to 8 s at a walk.
2. From each one, the next is already in sight: the player always walks
   towards something.
3. The kinds take turns: something to see, to take, to do, a threat. A row
   of shrubs meets rule 1 and is still dull.

The first two can be measured; `level_check` should report a route's
stretches that break them.

## Scale

The player walks at 5 m/s. About 30 s from the hub to an area's solid, of
which about 80 m is distance; the rest comes from what is along the way.

| | Size |
|---|---|
| Hub | Lake about 30 m across; the temple island in it about 12 m across; a shore about 10 m wide all round. Hub about 50 m in radius |
| Hub shore to a grounded area's threshold | About 50 m of shaped ground |
| Hub shore to a floating area | About 60 m of hops, climbing with the area's height |
| An area | About 60 m across; its solid about 30 m past the threshold |
| Main island | What the hub, Blocks, Creature and the arrival need: about 200 m across, not 320 |

Heights, relative to the hub's shore:

| Area | Height | Why |
|---|---|---|
| Water | +12 m | Its falls must reach the lake, or the void |
| Earth | +6 m; a ridge at its back rises 10 m above it in a cliff | The cave is in the cliff; low enough that its route mixes a level bridge with a short climb |
| Blocks | 0 m | Its ledge gives the height |
| Creature | −4 m, a hollow | The roller rolls down into it |

## Below and beyond

A skyline of other floating islands, far off and misted blue, so the haze
has something to work on and the void has a far side. Below, a layer of
cloud with gaps, and green rolling land far down seen through them: the
cloud keeps a fall honest (nothing down there promises a landing), and the
land gives the depth. Flocks of birds over the hub. None of it is reached
or collides.

## Arrival

The spawn is on a ledge in a dell on a rise to the south-west, about 40 m
from the hub. The dell's walls are 6.5 m, past a jump's 3.2 m catch; its one
way out is a cut towards the hub, and from the ledge the temple is framed in
the cut, over a plug of soft earth that fills it 4.2 m deep. The plug is the only fixed step: it teaches the two verbs every area
assumes, moving and throwing. Past it, everything is open.

## The hub

- The lake, the temple on its island, and the winged plaice circling over
  the water on a fixed route. The temple is reached by swimming or riding.
- The dodecahedron hangs high over the lake, on the plaice's route: reached
  only from its back. The plaice circles the lake, passing level with the top
  of a cliff on the north-east shore (the land rises there, and the lake cuts
  it sheer), where it is boarded. It climbs to 14 m over the south-west,
  where the solid hangs 2 m over its back: a jump. It is well out of reach of
  the temple's roof and the cliff.
- The lake drains through an outlet to a swallow hole, so the stream and
  the drained reservoir cannot raise it onto the lawn or wash the temple
  away. It can be taken at any time; the plaice is the hub's
  own lesson.
- A scroll hangs by the arrival's exit, the first thing seen past the plug.
- Four avenues of cypresses leave the shore, one to each area.

## The areas

Each area opens with a showpiece, a toy to play with at no stake, then
asks for its mechanic once to take the solid. Its threshold marks the area
without blocking it, and hints at what is inside. Its landmark is tall
enough to be seen from the hub.

| Area | Threshold | Landmark | Showpiece | The solid | The scroll |
|---|---|---|---|---|---|
| **Water** | The last hop, onto the island's lip, the stream running past it | A fountain tower | A waterfall into a pool to swim in, things floating | The icosahedron under 3.5 m of water in a reservoir, its bed above the plateau, held up by its embankment: out of a swimmer's reach. Breach the bank anywhere and the moat round its foot takes the flood to the swim pool and down the stream into the lake, never over the plateau, where a sheet would spread and keep the field awake; the way to the solid opens | On the reservoir's old bed, seen once it is drained |
| **Earth** | The crossing from the hub's west coast: a floating isle, a plank bridge to a second, then three hops up to the island's lip. A blast can take the bridge, but its 8 m gap is within a running jump | The cliff, with the dark mouth of its cave | A soft hillside to blast freely | The cube sealed in a stalactite hung from the roof of a cavern under the ridge, reached down a ramp from the mouth: blast it open, and the cube hangs where it was, in a jump's reach. (A plug is the arrival's lesson, so not repeated here) | Behind a face of earth, in a side chamber off the cavern |
| **Blocks** | A tumbled low wall of small marble ashlars, some fallen | A jagged tower of great ashlars, each set askew on the one below; a fallen column of drums at its foot | Ruins to knock about, to show off what the physics holds (some 200 loose blocks): a colonnade of drum columns, a running-bond ashlar wall with a breach and a timber one, pyramids of hampers, teetering stacks of every kind, a coral stair, a column of timbers crowned with coral to push over (the coral shatters), flesh-stone pods to burst | The octahedron on a ledge 4.5 m up (a jump catches 3.2 m); push a 1.6 m wicker hamper to its foot and climb | On a pillar 4 m up, with a 1.2 m timber: the biggest timber the hero can still shove |
| **Creature** | An arch through a giant cracked eggshell | An outsized fruit | A roller seen from a safe ledge before going down | The tetrahedron in a translucent fruit in the roller's hollow, walled 4 m so the roller stays in but for the ramp down. Blast the fruit open with the roller near, dodge the roller into it, or lure it up the ramp and away | In the hollow, for a second visit while the roller is elsewhere |

Each area also shows one more system, there to be noticed, not needed: a
tree to snap (earth), a glass pane (blocks), a trampoline by the pool
(water), a shrub to wade through on the way down (creature).

The avenues are not straight walks. Each has something to collect (a
scroll or two) and some ground to find a way round: a fallen trunk, a
rocky step, a boggy patch, a pair of shrubs to wade or skirt.

## What exists, and what is missing

Exists: the solids, scrolls, the temple, the brazier, the objective (all
five, then the goal; a ruined goal loses the level), cypresses, the plaice,
the roller, fountain towers, blocks, glass, trampolines, shrubs, trees.
The terrain format has heightfield landforms, basins and tunnels.

Missing, or to check:

- **The eggshell arch** and **an outsized fruit** as a landmark: new
  models, or the fruit spawnable scaled up.
- **A cave sealed by a plug of earth**, with the glow leaking through: a
  tunnel and a soft plug may be enough; to check whether light passes
  through cracks.
- **A plaice route with a solid on it,** reachable only from the plaice's
  back.
- **Cost at this scale.** Measured on the greybox (quick build, M1 Pro):
  the terrain builds in 4.4 s, 1.6 M triangles at 0.5 m voxels. Water is
  2.9 ms a frame, less than island_sea's 7.9. Rendering is the problem: the
  GPU takes 31 ms a frame, drawing 11 M triangles. The meadow is about 6 M
  of them, so the greybox has none. The reflection probes the solids,
  scrolls and brazier ask for cost 10 ms, since each face redraws the whole
  terrain. And a blast stalls about 250 ms in `terrain_update` and uploads
  260 MB (46 ms at 1 m voxels; 12 ms on island_sea), so something there
  scales with the segment's size, not the blast's.
- **Islands apart.** The water field is laid over every chunk of every
  segment (`SpanRasteriser::build`), so water can cross from one to another,
  though `LEVEL_SEGMENTS_PLAN.md` still says it cannot. The Water island is,
  for now, a second keel in the main island's segment; its stream falls off
  its south lip into the void, too far from the lake to reach it. That made
  the water cheaper, not dearer (`water_perf`, quick build, the reservoir
  breached: 1.5 ms a quiet frame against 3.2, 3.4 through the flood against
  4.7).
- **The cloud layer's cost:** a translucent sheet across half the screen is
  overdraw on a tiled GPU; measure it early, or make it cards with gaps.
- **Progress.** Nothing shows how many solids are left; over five solids in
  four areas that matters more than in a room.
- **Stand-ins.** The fruit is a sealed ice dome; the eggshell is a terrain
  arch; the steep-sided lake, dell, hollow and reservoir are short `Channel`s
  with wide beds, because a `Basin` only levels the inner half of its radius
  and makes a bowl.

## How it is built

1. **Greybox the whole island at once** (done; see above for what it
   measured): terrain shapes, lake, stream,
   cave, ditch, stand-ins for landmarks and thresholds, the solids in
   place. Checked with `level_check --svg` (map, reach, rest) and
   `level_viewer` from the hub: the temple and all four landmarks visible,
   the areas told apart.
2. **Play the greybox** with the live loop: only the level file is edited,
   and R reloads it. Get the layout and the walks right first. Played with
   outcrops added at the arrival, the hub and the rim (branch
   `intro-outcrops`): still lifeless. The ground is flat and its pattern
   repeats, the colours barely change, and there is too much empty space.
   Hence the floating areas and the pacing above.
3. **Greybox the Water island and its hop route,** with stand-ins on each
   hop. Played: the difficulty is right, and the water costs less than
   before (the stream falls into the void).
4. **The Earth island,** apart across a bay to the west, reached by a
   different crossing from the Water one: two isles joined by a plank
   bridge, then three hops climbing, one of them bare. Then **the other
   routes** to both islands, once a beginner has played the first.
5. **The main island shrunk to a cross:** the hub, a neck east to Blocks
   opening out at the ruins, an arm south to Creature and the Arrival's
   rise, with bays between. The walks to Blocks and Creature run between
   rocky banks, an outcrop on each walk's high side.
6. **Set pieces, built big:** one per area, assembled from parts with
   things at the player's size on them (doorways, stairs, railings), since
   size reads only against those; a scaled-up outcrop reads as a hill. They
   are routes and lookouts too. A tall one waits on a let-go compound
   feeling its own weight, or it hangs in the air once blasted at its foot.
7. **Below and beyond, then birds.**
8. **Dress each area,** one at a time. The ground's colour by area and the
   meadow's kind by area are one project, from one map of the ground.
