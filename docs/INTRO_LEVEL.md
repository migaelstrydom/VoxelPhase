# Introductory level: brief

The first full level. It teaches the basics and is a demo of what is to
come: every core system is on show, at its simplest. The world and the goal
are in [WORLD_AND_STORY.md](WORLD_AND_STORY.md); the rules of play are in
[GAME_DESIGN.md](GAME_DESIGN.md).

## Shape

One floating island, its outer edge the void. A hub in the middle and four
areas off it, open in any order.

```
                          N
                    WATER (high)
                    icosahedron
                         ║ stream
   EARTH (raised)   ┌────╨────┐   BLOCKS (level)
   cube in a cave ══╡   HUB   ╞══ octahedron
                    │  lake,  │
                    │ temple  │
                    │ island  │
                    └────╥────┘
               ARRIVAL ╱ ║
              (start) ╱  CREATURE (sunken)
                         tetrahedron
```

`══` an avenue of cypresses; `║` the water area's stream, which is also its
avenue, and the creature area's avenue.

The greybox is `levels/intro.level.ron`; its header has the map and how each
solid is had.

## Scale

The player walks at 5 m/s. About 30 s from the hub to an area's solid,
but only about 80 m of it is distance: the rest comes from what is along
the way, things to collect and ground to find a way round.

| | Size |
|---|---|
| Hub | Lake about 30 m across; the temple island in it about 12 m across; a shore about 10 m wide all round. Hub about 50 m in radius |
| Hub shore to an area's threshold | About 50 m of avenue (10 s straight, longer with what is along it) |
| An area | About 60 m across; its solid about 30 m past the threshold |
| Island | About 320 m across |

Heights, relative to the hub's shore:

| Area | Height | Why |
|---|---|---|
| Water | +12 m | Its stream must run down to the lake |
| Earth | +6 m; a ridge at its back rises 10 m above it in a cliff | The cave is in the cliff |
| Blocks | 0 m | Its ledge gives the height |
| Creature | −4 m, a hollow | The roller rolls down into it |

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
| **Water** | The stream itself, shallow enough to wade, followed upstream | A fountain tower | A waterfall into a pool to swim in, things floating | The icosahedron under 3.5 m of water in a reservoir, its bed above the plateau, held up by its embankment: out of a swimmer's reach. Breach the bank anywhere and the moat round its foot takes the flood to the swim pool and down the stream into the lake, never over the plateau, where a sheet would spread and keep the field awake; the way to the solid opens | On the reservoir's old bed, seen once it is drained |
| **Earth** | A ditch with a freshly blasted face showing the layers, rubble on the near side | The cliff, with the dark mouth of its cave | A soft hillside to blast freely | The cube buried under the sand floor at the back of the cave: dig it out. (A plug is the arrival's lesson, so not repeated here) | Behind a face of earth, in a side chamber of the cave |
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
   and R reloads it. Get the layout and the walks right first.
3. **Dress each area,** one at a time.
