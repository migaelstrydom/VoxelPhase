# Outcrops: how they could collide and break

The options weighed on 2026-12-18, in brief. Background, measurements and
spike A's tables are in `COLLIDER_FIT.md`.

The principle they are judged by: everything in the game is destructible or
a dynamic body. An outcrop should be a body that is fixed only while it is
held to the ground, and falls, rolls or shatters when the ground goes.

## The options

| # | Option | A body throughout | Where it stands |
|---|---|---|---|
| 1 | Hulls on a welded body | Yes | Built; runs today |
| 2 | Standing triangles, like terrain, with their own fracture | No | Measured (spike A) |
| 2b | Standing triangles, swapped for option 1 at the first break | No | Not built |
| 3a | A body with a triangle surface; hulls for its own contacts | Yes | Reasoned |
| 3b | The same; points for its own contacts | Yes | Reasoned |
| 3c | The same; a distance field for its own contacts | Yes | Reasoned |
| 4 | The rock as fine-voxel terrain | No | Not built |
| 5 | Make many hulls cheap | Yes | Not looked into |
| 6 | Change the art so hulls fit | Yes | Not built |

### 1. Hulls on a welded body

The look is cut into tiles, each one hull. A break frees tiles.

- Fitting within 3 cm needs 130 hulls on a plain dome and over 400 on the
  big one.
- At today's 31 to 112 tiles, a hollow is about 7 cm out, 12 to 21 cm at
  worst. Outward faces are within 2 cm.

### 2. Standing triangles

The whole rock is not a body. It collides as its triangles, the way terrain
does, and breaks into hull pieces.

- Spike A: within 1 cm, at an equal or lower frame cost than option 1.
- It cannot fall when its ground goes; it has to break up.
- Two representations of one rock, with a hand-over between them.

### 2b. Standing triangles, swapped at the first break

As option 2 while whole. At the first break, or when its ground goes, it is
replaced by option 1's body and breaks as today.

- The cheapest route to an exact fit on unbroken rocks.
- The fit is option 1's once anything has broken off.

### 3. A body with a triangle surface

One ordinary body, held by its weld as outcrops are now. It carries its
triangle surface, and anything convex (the player, a box, a creature, a
simple loose piece) meets those triangles, held or moving. This part reuses
the contact code terrain has.

Two surfaces of triangles cannot meet each other directly, so the variants
differ in how the rock meets terrain and other rocks:

- **3a, hulls.** The rock's tiles, as today. Nothing new to build for this
  contact. The error left: a loose rock lying hollow side down on something
  that pokes into the hollow floats by the hollow's depth (about 7 cm, 12 to
  21 cm at worst). A held rock, a rock on even ground and a rock in flight
  show none.
- **3b, points.** Points laid at a fixed spacing over the rock's surface,
  each tested against the other surface's triangles as a small ball is, both
  ways. The error is at most about a quarter of the spacing on a sharp edge
  (arithmetic, not measured). The big dome carries about 27,500 points at
  10 cm. Hulls stay as an outer bound for fast sweeps.
- **3c, a distance field.** The rock's points against the other's field: the
  clay an outcrop is sculpted from is already a distance function, and
  terrain is a density field. Gives a way out even from a deep overlap.
  Needs a stored field per rock and a new contact routine.

New in the engine for all three: a triangle surface as a collider shape in
a moving frame, sweeps against it, a held body as firm as terrain, and
casts, ledge probes and the planner seeing it. Unknown until built: frame
cost with a big rock moving, and for 3b and 3c how steadily a rock rests.

### 4. The rock as terrain

Each rock is its own piece of fine-voxel terrain. Colliding as drawn,
destruction and loose pieces becoming bodies all exist.

- Sculpted detail finer than a voxel is lost.
- It craters; it does not shatter.
- It cannot fall whole.

### 5. Make many hulls cheap

Raise what option 1 can afford. Whether the cost of many hulls is inherent
or a gap in the engine has not been looked into. Even then the big dome's
inner wall needs about a hundred hulls at 2 cm.

### 6. Change the art so hulls fit

Faceted rock, as the blocks already are. Gives up hollow, organic forms.

## Suggested order

1. Build 3a. It is the first half of 3b and 3c, and the rock's own contacts
   use today's code unchanged.
2. Look at how loose pieces lie after a blast.
3. Add 3b only if the float that is left shows in play; go to 3c only if
   points rest unsteadily.

Option 1 keeps running until then.
