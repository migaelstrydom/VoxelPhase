# Levels of detail for models

Status: V1 (2026-12-04): the renderer's choice, and the brazier as the
first recipe. Superseded as a way of making levels by sculptures
(`docs/MODELLING_DESIGN.md`): `ModelRecipe` and `Model::from_recipe` are
gone, and a sculpture makes every level. The choice below still holds.

## Concepts

```text
  Sculpture ──sculpt──▶ Model { parts (finest), coarser: [DetailLevel] }
                                                    { model, deviation (m) }
                                     draw_model ──DetailSelector──▶ the level drawn
```

- **A model is made again, not simplified.** Its maker is asked for it at
  a coarser `Detail` (each step doubles the grain) and runs its whole
  recipe there: a clay skin cut from a coarser grid (`Clay::skin_at`),
  fewer sides round a strand (`Detail::count`), and whatever it paints,
  appends and splits off afterwards. Only the maker knows that recipe.
- **Every level has the finest's parts and primitives**, in the same
  materials, so a level is drawn with the same part transforms.
  `Model::from_levels` panics if one does not.
- **Deviation** is how far a level's surface may stray from the finest's,
  in metres. The recipe states it (for a clay skin, about a cell, plus
  anything it moved on purpose, such as the brazier's thickened bowl).
- **Choice** (`rendering::detail::DetailSelector`): the coarsest level
  whose deviation spans at most a pixel from the camera, measured to the
  nearest of the model's bounds. 1 px at 1080 rows and the game's 45°
  field of view is 1304 px per metre at a metre: the brazier's 15 mm and
  36 mm levels take over at about 20 m and 47 m.
- **A recipe decides its coarsest**: where its form still holds
  together. Its tests check that with `MeshPrimitive::pieces` (nothing
  breaks off) and `MeshPrimitive::euler_characteristic` (no wall wears
  through; see the brazier's `every_level_holds_together`). Where a thin
  wall would wear through, the recipe thickens it at coarser detail, out
  of sight (the brazier's bowl, inward under the coals).
- **A recipe makes each level where it will be drawn.** Nothing edits a
  model after it is made, so every level is placed alike: the brazier's
  recipe takes the origin its body is centred on and makes every level
  about it.
- Shading that reads the grid's cell (clay's occlusion reach) is held to
  the finest grid, or a level would darken differently and pop.

## Brazier

| level | triangles | deviation |
|---|---|---|
| finest | 175k | 0 |
| 1 | 45k | 15 mm |
| 2 | 13k | 36 mm |

At the third step the legs break apart (12 pieces from 3); the coarsest
is two. `visual_bench objective` shows the levels side by side
(`brazier_levels`); `render_perf` counts `coarser models`.

## Open

- **Every model a recipe.** `Model::flat` still makes models with no
  coarser levels. Converting the other makers (creatures' clay, strands,
  plants' bark and crowns, scrolls) and then making a recipe the only way
  to build a drawn model is the goal.
- **Per-pass choice.** The shadow pass and probe faces draw the level
  the scene chose. Probes (32×32 faces) should take the coarsest, and the
  shadow pass a level by its texel size. That waits on per-pass culling.
- **Popping.** A level switches outright. A dithered cross-fade over a
  short band of distance is the intended fix.
- **Leaf crowns** do not coarsen like solids; they need fewer, larger
  leaves or a shell at range.
- **Runtime-made pieces** (fracture, cleave) have no levels.
