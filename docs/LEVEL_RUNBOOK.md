# Level runbook

How a level part, the area that holds one solid, goes from an idea to `main`.
What to build by, the reach of a jump or the thickness of a dam, is in
`GAME_DESIGN.md` (Authoring rules); the tools are in `TOOLS.md`. This is the
order of work, and what each step has to settle before the next begins.

Agents can tell whether a level works. Only the user can tell whether it is
fun, and most of what their plays have found, no script could: a stage that
repeated another, a ride with nothing to do. So a layout reaches them as soon
as it can be won, and is hardened once they approve it. What could have been
found on paper must not reach them; now and then a fault that a sweep would
have found will.

```text
  card ──▶ paper ──▶ bare rooms ──▶ greybox ──▶ look ──▶ close
   │ user    │         │ user         │ user      │ user
   │ cuts    │         │ plays, cuts  │ plays     │ plays
   └ theme,  └ every   └ five or six  └ twice at  └ once the grey
     level     question  at a sitting   the most    box is approved
     of        answered
     difficulty
```

## 1. The card

One page, in `scratch/`, for the user to cut:

- **Theme**, in one sentence, and the difficulty aimed at.
- **What the solid needs**, such that only the theme gives it.
- **Five to eight variations**, each with the question it asks the player, why
  a grenade alone does not answer it, and where it comes from: a room that was
  played (with its verdict), or **new**.
- **The set piece**, and what the player does in it.
- **At most one new mechanic.** Everything else has been in a level before.

## 2. On paper

Answered in writing for the part and for each variation. "I think so" is a no,
and becomes something to probe or a bare room.

| Question | Where it was missed |
|---|---|
| Can the solid and the way out be had without the theme: straight, round the edge, by grenades? | The Banquet and the Cavalcade could both be walked past. |
| What does the player think about here that they did not in the stage before, **if they get it right at once**? | High Water's stage 4 had a question that only showed to whoever got it wrong. It played as stage 2 again. |
| What is the player doing, every few seconds? | The boat ride was a spectacle. It became a game when there was something to blast. |
| Does the ending need the thing the part is about? | The Banquet's peach and High Water's boat were both there to be looked at, until the solid took them. |
| What if the thing it needs is lost, or things are done in the wrong order? | One grenade threw the boat off the island. There are two now. |
| From where else can each obstacle be hit, all the way from the start? | M8's column could be hit from below from every later island, so M8 came first. |
| Is a wrong act fair: cheap to mend, or plainly the player's own doing? | M7, blasted too soon, loses the room, and the user calls that fair. |

## 3. Bare rooms

Every variation marked **new** is first a room of its own in `levels/rooms/`:
one screen, no art. Of High Water's five stages, two had no
played room behind them, and those were the two that failed. All of Peak to
Peak's did, and its grey box was approved at the first play.

- **Five or six at a sitting**, each with one line on what it asks. The user
  says keep, change or drop. Dropping most of them is the step working.
- **Probe the physics a room rests on.** Anything that floats, rolls, falls or
  is led about is run three times, from starts a little apart. What comes out
  differently each time is not built on: change the room so that it does not
  matter.
- A verdict goes into the room's row in `GAME_DESIGN.md`.

## 4. The grey box

The kept rooms, joined by motifs, with the solid in sight from the start. The
level's header says what its numbers hold and why, and a script in
`character_viewer` wins it.

**Before the user plays**, and no more than this:

- [ ] The script wins once, at 60 frames a second.
- [ ] `level_check` has no errors.
- [ ] Tried and failed: straight to the solid, round the edge, and without the
      thing the ending needs.
- [ ] Looked at: the opening view, and each stage from where the player enters.

Hand it over with what is untested said plainly.

**Ask after the play**, four questions at most: was it clear what to do; where
was there nothing to do; was anything annoying; how hard was it, low, medium or
high? Leave room for what was not asked: it has been worth more.

**Two plays.** Whatever the first finds is redesigned on paper, not tuned. A
part that is not approved at the second goes back to step 3 with the stage
that failed, or drops it.

**Once the layout is approved**, harden it, one time through:

- [ ] Rebased on `main`, and the numbers that matter measured **there**. New
      water made High Water's curtains hold the boat for a second or two
      instead of most of a minute.
- [ ] The script wins at 30, 60 and 144 frames a second, and ten times in
      twelve with its throws three degrees off.
- [ ] Tried and failed: a stair of craters, and from every rim.
- [ ] Left wrong on purpose: each obstacle uncleared, each dam let go too early,
      the key thing lost. Each has a way on, or a restart that the header names.
- [ ] The promises that took work are tests.

Code that came with the part is checked by what it touches, as any other
change is. The full suite runs once, on what is to be merged.

## 5. The look

Only for an approved grey box: `GAME_DESIGN.md`, "Making a played greybox
natural". A direction agreed first, then two rounds of pictures. The brinks are
measured against the grey box, for half a metre lost is felt in play and not
seen in a picture.

## 6. Close

Merged and pushed when the user says so; worktrees cleared; a line in the
record below. A fault that a play found becomes a question in step 2 if it
could have been answered on paper and none covers it; a box is added to step 4
only in place of another.

## When to stop

Measuring is where the time goes: one playthrough of High Water is six minutes
of game time, and one round on its boat took most of an afternoon.

- **Three sweeps over one number, and it is the design that is wrong.** Change
  the room so that the number matters less.
- **Ordinary play is what has to hold.** What takes a player trying to break
  the level gets a restart and a line in the header, not another sweep.
- **Two rounds to a builder**, then it is the user's to play, with what is weak
  said plainly.
- **Settled is settled.** Once a layout is called so, only faults change it.

## Difficulty

A guess from two parts, to be corrected with each one played. Count the stages
where:

| | Peak to Peak | High Water |
|---|---|---|
| a slip means falling into the void | nearly all | between the islands; elsewhere there is water below |
| something has to be done while moving | most | the ride |
| something attacks meanwhile | the piper | the piper, the fish-walker |
| the way is not the first thing one tries | M7, M8 | stage 4, the boat |
| **The user's rating** | **high** | **low** |

So far it is the void and the moving that seem to decide, not the thinking.
Medium: aim for about half the stages over the void, and the set piece plus one
more to be done on the move.

## Several at once

Not before a part has been approved within two plays by this runbook. Then up
to three, each with a builder of its own, and the user plays their bare rooms
and grey boxes in one sitting. Two sharing a new mechanic wait for each other.

## Record

| Part | Plays until the grey box was approved | What they found |
|---|---|---|
| The Banquet | 4 | Skippable; the peach not needed; an uneventful climb |
| The Cavalcade | 4 | Skippable; too few enemies on the way |
| Peak to Peak | 1, its rooms played before | None to mend; rated high |
| High Water | 3 | A stage that repeated another; a ride with nothing to do; the boat not needed; rated low |
