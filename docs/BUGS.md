# Bugs

Things that are wrong in what is built, fixed apart from level work. What is
yet to be built is in [TODO.md](TODO.md).

Each entry says what is seen, where, why if that is known, and what fixed
would look like. An entry goes when its fix lands: the commit and its test
are the record. Numbers are not used again. **Next number: 4.**

| # | Bug | Found | Cause |
|---|---|---|---|
| 1 | Platforms flying over water stir it | Cavalcade, 2026-12-27 | known |
| 2 | Enemies go over edges | Banquet, 2026-12-27 | known |
| 3 | The mussel's bite does nothing | building the Banquet, 2026-12-27 | known |

---

## 1. Platforms flying over water stir it

**Seen:** in the Cavalcade (`levels/cavalcade.level.ron`, branch
`level-cavalcade`), as each fish or wagon goes round an end of the lake, the
water a metre or more below it is thrown about.

**Why:** `WaveBodyCoupler::update` (`src/water/coupling.rs`) takes a body to
be in the water when its centre less its `footprint_radius` is under the
surface. That radius is how far the body reaches *sideways*. A wagon's deck is
0.4 m thick and 3.5 m from middle to corner, so it counts as in the water from
3.5 m up; a ferry fish from 2.8 m. The straights run at 3.75 m and clear it.
The ends dip to 1.25 m, so there each one splashes as it comes down, then
leaves a wake. A deck 2.5 m up, given to the coupler in a test, makes a splash,
bobbing and a wake.

**Fixed when:** a body is in the water only where its shape reaches down to
the surface: `BodySnapshot` carries how far it reaches below and above its
centre, as it is turned, and the footprint only sizes the ripples. Anything
wide and flat, or tall and thin, is judged wrongly today, so look at rafts and
swimmers again after. Test: a wide, thin deck a metre over the water stirs
nothing, and stirs it once its underside is in.

---

## 2. Enemies go over edges

**Seen:** rollers roll off the edge of the ground they are on. In the
Banquet's bowl two of them were over a 0.7 m rim within 8 seconds, and are
kept in only by its being 2.5 m deep.

**Why:** nothing that steers a creature looks at the ground ahead. `brain.rs`
adds up seeking, circling, fleeing, wandering and keeping apart
(`src/creature/steering.rs`), and none of them knows of a drop. All that walk,
roll or hop steer through it, so all are open to it: the roller, the five on
stilts and the heart critter. Flyers and swimmers are not. A roller also has
speed to lose, so it must look as far ahead as it takes to stop, and its jump
and its lunge must look where they land.

**Fixed when:** a creature left to itself, or chasing, stops at a drop it
could not climb back from, or goes along it. It still falls when it is shoved
or blasted off, or when the ground goes from under it.

**To decide:** the bell-carrier is made to be beaten by leading it off a ledge
or into deep water (`src/app/creatures/bell_carrier.rs`), and the fish walker
to follow its quarry into water. If every enemy minds edges, the bell-carrier
can only be shoved off or have its footing blown away. Room C2 strands a
roller in a crater, so a roller must still go down into a shallow hole.

---

## 3. The mussel's bite does nothing

**Seen:** not in play; read in the code. The player can stand in a mussel as
it shuts and is not hurt.

**Why:** `SnapTrapSystem` (`src/creature/snap_trap.rs`) sends hit points to
`DamageQueue`, and nothing has hit points any more: what hurts the player is
`src/harm/`, which judges blows to their body.

**Fixed when:** the bite is a blow that harm judges, or holds the player fast.
Which is a design choice.
