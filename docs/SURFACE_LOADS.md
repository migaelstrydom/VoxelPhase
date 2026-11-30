# Surface loads

> **Status: reviewed, partly built, parked.** Phase a (the gas's speed bound
> and fracture's single kick) is on main since 2026-11-30. Phases b to f are
> not started, and the open questions at the end still need answers. Parked
> until something in play needs a load read from the surface.

What a blast or a stream puts on a body, read from the body's surface: any body,
any source, through one small core. It replaces a blast's push sized from the
body's middle, and falling water's strike on a part's bounding sphere.

## Why

Two things in the engine push a body with a fluid thrown at it, and both read
the body at one point:

- A blast (`PhysicsImpulse::Radial`, `physics/impulses.rs`) gives a body its
  impulse per area taken at the body's centre, times the outline the body shows
  along the line from the blast to that centre (`silhouette::struck_area`).
  Where it pushes is found apart from how hard (`pressure::centre_of_pressure`).
- Falling water and jets (`water::falling::Strike`) strike each envelope part
  by the section of the stream that crosses the part's bounding sphere, along
  the water's velocity (`water::buoyancy`).

Reading a body at one point holds while it is small against its distance from
the source and the loading is the same across it. Where that fails:

- **A charge lying on a slab.** The line to the slab's middle grazes the slab,
  so the slab shows the blast its edge. A charge 5 cm over the top of a
  1.5 × 0.1 × 1.2 m slab, 0.37 m from its middle, gives it 296 N·s; over the
  middle, 3528 N·s.
- **A plate struck obliquely** is pushed along the blast's travel, not along
  its normal.
- **A jet** strikes a plank edge-on as hard as face-on (the bounding sphere's
  section), and pushes along the water's velocity.
- **A charge inside a crate of planks** pushes the crate as a whole and does
  not push its planks apart.
- **A light body** is thrown as fast as its impulse over its mass says,
  however light. Rubble caps its scree at 12 m/s for this
  (`rubble/spawn.rs`).
- **A blasted compound** that fracture splits is kicked twice. `split_off`
  gives each piece its parent's velocity after the blast (`world.rs`,
  `split_off`), and fracture's `kick` then adds the piece's own share of the
  blast again (`fracture/systems.rs`, `kick`).

## Goals

- **Any body:** every collider shape, declared bulk, compound, porous part, and
  a body resting on something.
- **Any source:** a blast round a point, a blast into a cone, a stream along
  its path.
- **Wrenches per collider,** so fracture reads what each part took.
- **Exact application:** linear and angular impulse, not an impulse at a
  point.
- **Calibrated far field:** a grenade knocks a standing body down from about
  as far as it does now.
- **Bounded cost:** a blast's loads on a rubble pile within a budget measured
  against today's.

Not here:

- **Drag on a body moving through the fluid it is in** stays on `DragArea`
  (`fluid_drag.rs`). That covers the air and immersion in water, every substep
  for every awake body, with empirical drag coefficients for steady separated
  flow. It is a different law at a different cost.
- **Buoyancy** stays volumetric (`water::buoyancy`).
- **Shielding by other bodies and by terrain:** see Later.
- **Harm from sustained loads:** see Open questions.

## The physics

A fluid loads a surface in two ways.

### Pressure

Pressure presses every face it reaches, along the face's inward normal, whatever
angle it arrives at: `dJ = p · dA · (−n)`. The gas and shock of a blast close
to its charge press this way.

- **The net is a difference.** Pressure that reaches a body's far side cancels
  what presses on its near side. So pressure moves a body only where its near
  and far sides see different pressures: close to the source, or for a body
  large against its distance.
- **The way round.** Each point of a part's surface is loaded by the pressure
  that has come the shortest way to it over the part's surface.
  - For a point the source sees, that is its distance.
  - For one it does not see, it is the path over the rim and across the
    surface: a geodesic, not a straight line through the part.
- **Consequences:**
  - A thin plank near a charge is nearly enveloped (the way round is short)
    and barely moves.
  - A slab under a charge is not enveloped (the way round its edges is long)
    and is driven down.
- **Sealed faces take no pressure.** A face pressed against something cannot
  be reached: another part of the same body, a body it rests on, the ground.
  Without this, pressure gets in through every joint of a compound and under
  every resting body.
- **A porous part takes none either.** Between its leaves the pressure evens
  out at once, and only the wind pushes it (`BulkShape::porous`).

### Flow

Flow carries momentum onto the faces that face it, and gives up its component
along their normal there; the fluid runs off along the face:
`dJ = q · cos²θ · dA · (−n)`. Here `q` is the momentum per area across the
flow and `cos θ = −n · travel`.

- **This is Newtonian impact.** It is exact for a jet striking a plate
  (`F = ρu²A_jet · cos θ`, along the plate's normal), and the standard model
  for impact loading and a blast's wind.
- **Each shape's share comes from its geometry:**
  - A ball takes half what a disc of its outline does.
  - A cylinder broadside takes two thirds of a board of its outline.
  - A plate takes nothing edge-on, smoothly. There is no cut-off at grazing.
- **It is not steady drag.** For a ball against a disc it agrees with drag
  tables (0.47/1.05 ≈ 0.45). For an oblique plate or a yawed cube it does not,
  since those coefficients come from separated flow round a body moving through
  a fluid it is in. That is why steady drag stays on `DragArea`.

### A blast

A blast is both laws at once, over milliseconds: a shock whose pressure is
steep near the charge, and the wind behind it, which reaches further. Both are
over long before a step ends, so a blast is an impulse.

**A body cannot be blown faster than the gas moves.** Over its positive
phase, the wind drags a body quadratically towards the gas's speed `u`. Let
`J` be the impulse the blast would give the body if it stayed still. Then the
body ends with

```text
Δv = (J/m) / (1 + J/(m·u))
```

- **A heavy body** takes `J/m`, as now.
- **A light one** takes `u` at most.

The whole wrench is scaled by the same factor, which keeps its line of action.
This bounds debris by the gas rather than by a cap.

**A blast is sized by its charge.** Hopkinson–Cranz scaling: a charge `W`
gives at distance `r` what the unit charge gives at `r/W^⅓`, with impulses
scaled by `W^⅓`, and speeds unscaled. So one profile of curves for the unit
charge sizes every charge from one number.

- **A charge into a cone** of solid angle `Ω` acts as `W·4π/Ω` within it.
- **A charge going off on a surface** is a hemisphere about the surface's
  normal: the ground turns back what would go into it.

### A stream

A stream is flow, over seconds: a fall, a spring's or pump's jet, the gush
through a breach in a dam.

- It is a force each substep, from how fast the water moves past each face.
- It is applied as drag towards the water's velocity, as strikes are now, so
  a body is carried at the water's pace and never past it.

### What the laws give

**Far from the source,** per unit impulse per area (`q = 1` square to the
flow), against today's outline law:

| Body | Today, along the travel | Flow law |
|---|---|---|
| Plate, face-on | 1.00 | 1.00 |
| Plate at 45° | 0.71 | 0.50, along its normal |
| Plate at 75° | 0.26 | 0.07, along its normal |
| Cube, face-on | 1.00 | 1.00 |
| Cube, corner-on (yawed 45°) | 1.41 | 0.71 |
| Ball of outline `A` | `A` | `A/2` |
| Cylinder broadside, outline `A` | `A` | `2A/3` |

The plate is 1 × 1 m and thin (its edge face is left out). The cube is 1 m.

**Near the charge,** with a peak of 2000 Pa·s (the grenade's before phase a).
The pressure reaches 1 m and falls off linearly; its falloff is a calibration
choice.

*Slab 1.5 × 0.1 × 1.2 m, charge 5 cm over its top.* Downward impulse, N·s:

| Charge over | Today | Wind | Pressure, free | Pressure, lying on the ground |
|---|---|---|---|---|
| The middle | 3528 | 80 | 1495 | ≈ 1700 |
| 0.37 m out | 296 | 74 | 923 | ≈ 1400 |
| 0.55 m out (near the edge) | 149 | 57 | 400 | ≈ 1100 |

- **Free in the air,** the pressure comes round the edges and under the slab,
  most where the charge is near an edge.
- **Lying on the ground,** the slab's underside is sealed.
- **Tiled:** cut into 2 × 2 tiles and not sealed at the joints, the same slab
  takes a sixth of the solid one's pressure.

*Plank 1.0 × 0.3 × 0.02 m, charge 0.4 m past its end and 0.1 m off its
plane.* Sideways impulse, N·s:

| Today | Wind | Pressure, the way round | Pressure, seen faces only |
|---|---|---|---|
| 7.1 (and 63.6 along it) | 7.1 | 2.9 | 104 |

*A 1 m crate on the ground, a charge 5 cm off its face at ground level.*
Pressure, N·s:

| | Sideways | Vertical |
|---|---|---|
| Unsealed | 276 | +169, lifted |
| Bottom sealed | 327 | −147, pressed down |

What the tables show:

- **The wind alone cannot push a slab under a charge:** it blows along the
  slab.
- **Pressure on the seen faces alone overstates** a thin body near a charge
  36 times. The way round is what makes the pressure term physical.
- **Sealing decides** whether a crate beside a charge is lifted or pressed
  into the ground.
- **A straight line from the rim to the point is not good enough** for the
  way round. It cuts through the part, giving 248 N·s against the geodesic's
  400 on the slab near its edge.

These figures come from numerical integration of both laws over finely cut
faces. The surface geodesics were found by a shortest-path search over the cut
surface.

## Generalising the source

| Source | Starts from | Pressure | Flow | Over |
|---|---|---|---|---|
| Blast round a point: a grenade in the air | Its centre | The shock: steep, short reach | The wind: radial, longer reach | An instant: an impulse |
| Blast on a surface: a grenade lying on the ground or striking a wall | Its centre, into the hemisphere off the surface | As above, as a doubled charge | As above | An impulse |
| Blast into a cone: a charge in a pipe or cave mouth, a muzzle | Its centre, within a cone with a soft edge | As above, concentrated by `4π/Ω` | As above | An impulse |
| Plane wave: a far-off blast arriving | A direction | As above | As above | An impulse. Not built until wanted |
| Stream: a fall, a spring's or pump's jet, a gush through a breach | Its section, along its path | None | Water at its velocity | Seconds: a force each substep |

### The gush through a dam

When a blast opens a hole in a dam wall below the waterline, the water field
already makes the hole a driven jet (`docs/WATER_FIELD_SPIKE.md`).

- **It leaves from the middle of the opening** at the speed its head gives
  it, √(2gh): 7 m/s under 2.5 m of water.
- **It is a stream like any other** and strikes by the flow law.
- **Its suddenness adds nothing of its own.** The first water slams onto a
  face at the water-hammer pressure `ρ·c·u`, but only until the pressure
  relieves sideways, about `r/c`. That gives `ρ·u·r` per area. For a 0.1 m
  jet at 7 m/s this is 22 N·s, about one frame of its steady push
  (`ρu²πr²/60` = 26 N·s).

So the gush is a stream from its first frame. What it does to a body is the
flow law over that body's surface:

- Face-on, the body takes `ρu²A_jet`.
- A slanted plate is pushed along its normal and turns the water aside.
- A jet off a crate's middle turns the crate.
- A body already moving with the water feels nothing.
- A body in the jet's path shadows the bodies behind it.

A body that plugs the breach is a different load: the head presses it into
the hole at `ρgh` over the faces the water wets. Volumetric buoyancy cannot
see that, since it assumes water all round. The same surface core could
carry it (see Later).

## Architecture

```text
   ImpulseSource (Blast)                       FlowSource (water's Stream)
   origin, wind_at, pressure_after, scale      crossing(facet): the part of it
        │                                      in the stream, the water there
        └──────────────┬───────────────────────────────┘
                       ▼
   the body's envelope (bulk.rs) ──▶ surface: each part's facets, cut to the
                       │             source's scale; integration points on them
                       ▼
   seals: facets pressed against another part, a body in contact, the ground
   shielding: a ray from the origin past the body's other parts
   way round: the geodesic over the part from the origin, round sealed edges
                       ▼
   per point:  pressure · A · (−n)   +   flux · cos²θ · A · (−n)
                       ▼
   BodyWrench: per collider, Wrench { linear, angular about the centre of mass }
        ├─▶ a blast: bounded by the gas's speed; applied once in the step's
        │            impulse stage → Shove { body, wrench }, which harm reads;
        │            fracture: each piece's own less what it inherited
        └─▶ a stream: water's force provider turns it into MediumDrag each substep
```

The module is `src/physics/surface_load/`:

| File | Holds |
|---|---|
| `source.rs` | `ImpulseSource`, `FlowSource`, `Wind`, `Crossing` |
| `blast.rs` | `Blast`, `Cone`, `BlastProfile`, `Falloff`: an `ImpulseSource` that replaces `PhysicsImpulse` |
| `surface.rs` | `Facet`, each `ColliderShape`'s facets and their integration points. Replaces `pressure::pressure_samples` |
| `seal.rs` | Which facets are pressed against something |
| `shield.rs` | What of a point's line from the origin the body's other parts block |
| `way_round.rs` | Geodesic distances over a part from the origin |
| `wrench.rs` | `Wrench`, `BodyWrench` |
| `load.rs` | `impulse_on`, `flow_on`: the core that the two sources share |

There are two narrow traits over one core. A blast and a stream share facets,
seals, shielding and wrenches. They differ in what they ask of a point and
over what time, so neither carries methods only the other needs.

### Interfaces

```rust
/// What strikes the surfaces it reaches once, in less than a step: a blast.
pub trait ImpulseSource {
    /// The box outside which it strikes nothing.
    fn bounds(&self) -> Aabb;
    /// Where its wave starts: the start of every way round, and of every
    /// line a part may shield.
    fn origin(&self) -> Point3<f32>;
    /// Its wind at `point`. `None` where it does not reach.
    fn wind_at(&self, point: Point3<f32>) -> Option<Wind>;
    /// Its pressure impulse, Pa·s, having come `path` metres from the
    /// origin, after leaving it along `leaving`.
    fn pressure_after(&self, path: f32, leaving: Unit<Vector3<f32>>) -> f32;
    /// The length over which what it gives changes near `point`: no facet
    /// there is cut wider.
    fn scale_at(&self, point: Point3<f32>) -> f32;
}

/// A blast's wind at a point.
pub struct Wind {
    /// The momentum it carries across each square metre square to its
    /// travel, Pa·s.
    pub impulse: f32,
    /// Which way it travels.
    pub travel: Unit<Vector3<f32>>,
    /// How fast its gas moves, m/s: no body is blown faster.
    pub gas_speed: f32,
}

/// What strikes the surfaces in it for as long as it flows: a stream.
pub trait FlowSource {
    fn bounds(&self) -> Aabb;
    /// The parts of `facet` inside the stream's section, each with the fluid
    /// there. Empty where it misses.
    fn crossing(&self, facet: &Facet) -> SmallVec<[Crossing; 2]>;
}

pub struct Crossing {
    /// The part of the facet the fluid crosses.
    pub polygon: SmallVec<[Point3<f32>; 8]>,
    /// kg/m³.
    pub density: f32,
    /// m/s.
    pub velocity: Vector3<f32>,
}

/// What a source put on a collider or a body: N·s and N·m·s from an impulse
/// source, N and N·m from a flow source.
pub struct Wrench {
    pub linear: Vector3<f32>,
    /// About the body's centre of mass.
    pub angular: Vector3<f32>,
}

/// A source's wrench on a body, per collider.
pub struct BodyWrench { /* (ColliderHandle, Wrench) per collider */ }

impl BodyWrench {
    pub fn total(&self) -> Wrench;
    /// What `colliders` took together: a torn side, for fracture.
    pub fn on(&self, colliders: &[ColliderHandle]) -> Wrench;
}

pub fn impulse_on(body: &BodyView, seals: &Seals, source: &dyn ImpulseSource) -> Option<BodyWrench>;
pub fn flow_on(body: &BodyView, motion: &Motion, seals: &Seals, source: &dyn FlowSource) -> Option<FlowWrench>;

impl PhysicsWorld {
    /// What `source` gives `body`, with its seals read from the world.
    pub fn impulse_on(&self, body: RigidBodyHandle, source: &dyn ImpulseSource) -> Option<BodyWrench>;
}
```

The supporting types:

- **`BodyView`** is a body's envelope, pose and centre of mass.
  `EnvelopePart` gains its collider's handle, so wrenches per collider come
  straight from the envelope.
- **`Seals`** says what presses on the body. The world builds it from the
  last step's contacts and the body's own parts.
- **`FlowWrench`** is a wrench and the `MediumDrag` that applies it.
- **`Shove`** carries its `Wrench` rather than a point, so a pure couple (a
  charge inside a crate) needs no point. Harm reads `wrench.linear`.

```rust
/// A blast: a shock and the wind behind it, from a charge.
pub struct Blast {
    /// Where it goes off.
    pub centre: Point3<f32>,
    /// How big a charge, in units of its profile's: 1 for a grenade.
    pub charge: f32,
    /// `None` all round. A cone concentrates the charge into it, and a
    /// hemisphere is a charge going off on a surface.
    pub cone: Option<Cone>,
    /// What the unit charge gives: the explosive's own curves.
    pub profile: BlastProfile,
}

/// Where a blast goes, other than all round.
pub struct Cone {
    pub axis: Unit<Vector3<f32>>,
    /// Full strength within it.
    pub half_angle: f32,
    /// Fading to none over this, beyond the half angle.
    pub edge: f32,
}

/// What a unit charge gives at a distance.
pub struct BlastProfile {
    /// The shock's pressure impulse, Pa·s, by the way round.
    pub pressure: Falloff,
    /// The wind's impulse across its travel, Pa·s.
    pub wind: Falloff,
    /// How fast its gas moves, m/s.
    pub gas_speed: Falloff,
}

/// `peak · (1 − r/reach)^exponent` within `reach`, none beyond.
pub struct Falloff {
    pub peak: f32,
    pub reach: f32,
    pub exponent: f32,
}
```

How the two sources plug in:

- **`Blast`** scales its profile by its charge (Hopkinson–Cranz, with the cone
  as `W·4π/Ω`). Its `scale_at` is the distance to its centre: a face near the
  charge is cut fine, a far one coarse. The impulse queue carries `Blast`s
  where it carries `PhysicsImpulse`s now. The tools' own `Blast` structs
  (`rubble_viewer`, `section_capture`) become this one.
- **Water's `Stream`** (`water/falling/streams.rs`) implements `FlowSource`.
  `crossing` clips a facet against the sheet's or jet's section; a jet's round
  section is taken as a polygon. It gives water at the stream's velocity there.

### Surface facets

`surface.rs` gives each envelope part as flat facets, each with its polygon,
outward normal and collider:

- **A box:** its six faces.
- **A hull:** its faces.
- **A ball:** a geodesic polyhedron, no facet wider than the source's scale.
- **A capsule:** strips round its axis for the cylinder, and its two ends as
  a ball's.

A blast integrates over each facet at Gauss points:

- **Cutting.** A facet wider than half the scale at it is cut further. A
  body's budget of points (1024) goes first to the facets nearest the origin.
- **Small facets.** A facet smaller than the scale takes one point, so a hull
  of many small faces costs a point a face.
- **What is sampled.** The wind needs only facets facing it. The pressure
  needs every facet within its reach, since the far side's pressure is what
  cancels.
- **Most bodies** in a blast are only within the wind's reach and cost what
  they cost now.

A stream does not sample at all: it clips each facet facing it against its
section. That is exact for flat facets, and a narrow jet's force does not jump
as it crosses sample points.

### Seals

A facet is sealed where it lies within a few millimetres of something:

- **another part of the same body** (a distance test against the body's other
  parts);
- **a body or the ground it touches** (from the last step's contact manifold:
  a facet with contact points on it, facing against the contact's normal).

A sealed facet takes neither pressure nor wind, and no way round passes over a
sealed edge. So:

- a tiled slab takes what a solid one does;
- a rubble boulder of abutting hulls is not blown apart from inside its
  joints;
- a crate beside a charge on the ground is pressed down rather than lifted.

### Shielding

A body must not take more for being cut into parts, so parts behind other
parts of the same body are shielded. Each integration point is tested by a ray
from the origin against the body's other parts, culled by their bounds:

- **Wind:** a blocked point takes none. A porous part lets `1 − solidity` of
  the wind through.
- **Pressure:** a blocked point takes the pressure that came the way round the
  part in the way, over its rim and straight through the air to the point.
  Porous parts do not block pressure.
- **A single part** has nothing to test against.

This is exact per point, and a source inside the body's bounds needs no
special case: a charge inside a crate of planks pushes each plank's inner face
outward, so fracture can burst the crate. Other bodies and terrain do not
shield, as now (see Later).

### The way round

On each part, the way round is the length of the geodesic from the origin to
each integration point, over the part's surface:

- **A box or hull:** a shortest-path search over points on the part's edges.
  A seen point is at its straight distance; an unseen one is the least of an
  edge point's distance plus the straight line across their shared facet.
- **A ball or capsule:** the tangent circle from the origin, then the arc
  over the surface.

Sealed edges carry no path. A charge between two parts of a body is handled
per point by the shielding above.

**A source inside a part.** A contact detonation placed on a surface sits a
hair inside it. Every face would face away and the part would be loaded from
within, which bursts a part rather than pushing it.

- A source within a few millimetres of a part's skin counts as outside it, in
  front of its nearest face.
- Contact detonations go off at the grenade's centre rather than at the
  contact point (`projectile/systems.rs`). That is where the charge is, but
  the same centre carves the crater (`explosion/systems.rs`), so this lands
  as a change of its own.

### Applying the load

- **A blast,** in the step's impulse stage, for each dynamic body within its
  bounds:
  - Its `BodyWrench` is bounded by the gas's speed at the body's centre.
  - The linear impulse is applied at the centre of mass and the angular one
    exactly.
  - It is recorded as a `Shove`.
- **Fracture,** after a split:
  - The piece's linear kick is `J_piece − m_piece · (ΔV + ΔΩ × r_piece)`.
    Here `ΔV` and `ΔΩ` are what the blast gave the parent and `r_piece` is
    the piece's centre from the parent's.
  - Its angular kick is `L_piece − I_piece · ΔΩ`.
  - A bond breaks on this differential impulse, in N·s: what pulls the piece
    from the rest. That is the unit contact blows are judged in
    (`fracture/components.rs`), and it replaces the reading of
    `per_area` at a point (`fracture/load.rs`).
- **Glass and cleave** read the blast's centre and its wind impulse per area
  at a point. Their thresholds move with the calibration.
- **Scree that is not a body** (`rubble/spawn.rs`) takes the wind at its point
  for its size and mass, bounded by the gas's speed, and keeps its 12 m/s
  cap (see Calibration).
- **A stream:** water's force provider calls `flow_on` once per body the
  stream crosses. This replaces one strike per part by its bounding sphere.
  - The force and moment come from the clipped facets, at the water's
    velocity relative to each.
  - The drag's linear stiffness is `ρ · Σ |w·n| · A` over the struck facets.
    Its velocity is the one at which the drag on the body's present velocity
    is that force.
  - The angular stiffness is `ρ · Σ |w·n| · A · |r × n|²` over the same
    facets, `r` each one's arm from the centre of mass. Its spin is the one at
    which the drag on the body's present spin is the facets' moment, as for
    the velocity.
  - Strikes now drive a body towards the spin at which its struck side moves
    with the water. About a rotor's axle that spin is zero, so it would brake
    a propeller that the facets' moment turns.
  - Bodies a stream crosses are taken in order along it. Each body's struck
    outline is taken out of the section for the bodies after it.
  - Clipping runs once a frame and the relative-velocity law each substep.

## Cost

**Today:** a single-part body costs one projected area, and a multi-part one
a silhouette union. Then 8 samples a part find the centre of pressure.

**Proposed** (estimates, to be measured):

| Case | What it costs |
|---|---|
| A part only in the wind's reach | Its facing facets, a few points each: about 12 on a box. Microseconds |
| A part within the pressure's reach | All its facets, cut fine near the origin, plus a shortest-path search over a few hundred edge points. Tens to a hundred microseconds. Few bodies are within a metre of a charge |
| A compound | One ray test per point against the body's other parts, culled by bounds. Rubble boulders are compounds of abutting hulls, so these are measured |
| A stream | Per frame, per body it crosses, its facing facets clipped. Per substep, the law at each piece |

The budget is the loads of the largest blast in `rubble_viewer`, held to what
its pile's loads cost now plus 1 ms. It is measured there and in `render_perf`.
If compounds exceed it, rays test a per-body bounding volume hierarchy.

## Tests

### Unit tests

The laws are checked on `PhysicsWorld::impulse_on`, without stepping, in
`surface_load/`.

How they are set up:

- **Each term alone.** A profile with no wind tests the pressure, and one with
  no pressure tests the wind.
- **Far-field ratios** use a blast 50 m away with a long reach, where the
  travel is parallel and the falloff flat.
- **Expectations** are analytic, or computed for the actual geometry by a fine
  reference integration in the tests' helper.

| Test | Holds when |
|---|---|
| Far-field shares | Against a face-on cube: a ball of its outline 0.50, a corner-on cube 0.71, a cylinder broadside 0.67, all ±2%. A 2 mm plate at 45° and 75°: `cos²θ` ±2%, along its normal within 3° |
| A charge over a free slab, pressure only | 1495, 923 and 400 N·s ±5% |
| The same slab lying on the ground | About 1700, 1400 and 1100 N·s ±5%: its underside sealed |
| A tiled slab of 2 × 2 tiles as one body | What the solid slab takes, ±5%. Fails without seals at the joints: a sixth |
| A crate beside a charge at ground level | Pushed sideways about 327 N·s and pressed down. Fails without seals: lifted |
| A plank, charge past its end, pressure only | 2.9 N·s ± 1. Fails without the way round (104), or with a straight line through the part |
| A crate of eight | 2 × 2 × 2 boxes as one body take what one box of their outline does, ±3%, with the blast 3 m and 1 m away. Fails with one shielding share for the body (90% at 3 m) |
| A charge inside a hollow crate | Six plates as one body: each takes its inner face's wind and pressure, ±5%, and the total is under 2% of their sum. Fails if the source in the bounds is shielded, or pressure leaks out through the crate's edges |
| A porous ball | The wind's push times its solidity, ±2%, and no pressure |
| A cone | Concentrated by `4π/Ω` on its axis, faded on its edge, none outside |
| The gas's speed | A 50 g shard beside the charge ends at no more than the gas's speed. A block the blast throws at a hundredth of the gas's speed takes `J/m` within 1% |
| Sampling | The default cutting is within 2% of a cutting twice as fine on the slab, the plank and a 128-vertex hull. The hull stays within the point budget |
| Wrenches | Per collider, they sum to the total. A pure couple is carried in a `Shove` |
| Carried over from `pressure.rs` | A blast does not spin a ball, spins a plank by its nearer end, and sweeps a standing body's feet |

### Bench scenarios

These are bodies moved by blasts and streams, stepped. They are in
`src/physics/bench_harness/tests/surface_loads.rs`, behind
`physics_scenarios`. Air is off (`Atmosphere::VACUUM`) so flight is
ballistic. Each asserts the blast's change of velocity in its step against
the unit tests' reference, and then the motion.

| Scenario | Set-up | Holds when |
|---|---|---|
| `blast_shapes` | A ball, a cube face-on and corner-on, a standing capsule and a hull rock, on the ground, in separate runs, with a grenade 3 m away | Each starts at its reference velocity. The ball rolls without slipping once landed. Nothing ends in the ground |
| `blast_plank_end` | A plank on the ground, across the blast's travel, its end 1 m from the charge | Its nearer end is thrown faster and it tumbles end over end |
| `blast_at_feet` | A standing capsule, the blast at ground level 1.5 m away | Its feet move faster than its head, and it falls away from the blast |
| `blast_slab_in_air` | The free slab, a charge 5 cm over its top 0.37 m out | It drops at its reference speed and pitches down on the charge's side |
| `blast_slab_on_ground` | The slab lying on the ground, a charge on its top | It is pressed into the ground and stays within 1 cm of where it lay. Nothing tunnels |
| `blast_crate_on_ground` | A 1 m crate beside a charge at ground level | It slides away without lifting more than 1 cm |
| `blast_shard_by_wall` | A 50 g shard 0.3 m from a charge, a wall 1 m behind it | Its speed is at most the gas's. It stays finite and on the near side of the wall |
| `blast_brick_wall` | A wall of separate bricks, 2 m from a charge; the top brick is tracked | The wall is thrown over, the top bricks furthest. Separate bricks do not shield one another (see Later) |
| `blast_porous_clump` | A porous clump of leaves, against a solid ball of its size in another run | It takes its solidity's share of the ball's wind, and drifts down under the air once it is on |
| `jet_on_plate` | A 0.1 m jet at 7 m/s onto a free 1 × 1 m plate | Face-on, 1539 N (`ρu²A_jet`). At 45°, 1088 N along its normal. Both ±3% |
| `jet_swings_hinged_plate` | A 400 kg, 1 m plate hanging from a hinge at its top edge, the jet 0.5 m below the hinge | It settles where `sin α = 2ρu²A_jet·h / (m·g·L)`, about 23°, ±2°. The jet's moment about the hinge is the same at every angle |
| `jet_off_centre` | A jet striking a crate off its middle | The crate turns as it is carried, its struck side going with the water |
| `jet_turns_propeller` | A rotor on a frictionless axle along a 2 m/s jet wider than it: four flat blades from 0.1 to 0.5 m out, angled 35° to the plane they turn in | It spins up from rest and settles at 8.5 rad/s ±3%, where the blades are edge-on to the water 0.34 m out. It stays at rest if the spin comes from where the struck side moves |
| `jet_carries_body` | A light box in a stream wider than it | It reaches the water's velocity and never passes it |
| `jet_in_series` | Two crates one behind the other in a jet | The back one takes only what passes the front one |

The harness needs three changes:

- `BenchSample` records the velocity, angular velocity and orientation as
  vectors.
- `external_impulses` returns blasts. It goes through an adapter until the
  callers move.
- `run_scenario` passes a scenario's force providers (`fn providers`, none by
  default) to the substep, for the stream scenarios.

## Calibration and what moves

**The wind's profile** is fitted so the player's figure (its declared bulk)
keeps its knockdown radii.

- **Both its peak and its exponent are fitted,** against today's push on the
  figure from 1 to 5 m, for blasts at ground level.
- **One scale cannot do it.** The scale that keeps today's push runs from 2.31
  at 1 m to 1.29 at 4.5 m. A single 1.6 gives 0.69 of today's push at 1 m and
  1.24 at 4.5 m.
- **The fit's worst error** is reported. The `harm_*` scenarios are the check.

**The pressure's profile** is set from the slab and plank cases, and from how
hard a charge lying on something should throw it.

**The gas's speed** cannot both keep the knockdowns and replace rubble's
12 m/s cap. The bound is soft, and the player sits between heavy bodies and
scree:

- A gas fast enough to leave the player's push alone (100 m/s at the centre
  costs it about 10%) still lets slivers by the charge fly at 25 to 40 m/s.
- A gas slow enough to hold scree near 12 m/s (about 15 m/s) costs the
  player 45% of its push. Raising the strength to make that up throws heavy
  bodies 2 to 4 times harder.

So the grenade's gas moves at 100 m/s at its centre, its strength is raised
from 2000 to 2250 Pa·s to give the player back exactly what the bound took
(the two fall off together, so this holds at every distance), and rubble
keeps its cap as a limit on how far debris reaches. Heavy bodies, and the
loads glass, cleave and fracture read, are 12% stronger for it. The physical
replacement for the cap is air drag on scree's flights (see Later).

Every reader of blasts moves, and is re-measured:

| What | Measured by |
|---|---|
| Knockdown radii | `character_viewer harm_*` |
| Rubble flights, and the audit for anything left standing | `rubble_scenarios` |
| A shrub blasted loose | `foliage_scenarios` |
| A branch's load by distance, and fracture's thresholds in their new unit | The plant and tower tests |
| Glass and cleave thresholds | Their tests |
| The tools that blast a world | `section_capture`, `traversal_perf` and `physics_perf`: run as smoke tests |

**Removed:**

- `PhysicsImpulse` and `impulses::Loading`.
- `PhysicsWorld::impulse_on_colliders`.
- `silhouette::struck_area`.
- `pressure.rs`.

**Kept:** `Silhouette`, `exposed_area`, and `DragArea`, for drag.

**Docs updated:**

- the blast and media bullets in `PHYSICS_ARCHITECTURE.md`;
- the shoves in `IMPACT_METER.md`;
- fracture's loads in `COMPOUND_PARTS.md`.

## Phases

Phase a needs none of the surface machinery. It went to main on its own, on
today's `PhysicsImpulse`.

The later phases are each a commit on a branch, which goes to main after
phase c, so the near field never ships without its pressure term: the
wind alone gives a charge over a slab's middle less than today does.

a. **The two faults that do not need surfaces.** Done, on main.
   - **The gas's speed bound.** `PhysicsImpulse::Radial` gains a gas speed
     by distance. Each body's impulse is scaled by
     `1 / (1 + J/(m·u))` before it is applied, and the angular impulse with
     it. Rubble's pieces take the same bound, under their 12 m/s cap
     (`rubble/spawn.rs`, `Launch::max_speed`), which stays.
   - The grenade's gas moves at 100 m/s at its centre and its strength goes
     from 2000 to 2250 Pa·s, which keeps the player's push (see
     Calibration).
   - **Fracture's kick counted once.** `kick` (`fracture/systems.rs`) gives
     a piece its share of the blast less what it inherited from its parent:
     `J_piece − m_piece · (ΔV + ΔΩ × r_piece)`. The group that stays is
     kicked the same way. Today's share is applied at the part's centre and
     carries no spin of its own, so a piece keeps the spin it inherits.
     Bonds are still judged as now.
   - Their tests: a 50 g shard beside the charge ends no faster than the gas;
     a block the blast throws at a hundredth of the gas's speed takes `J/m`
     within 1%; a blasted compound's pieces leave with what the blast gives
     each alone, not that and the whole's shove.
   - Rubble's flights and the `harm_*` scenarios are run again.
b. **The wind on surfaces.**
   - Build facets, shielding by rays, wrenches, and a `Shove` that carries
     its wrench. The gas's speed bound moves onto the `BodyWrench`.
   - Inside physics, `PhysicsImpulse::Radial` becomes a `Blast`; the callers
     are unchanged.
   - Add the unit tests and the harness changes, and calibrate the wind.
c. **Pressure:** seals, the way round, and its tests. Calibrate the pressure.
d. **The callers on `Blast`:**
   - fracture, with its bonds judged by the differential impulse;
   - glass, cleave, rubble's scree and the tools.
   - Then remove what is listed above, and add the blast bench scenarios.
e. **Cones,** and a charge going off on a surface as a hemisphere.
f. **Streams** on `flow_on`, with clipping, the order along a stream, the
   angular drag, and the jet bench scenarios.

Separately: contact detonations go off at the grenade's centre. This moves the
crater by about 5 cm, so the rubble and terrain scenarios are run again.

Later, each when something needs it:

- **Shadows from terrain and from other bodies:** a field of arrival
  distances round each blast within its pressure's reach.
  - It is filled outward from the origin through free cells, with terrain's
    triangles and other bodies as walls.
  - It handles concave statics, the ground and other bodies in one mechanism.
  - It cannot resolve a thin part's way round at any affordable cell size, so
    a part's own way round stays the analytic one above.
- **Plane waves.**
- **Air drag on scree.** Scree flies on gravity alone (`rubble/scree.rs`).
  Drag acts on a chip's area against its mass, the same `1/R` that launches
  the smallest fastest, so it would slow slivers within a few metres and
  could replace the 12 m/s cap.
- **Wakes in place of shadows.** A body in a stream cuts its outline out of
  the section for the bodies after it, which is right for a jet that it turns
  aside and wrong for air, which closes in behind a body within a few of its
  widths. A second crate above the first in an updraft would get no lift.
  - A shadow becomes a wake: the pieces of the section behind a body keep
    their place, at the slower `u · (1 − deficit(d))`, with `d` how far
    behind the body they are.
  - `deficit` falls from 1 to 0 over the source's recovery length: short for
    air, unbounded for a water jet.
  - `Crossing` already carries a velocity per piece, so only how the order
    along a stream is applied changes.
- **A body plugging a breach,** pressed by the head over the faces the water
  wets: a flow source's twin that gives pressure.
- **Harm from sustained loads.**
- **Wind:** a flow source of moving air, so that a windmill turns.
  - `Atmosphere` holds only a density, and `DragArea` pushes at the centre of
    mass and only slows spin. A wind on it would push a windmill over, never
    turn it.
  - The flow law turns one. A part opts in to catching the wind (a sail, a
    kite), and `DragArea` stops dragging it, so the air is not counted twice.
    Rubble keeps the cheaper law.
  - Four flat sails from 0.5 to 2 m out, angled 35°, in a 5 m/s wind: 43 N·m
    from rest, settling at about 50 rpm with the tips at 2.1× the wind. With
    no lift in the law, that is right for flat boards and slow for curved
    sails.
  - The wind wakes what it can move, or a windmill at rest never starts.

## Alternatives considered

- **Sample today's law at more points across the body.** It stays a flow
  along the travel, scaled by how squarely a face meets it, so a charge on a
  face gives the face almost nothing: 74 N·s on the slab where the pressure
  gives 923.
- **Pressure on the faces the source sees, and nothing else.** This was the
  first version of this design. It overstates a thin body near a charge 36
  times (104 N·s against 2.9).
- **The way round as a straight line from the rim.** It cuts through the part
  and overstates the far side's pressure: 248 against 400 N·s on the slab
  near its edge.
- **One shielding share for the body, from `Silhouette`.** This is the
  measure air drag averages over directions, and it is cheap.
  - It scales every part by one number, so the hidden back row's falloff and
    the front row's full pressure are both lost.
  - It gives a crate of eight 90% of one box at 3 m.
  - Rays per point replace it. `Silhouette` stays for drag.
- **Air drag's coefficients per part** (`DragArea::exposed`, with each part's
  own flow).
  - It reads a part at one point, so it cannot see a load that varies across
    a part.
  - Its coefficients describe steady separated flow, not a blast's wind or a
    jet.
- **A field of arrival distances as the only way round.** It is general, but
  at affordable cells (8 cm) a 2 cm plank is a wall a cell thick. The small
  difference between its two sides, which is all that moves it, is lost.

## Open questions

1. **Calibration.** Should the target be to keep the player's knockdown
   radii? Then round bodies take less than now and flat faces more.
2. **The grenade's pressure.** What reach and falloff should it have: about
   1 m, falling linearly or as the square?
3. **A grenade lying on the ground as a hemisphere.** With cube-root scaling,
   the doubled charge pushes about 26% harder and reaches 26% further in the
   open, before calibration.
4. **Shadows from terrain.** Should hiding behind a rock shield you from a
   blast?
5. **Harm from sustained loads.** Should harm judge a gush that pushes a body
   for a second? Today it judges hits and shoves only.
