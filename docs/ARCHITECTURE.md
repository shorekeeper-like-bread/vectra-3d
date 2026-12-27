# VECTRA-3D Architecture

## 1. Layers and dependency rule

```
┌──────────────────────────────────────────────────────────────────────────┐
│ src/editor/      React + Zustand studio UI, commands, serializer files   │
│                  reads throttled snapshots (12 Hz), writes via commands  │
├──────────────────────────────────────────────────────────────────────────┤
│ src/engine/engine.ts     owns the frame: loop → simulation → renderer    │
├───────────────────────────────┬──────────────────────────────────────────┤
│ src/engine/renderer/          │ src/engine/simulation.ts                 │
│ Three.js / WebGL2 / GLSL      │ headless world: builds the city, owns    │
│ reads RenderState buffers     │ the ECS, schedules every system          │
├───────────────────────────────┴──────────────────────────────────────────┤
│ src/engine/{ai, procedural, physics, core}   pure TypeScript, no DOM     │
└──────────────────────────────────────────────────────────────────────────┘
```

Dependencies only point downwards. `core`, `physics`, `procedural`, `ai` and `simulation.ts` never import
`three`, React, the DOM, `Math.random` or a wall clock. ESLint enforces this (`eslint.config.js`), so the whole
simulation runs in Node, which is how Vitest proves it.

## 2. Conventions

| Topic | Rule |
| --- | --- |
| Units | metres, seconds, kilograms, radians, newtons |
| Axes | right-handed, **Y up**. Body forward is **+Z**, body left is **+X** |
| Heading ψ | rotation about +Y, `forward = (sin ψ, 0, cos ψ)` |
| Traffic | drives on the right: lane offset direction is `forward × up` |
| Quaternion | `(x, y, z, w)`, body → world |
| Matrices | column-major, compatible with WebGL |
| Angular velocity | stored in the **body frame** |

## 3. Time

`FixedTimestepLoop` (`core/loop.ts`) owns an accumulator. `FIXED_DT = 1/60 s`, `maxFrameDelta = 0.1 s`,
time scale `0, 0.25, 1, 2, 4`. Simulation state is a function of `(initial state, tick count, command history)`
only: wall time decides *how many* ticks run in a frame, never *what* a tick does. When a frame cannot afford all
its ticks the surplus is dropped and counted (`droppedTime`), so the simulation slows down instead of spiralling.

Rendering reads two snapshots of every moving entity (`TransformHistory`: the last tick and the one before) and blends
them with `alpha = accumulator / FIXED_DT`. An entity that is new in the last tick is not blended with whoever had its
index before.

## 4. ECS

- **Entity**: 31-bit integer, `generation << 20 | index`. The lowest free index is always reused, which makes
  allocation independent of the delete history and therefore reproducible after undo, redo and load.
- **`SoAStore`**: one typed array per field, addressed directly by entity index, plus a presence byte. Growing the
  world reallocates the arrays, so systems re-read `store.field` at the top of every run and never cache it.
- **`Query`**: ascending list of entity indices owning a set of stores. It is rebuilt only when the world structure
  version changes, so the steady state allocates nothing and iteration order never depends on history.
- **`Scheduler`**: fixed stage order, stable order inside a stage.

```
INPUT_AI → CONTROL → PHYSICS → NAVIGATION → RENDER_SYNC → TELEMETRY
```

| Stage | Systems |
| --- | --- |
| `INPUT_AI` | reaction to edits (flights checked, vehicles under new buildings removed), wind and time of day, drone missions, size of the traffic |
| `CONTROL` | path following → avoidance → outer loop of the flight controller; traffic: routes, junction reservations, IDM, lane changes, steering |
| `PHYSICS` | drones: motors, aerodynamics, inner loop, continuous collision detection, contacts, impulse solver |
| `NAVIGATION` | flight plans, in the order in which they were asked for and within a budget per tick |
| `RENDER_SYNC` | `TransformHistory`: the last two poses of everything that moves |
| `TELEMETRY` | drones in the air, smallest distance, mean speed of the traffic |

`Simulation` (`simulation.ts`) builds the city, owns all of this and is the only thing the renderer and the editor talk to.

### Component stores

| Store | Fields (main ones) | Owner |
| --- | --- | --- |
| `transform` | `px py pz qx qy qz qw` | drone physics, traffic |
| `body` | `vx vy vz`, body-frame `wx wy wz`, `mass`, contact bits, `asleep`, impact speed | drone physics |
| `rotor` | speeds `w0..3`, commands `c0..3`, efficiencies `e0..3`, battery `energy` | drone physics |
| `control` | mode, set-point, velocity reference, integrators, filtered derivatives, commanded force and attitude, gains | flight controller |
| `air` | wake factor, air velocity of this tick, gust in progress | drone physics |
| `vehicle` | lane graph position, speed, steer, reservation, lane-change state, timers | traffic |
| `route` (map) | road ids to the destination | traffic |
| `nav` | mission state and timers, home and destination pad, goal, state of the flight plan, current leg, whether the first leg leads out of a zone | mission manager |
| `path` (map) | waypoints `x y z x y z …` | mission manager |
| `building` | centre of the base, heading, size, style, seed, district | city generator, editor |
| `zone` | centre of the base, heading, size | editor |

All floating-point state is `f64`: rounding to `f32` between ticks would make a saved scene diverge from the running one.

Variable-length data (drone paths, vehicle routes) lives in `MapStore`s with explicit clone/serialise functions.

### Allocation discipline

The tick must not create garbage. Three V8 facts, all found by measuring, decide how hot code is written:

1. **Class fields must never start as `undefined`.** With `useDefineForClassFields` a declaration such as `x: number;`
   is emitted as `x;`, V8 then stores the field as a tagged pointer for the life of the class, and every write of a
   double allocates a 16-byte heap number. The flag is therefore off in `tsconfig.json`. This one line took the contact
   solver benchmark from 22 kB to 0 bytes per call.
2. **A double that crosses a call V8 does not inline is boxed**, as an argument and as a return value. Queries and
   solvers pass `Vec3`, `AABB` or a `RayProbe`, and leave results in fields or typed arrays.
3. **Reused result objects are class instances, never object literals.** Literals that begin with the same keys share
   their hidden class. Two component stores with a column called `x` turned the field `x` of an unrelated
   `{ x: 0, z: 0, … }` scratch object into a tagged pointer, and traffic went from 0.2 kB to 2.9 kB per tick.

Module-level scratch vectors hold the intermediate values of leaf functions. `tests/adversarial` measures heap growth
per call for ray casts, sweeps, SAT, the solver, the spatial hash, noise and ECS iteration.

## 5. Static world

`StaticWorld` (`physics/staticWorld.ts`) is the single source of truth for solid geometry. Every building expands
into yaw-rotated boxes through **one** function, `expandBuilding(spec)`; the renderer, BVH, octree and collision
code all consume that same list, so rendered geometry and colliders cannot diverge.

```
change of a building or zone → Simulation.sync(index)
    ├─► StaticWorld + BVH      old boxes out, new ones in                O(log n) each
    ├─► Octree.update          the voxels around both places             a few ms at most
    ├─► RoadObstacles.update   lanes under a building end in front of it
    ├─► PadRegistry.rebuild    pads, and whether a drone can reach them
    └─► at the start of the next tick: flights are checked, vehicles under the footprint removed
```

Boxes carry flags: `SOLID`, `NO_FLY`, `GROUND`. Physics queries mask `SOLID`; navigation queries mask
`SOLID | NO_FLY`. A `tag` says what a box is to its building (podium, helipad, antenna …).

The id of a box follows from its owner and its position among the owner's boxes, never from the history of edits.
Contacts are resolved in id order and pads are identified by it, so a loaded scene has to hand out the same ids as the
running one it was saved from.

## 6. Editing, undo and persistence

Every mutation is an `EditorCommand` (`execute` / `undo`) that touches only its target entity and what `sync` derives from
it. What the simulation makes of an edit is not part of the command: at the start of the next tick a signature (hash of all
buildings and zones) is compared with the one that all flights were last checked against. If they differ, flights that are
no longer clear are planned again, deliveries to pads that are gone are redirected, and drones and vehicles that a wall now
stands in are removed. An edit that has been undone by then leaves no trace at all.

`Simulation.serialize()` writes the scene as JSON: city parameters, every component row, wind, time of day, targets,
totals and the signature. Nothing else is state: traffic signals are a function of the tick, random choices of seed, entity
and tick, and pad reservations live in `nav`. Loading a scene and running *n* ticks yields the same hash as the original
after the same *n* ticks. That property is tested, not assumed.

`Simulation.hash()` is a 64-bit FNV-1a over the canonical bytes of all stores and of that remaining state. It backs the
determinism, undo/redo and round-trip tests. Two runs agree bit for bit within one JavaScript engine; `Math.sin` and its
kind may differ in the last bit between engines, and the runs then part ways.

## 7. UI bridge

The engine never calls React. At 12 Hz it publishes an immutable snapshot into a Zustand store and pushes samples
into preallocated ring buffers that the profiler draws on a 2D canvas. React re-renders on snapshots, never on frames.

## 8. Resource ownership

Each renderer module implements `dispose()` and owns what it creates. City regeneration disposes the old city layer
before building the next one. `renderer.info.memory` must return to the same geometry and texture counts after every
regeneration; the E2E suite asserts it over five seeds.
