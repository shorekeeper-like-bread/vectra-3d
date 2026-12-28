# VECTRA-3D

[![CI](https://github.com/shorekeeper-like-bread/vectra-3d/actions/workflows/ci.yml/badge.svg)](https://github.com/shorekeeper-like-bread/vectra-3d/actions/workflows/ci.yml)
[![Live demo](https://img.shields.io/badge/live_demo-open-2ea44f)](https://shorekeeper-like-bread.github.io/vectra-3d/)

**[Try it in your browser](https://shorekeeper-like-bread.github.io/vectra-3d/)**: a desktop computer with a graphics card is best.

![Following a delivery drone over the city](docs/images/city.webp)

<details><summary>The same city at night</summary>

![The city at night, with street lights and lit landing pads](docs/images/night.webp)

</details>

A deterministic 3D city with autonomous drones and road traffic, and a scene editor inside it. TypeScript, Three.js on
WebGL2, hand-written GLSL, React.

Drones are rigid bodies flown by four motors and a cascaded PID controller. They plan their way through a voxel octree and
avoid each other with ORCA. Vehicles follow a lane graph with signals, IDM and lane changes. Mathematics, ECS, collision
engine, path planning and controllers are written from scratch; there is no physics or path-finding library in it.

## Run it

Needs Node 22.12 or newer and a browser with WebGL2.

```
npm install
npm run dev          http://localhost:5173
npm run build        type check and production build into dist/
npm run preview      serves dist/ on http://localhost:4173
```

Checks:

```
npm run typecheck
npm run lint
npm run test         unit and adversarial tests (Vitest)
npm run e2e          Chromium against dist/ (Playwright); build first
npm run verify       all of it
```

`npm run e2e` uses the graphics card. With `VECTRA_GL=software` it runs on the processor instead, in a
smaller window and without the frame-time test; that takes about 10 minutes. If Playwright has no browser yet: `npx playwright install chromium`.

## Controls

| Keys and mouse | |
| --- | --- |
| Left drag, right drag, wheel | look around, move sideways, zoom (speed in free flight) |
| `1` `2` `3` `4` | orbit, free flight, follow the drone, cockpit |
| `W` `A` `S` `D` `Q` `E`, `Shift` | free flight, faster |
| `F` | frame the selection |
| `Space`, `.`, `[` `]` | pause or play, one tick, slower and faster |
| `Q`, `W` `E` `R`, `G` | select; move, turn, size; snap to grid |
| `B` `N` `K` `V` | add building, no-fly zone, drone, vehicle |
| `P` | waypoint for the selected drone |
| `X` or `Delete`, `Esc` | delete the selection, cancel |
| `Ctrl Z`, `Ctrl Shift Z` | undo, redo |
| `Ctrl S`, `Ctrl O` | save the scene to a file, open one (or drop it on the page) |
| `?` | this list |

`W` `E` and the other letters mean the gizmo unless the camera is in free flight.

**Things to try.** Select a drone, press `3`, and change its gains, weaken a rotor or send a gust in the inspector. Put a
no-fly zone in front of a flying drone and watch it plan a new way. Switch on "Octree: occupied" and drag a building.

## Architecture

```mermaid
flowchart TD
  subgraph editor["src/editor"]
    UI[React panels] -->|commands| Studio
    Studio -->|snapshots, 12 Hz| Store[Zustand store] --> UI
  end
  subgraph engine["src/engine"]
    Engine[engine.ts: owns the frame] --> Loop[fixed 60 Hz loop]
    Loop --> Sim[simulation.ts]
    Engine -->|interpolated by alpha| R[renderer: WebGL2, GLSL]
    Sim --> AI[ai: octree, Theta*, ORCA, missions, traffic]
    Sim --> Phys[physics: BVH, SAT, solver, drones, wind]
    Sim --> Proc[procedural: city, lane graph, signals]
    AI --> Core[core: math, ECS, events]
    Phys --> Core
    Proc --> Core
  end
  Studio --> Engine
```

Everything below `simulation.ts` is plain TypeScript without DOM, three.js, clock or `Math.random` (ESLint enforces it), so the
whole simulation also runs in Node, where most tests run it.

| Folder | Content |
| --- | --- |
| `src/engine/core` | vectors, quaternions, boxes, noise, ECS on typed arrays, fixed-step loop, events |
| `src/engine/physics` | BVH, spatial hash, narrowphase, contact solver, drone and its controller, vehicle, wind |
| `src/engine/procedural` | buildings, city, lane graph, traffic lights |
| `src/engine/ai` | octree, 3D planner, path following, swarm avoidance, missions, traffic, routing |
| `src/engine/renderer` | sky, facades, shadows, reflections, bloom, instancing, cameras, debug views |
| `src/editor` | studio, gizmo, picking, commands, scene files, panels, charts |
| `tests` | `unit`, `adversarial`, `e2e` |

One tick runs: missions and routes → traffic and flight control → physics and collisions → replanning → telemetry.

## The mathematics in short

| Part | Method |
| --- | --- |
| Rotation | exponential map, normalised every step; implicit gyroscopic term that cannot gain energy |
| Broadphase | BVH with surface-area heuristic and local edits; spatial hash for what moves |
| Narrowphase | separating axes with clipped manifolds; swept sphere by Newton iteration on a convex distance, so nothing tunnels |
| Contacts | sequential impulses at 240 Hz, Coulomb cone, separate position correction |
| Drone | `F = k_f ω²`, `τ = k_m ω²`, rotor lag, quadratic drag, gravity, wind with boundary layer, turbulence and wakes |
| Control | position → velocity → attitude → body rate → mixer; each integrator stops while its axis is saturated |
| Traffic | kinematic bicycle, IDM under Gipps' safe speed, MOBIL, junction reservations |
| Airspace | octree of 4 m voxels with 4 m clearance; Theta* and string pulling; identical to a rebuild after any local edit |
| Swarm | ORCA in 3D, half-space linear programme, flight levels by heading |
| Sky | single scattering through Rayleigh, Mie and ozone layers plus multiple-scattering table, the same on CPU and GPU |

Formulas, constants and reasons: [docs/PHYSICS_AND_MATH.md](docs/PHYSICS_AND_MATH.md). Also
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md), [docs/RENDERING_BUDGET.md](docs/RENDERING_BUDGET.md),
[docs/EDITOR.md](docs/EDITOR.md) and the log of the work with everything found on the way, [PROGRESS.md](PROGRESS.md).

## Measurements

Production build in headless Chromium, i7-14650HX, RTX 5050 Laptop, 27 December 2026. City of 14×14 blocks with 1 009
buildings, 40 drones and 260 vehicles. The display limits the frame rate to 60 per second.

| | |
| --- | --- |
| Frame time over 480 frames | median 16.7 ms, worst 16.8 ms |
| Whole frame at full load, tick included and GPU waited for | 2.9 to 3.5 ms at 1600 × 900, 4.8 to 5.5 ms at 2560 × 1440 |
| Draw calls, triangles | 42 and 1.2 million; 65 calls with all debug views on |
| Tick in the browser | 0.9 ms on average |
| Tick in Node by number of vehicles, median | 260: 0.4 ms, 1 000: 1.7 ms, 2 800: 4.2 ms |
| Dragging a building, octree and paths updated live | 60 FPS |
| Speed 4×, following a drone, 3 minutes | 44 617 ticks, 232 deliveries, no contact, no near miss, no drone lost; heap stays at 12.6 to 13.5 MB |
| Garbage | 63 kB per frame for the whole page, interface included |
| Six cities in a row, all debug views on | same number of geometries, textures and programs each time |
| Skyscraper placed on a flight path | whole edit at most 6.4 ms |
| Sky table on the GPU against the CPU | largest difference 0.2 % |
| Size | 1.13 MB, 333 kB compressed |
| Tests | 318 unit and adversarial tests in 31 s, 8 end-to-end tests in 1 minute |

## Limits

- Two runs agree bit for bit only within one JavaScript engine, because `sin` and `cos` may be rounded differently elsewhere.
- The fleet stays on the ground above about 7 m/s of wind (at 10 m height, turbulence 0.25).
- Trees and lamps are no obstacles for drones. No tree is taller than the lowest flight level.
- Rain changes light, streets and reflections, not the grip of the tyres.
- A vehicle in front of which a building appears stops harder than its brakes allow, so that it does not overlap.

## License

[Apache License 2.0](LICENSE).
