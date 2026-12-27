# VECTRA-3D Progress

Measurements: Windows 11, Core i7-14650HX, RTX 5050 Laptop, Node 26.13. Times are single-threaded.

## Phase 0 – Architecture and scaffold ✔

- Vite 8, React 19, TypeScript 6 (`strict`, zero `any`), Tailwind 4, Vitest 5, Playwright 1.65, ESLint with type
  information. ESLint also forbids `Math.random`, wall clocks, the DOM and `three` inside the simulation layers.
- `docs/ARCHITECTURE.md`, `docs/PHYSICS_AND_MATH.md`, `docs/RENDERING_BUDGET.md`.
- Resolved: npm's `.cmd` shims break on the `&` in the project path; `scripts/fix-bin-shims.mjs` repairs them.

## Phase 1 – Math, ECS, collision engine ✔

**Modules.** `core/math` (Vec3, Quat, Mat4, AABB, OBB, Ray, Mulberry32, simplex noise with analytic gradient),
`core/ecs`, `core/loop`, `core/events`, `physics/bvh`, `physics/spatialHash`, `physics/collision`,
`physics/contactSolver`, `physics/staticWorld`.

**Proofs (56 tests).**

| Claim | Evidence |
| --- | --- |
| Quaternion invariants | 100 000 compositions, norm error < 1e-12 |
| BVH = brute force | 1 000 random scenes before and after 25 live edits each, plus 400 lattice scenes with touching faces and ties |
| SAT has no false result | 60 000 random pairs + 40 000 near-parallel pairs against an independent polygon-clipping oracle |
| No tunnelling | 5 mm sheets at 50, 300 and 3 000 m/s, 900 shots of 40 ticks |
| Contact solver | linear and angular momentum conserved to 1e-9, Coulomb cone, restitution height, 5-box stack for 20 s |
| No allocation in hot paths | heap growth per call measured for ray, sweep, corridor, region, SAT, solver, hash, noise, ECS |

**Benchmarks (3 000 boxes).** bulk build 58 ms · ray cast 200 m 3.0 µs · sphere sweep 2.3 µs · region query 1.6 µs ·
move one building 10 µs · SAT manifold 1.4 µs · hash rebuild of 300 items 8.6 µs.

**Adversarial review: found and fixed.**

- Every `Vec3` write allocated 16 bytes, because class fields were emitted as `x;` and started as `undefined`.
  `useDefineForClassFields: false` took the solver benchmark from 22 kB to 0 bytes per call.
- Region queries with NaN bounds returned every box; rays with an infinite direction hit everything at distance 0.
- The implicit gyroscopic step gained 0.016 % energy for violent tumbling; ω is now rescaled whenever energy grows.
- Box stacks crept 0.5 m in 20 s: cold-started sweeps had not converged. The solver now iterates to a tolerance.
- 23 deliberate faults were injected into the engine. Five survived the first version of the tests (ray ties, touching
  faces, friction limit, slerp direction, renormalisation); tests were added until all 23 were caught.

## Phase 2 – Drone flight, wind and traffic ✔

**Modules.** `components`, `physics/droneSpec`, `physics/windField`, `physics/droneController`, `physics/dronePhysics`,
`physics/vehiclePhysics`, `procedural/roadGraph`, `procedural/trafficLightSystem`, `ai/groundRouter`, `ai/trafficSystem`,
`core/heap`.

**Proofs (119 tests in total: 99 unit, 20 adversarial).**

| Claim | Evidence |
| --- | --- |
| Drone reaches and holds its target | 10 000 ticks of hover and waypoint steps, error < 0.5 m, also in turbulent wind; no NaN or infinity |
| Traffic neither collides nor locks up | 50 vehicles, 5 000 ticks: no overlap, nobody runs a red light, everybody keeps moving |
| Traffic at its limits | streets filled to capacity, two and four lanes, 3×3 to 8×8: 0 collision events, nobody crosses the centre line |
| No tunnelling | drones against a 2 cm sheet at 60 to 120 m/s |
| Crowds stay stable | 60 drones thrown at each other gain no energy and end up apart |
| No allocation | 120 vehicles 0.2 kB per tick, 30 drones 1.3 kB per tick |

**Step response.** 40 m step in calm air: settles in 7.7 s without overshoot. 5 m step: 1.7 s. One rotor at 50 % thrust:
holds. Gust of 15 m/s: 1.25 m off; 25 m/s: 4.2 m off. Wind 8 m/s with σ 0.3: 0.81 m rms. Wind 10 m/s with σ 0.4 is beyond
the thrust of the airframe.

**Benchmarks.** 50 vehicles 49 µs per tick, 110 vehicles 99 µs, 300 vehicles 290 µs. Road graph of 14×14 blocks: 110–160 ms.

**Throughput** (junction passes per vehicle and minute): 3×3 blocks with 50 vehicles 1.9–2.3, 5×5 with 180 2.3, 8×8 with
200 3.4. It halves between 40 % and 70 % occupancy and is zero at 94 %, so the population is capped at 50 %.

**Adversarial review: found and fixed.**

- Vehicles creeping up to the stop line were braked with up to 88 m/s² when their reservation was returned. The hardest
  braking in 5 networks is now 8.5 m/s².
- Lane changers got stuck across two lanes for up to 100 s, 15 to 59 % of the lane-change time. A vehicle now pulls out only
  if its front corner clears what stands ahead and there is room to finish. Share standing halfway: 0 to 2.1 %.
- A vehicle could be spawned onto the tail of one that was just entering the junction.
- The traffic loop allocated 5 kB per tick because doubles were boxed at call boundaries.
- NaN or infinite waypoints reached the integrators.
- Drones leaning against each other kept waking each other for ever.
- A drone tumbling at 10 to 50 rad/s wound its rate integrator up to 70; it now stays below 8.4 and recovers with half the
  height loss.
- 44 deliberate faults were injected. The first version of the tests missed 21 of the first 35; tests were added until all
  44 were caught.

**Known limits.** An obstacle that the editor drops 0.6 m in front of a vehicle at 10 m/s stops it at once, because not
overlapping wins over comfortable braking. A drone that leaves the world falls for ever; since phase 3 the mission manager writes it off.

## Phase 3 – Metropolis, octree, swarm ✔

**Modules.** `procedural/building`, `procedural/cityGenerator`, `procedural/roadObstacles`, `ai/octree`, `ai/pathfinder3D`,
`ai/pathFollower`, `ai/velocityLp`, `ai/swarmAvoidance`, `ai/pads`, `ai/missionManager`, `core/transformHistory`, `simulation`.

**Proofs (225 tests in total: 186 unit, 39 adversarial).**

| Claim | Evidence |
| --- | --- |
| Planned paths touch nothing | 5 seeds from 12 to 20 blocks, 40 plans each plus every path of the first 900 ticks: no segment meets any box (checked one by one without the BVH), and a 2.4 m wide corridor is free |
| A skyscraper on the path | 6 flying drones, each with a 240 m tower 75 m ahead: edit under 50 ms, new path in the next tick, delivery made, nothing touched |
| Swarm | 30 drones and 120 vehicles, 5 000 ticks: closest pair above 4 m, no contact, at least 25 deliveries |
| Planner | a path is found exactly when a flood fill finds one, and it is never longer than the best one through leaf centres |
| Local octree update | identical to a rebuild, node numbers included, after any sequence of edits |
| Determinism | same hash after reloading a saved scene and running on; an edit that is undone before the next tick leaves no trace |
| Whole tick | 40 drones and 200 vehicles allocate less than 10 kB |

**Long runs.** 40 drones and 260 vehicles in 14×14 blocks, 9 000 ticks, seeds 1337, 7 and 99: 40 deliveries each, no contact,
no near miss, nobody lost, closest pair 5.16 to 5.22 m, 0.36 ms per tick (worst tick 8 to 14 ms).

**Benchmarks.** City 14×14: about 1 030 buildings and 2 800 boxes. Octree 26 ms from scratch, at most 3.3 ms for a skyscraper.
Whole edit at most 6.4 ms. Plan 0.2 ms median, 5.9 ms worst; 25 ms worst in 20×20 blocks.

**Adversarial review: found and fixed.**

- A drone pushed into the margin of a no-fly zone took the zone for open air and flew through it. It now leaves by the
  nearest face and treats the zone as a wall again afterwards.
- Swarms that meet in one point nearly collided 32 times, because the ten nearest neighbours were all flying alongside. Twenty
  neighbours and resolving a conflict in full brought it to zero.
- A drone that an edit enclosed exactly between two boxes was not noticed and lived on inside the wall.
- A waypoint given in the 0.6 s after touchdown left the drone on its pad for good; one given during the final descent moved it
  sideways between the houses; releasing a lost drone brought it back to life.
- The charge at which a drone turns back ignored distance and wind. Against 7 m/s the way costs three times as much, and the
  drone came down on the way. From the far corner it now arrives with 16 to 24 % left.
- A drone in an emergency descent did not see walls and was blown into them at up to 7.8 m/s.
- A customer that nobody could reach was asked for again for ever, and a customer's pad stayed reserved during the way home.
- Vehicles with a reservation drove into a building that had appeared inside the junction.
- 102 deliberate faults were injected. The first round missed 37 of 78; tests were added until all 102 were caught.

**Known limits.** Trees and lamps are not obstacles; no tree is taller than the lowest flight level. Two JavaScript engines may
round `sin` and `cos` differently, so runs agree bit for bit only within one engine. Above about 7 m/s of wind (at 10 m height,
turbulence 0.25) the fleet stays on the ground.

## Phase 4 – WebGL2 renderer ✔

**Modules.** `renderer/`: `atmosphere`, `daylight`, `skyShader`, `cityMaps`, `urbanShader`, `entityShader`, `effects`, `glsl`,
`shared`, `materials`, `cityMeshBuilder`, `meshKit`, `models`, `instances`, `stage`, `cityLayers`, `fleetLayer`, `shadowCascades`,
`renderPipeline`, `overlay`, `debugVisualizer`, `cameraRigs`, `resolution`, `cityRenderer`; and `engine`.

**Proofs (24 new tests; the last full run had 248, one was added since).**

| Claim | Evidence |
| --- | --- |
| Picture = colliders | every solid box is drawn once at the same place and size, also after edits; vehicles as large as their colliders |
| Ground without gaps | area equals that of the island to 1e-5 and 600 random points are covered exactly once |
| Signals | the arithmetic of the shader agrees with the traffic for every approach over two cycles |
| Ambient light | nine harmonics give the same light as a sum over 4 000 directions within 5 % |
| No leaks | 6 cities in a row in Chromium with all debug views: geometries, textures and programs stay at 30, 16 and 31 |
| Lost context | taken away and given back in Chromium: same picture, same counts |

**Numbers (RTX 5050 Laptop, 1600 × 900).** 40 to 57 draw calls, 61 to 67 with all debug views; 5.5 to 6.0 ms per frame under
steady load, tick included; about 29 kB of garbage per frame (tick and drawing) as sampled by the heap profiler.

**Adversarial review: found and fixed.**

- Crowns of trees and the lights of drones were inside out: the ball builder wound its faces the wrong way.
- The following camera could end up inside a wall, because the part by which it is raised was not checked. The first test
  for it passed with the fault in place and was made harder; it then also showed that a ray along a wall leaves no room for
  the near plane, so the camera now sweeps a ball.
- Shader compiler warnings from Direct3D (gradients in a loop, uninitialised values, truncated vector): all gone.
- With video memory nearly full, 1440p with MSAA fell to 50 ms per frame. The resolution now adapts.

**Known limits.** Regaining a lost context logs about 150 harmless warnings, because three.js deletes objects of the old context.

## Phase 5 – Scene editor ✔

**Modules.** `editor/`: `commands`, `serializer`, `picking`, `gizmo`, `metrics`, `chart`, `entities`, `hud`, `studio`, `viewport`,
`state/store`, `App` and `components/`. Specification: `docs/EDITOR.md`.

**Proofs (316 tests in 28 files; 26 deliberate faults in the editor, all caught).**

| Claim | Evidence |
| --- | --- |
| Undo and redo | 25 mixed commands, all undone and redone twice: byte-identical worlds, for several seeds; undone edits leave no trace in the simulation that follows |
| Edits while it runs | random edits, undo and redo between ticks keep the world sound; what moves comes back beside whatever took its place |
| Scene files | text → scene → text is identical and both simulations go on identically; broken files are refused with a reason, and the scene on screen stays |
| Picking | the ray through a pixel meets what is drawn there, for 500 random cameras; agrees with the nearest solid box |
| Gizmo | moves, turns and sizes by what the pointer covers to 1e-5; every handle that can be found can be dragged |
| In the browser | all 11 handles by mouse, waypoint, gust, rotor fault, spawn, save, open, drop, delete, undo: no page or console errors |

**Adversarial review: found and fixed.**

- A gizmo plane seen from its edge could be grabbed and did not move; the handle for sizing everything did nothing from straight above.
- Position error of a drone on its path was measured from a set-point that is not in use there: 42.9 m shown for a drone 0.1 m from
  its waypoint.
- A cancelled drag could be brought back by redo. A slider moved with the keyboard filled the history.
- A file dropped beside the view made the browser leave the page.
- After a change to a smaller city the camera looked at the sea.

## Phase 6 – End-to-end tests and hardening ✔

**Suite.** `tests/e2e/engine.spec.ts`, 8 tests in Chromium against the production build, 1 minute. Every test fails on an uncaught
error, a console error or warning (shader compiler included) or a failed request.

| Test | Result |
| --- | --- |
| A living city, 300 frames | 42 draw calls, 1 009 buildings, 40 drones, 260 vehicles; nothing moves farther in a frame than its speed allows |
| Frame time, 480 frames | median 16.7 ms, worst 16.8 ms, tick 0.9 ms, 63 kB of garbage per frame with the interface |
| Sky table read back from the GPU | five times of day, largest difference from the CPU 0.2 % |
| Cameras, overlays, weather | 65 draw calls with everything on |
| No-fly zone put before a flying drone by mouse | flown around with 4.1 m to spare; undo and redo restore the identical scene |
| Save to a file, open it again | identical text; a broken file is refused and the scene stays |
| Six cities in a row with all debug views | 32 geometries, 16 textures, 30 programs each time; heap 12.9 to 14.1 MB |
| Lost graphics context | comes back with all programs |

The suite also passes without a graphics card (SwiftShader, 960 × 540, frame-time test skipped) in about 10 minutes; the sky then
differs by up to 1.2 %.

**Measured besides.** Whole frame at full load 2.9 to 3.5 ms at 1600 × 900 and 4.8 to 5.5 ms at 2560 × 1440. Three minutes at 4×: 44 617
ticks, 232 deliveries, no contact, no near miss, nobody lost, heap flat. 60 FPS while a building is dragged. 2 800 vehicles: 4.2 ms per tick.
Unit and adversarial tests: 318 in 28 files.

**Adversarial review: found and fixed.**

- `@types/three` pulled the physics engine Rapier into `node_modules`. Nothing used it, but the rules forbid installing one. An
  override in `package.json` puts a small package of type declarations in its place.
- The slider for drones went to 100, while the city has pads for 48. It now ends at the number of usable pads.
- The first selection stopped the picture for about 50 ms while the shaders of outlines were compiled. They are now
  compiled at the start, and again after a lost context; the test for lost contexts found that the first version forgot this.

**Known limits.** A new city stops the picture for about 0.2 s while it is generated.
