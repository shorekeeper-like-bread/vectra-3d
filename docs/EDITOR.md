# Scene editor

The editor sits on top of the engine and never inside it: `src/editor/` calls the public methods of `Simulation`, `CityRenderer`
and `CameraRigs`; nothing in `src/engine/` knows that it exists.

| File | Contract |
| --- | --- |
| `commands.ts` | `EditorCommand`, `History`, every kind of edit. Needs a `Simulation` only, no DOM and no WebGL. |
| `serializer.ts` | scene ⇄ JSON text, with a complete check of what comes in |
| `picking.ts` | pointer → ray → entity or point |
| `gizmo.ts` | handles for moving, turning and sizing; their picking and dragging |
| `studio.ts` | the one object behind the interface: tool, selection, gestures, actions |
| `viewport.ts` | pointer and keyboard of the canvas → camera input or studio |
| `metrics.ts`, `chart.ts`, `hud.ts` | measurements of every frame, and what is drawn from them on 2D canvases |
| `state/store.ts` | Zustand store: state of the interface, and a snapshot of the simulation at 12 Hz |
| `components/` | React. Reads the store, calls the studio. |

## 1. Commands

`execute()` either does all of its work or throws an `EditError` and leaves the world as it was. `undo()` reverts exactly what
`execute()` did. `History` keeps two stacks; running a command clears the redo stack. If an undo is impossible (somebody
stands where a vehicle has to come back) it throws, and the command stays where it is.

| Command | execute | undo |
| --- | --- | --- |
| `CreateEntity` | create; when redone, restore the snapshot | snapshot, `revertCreate`, `sync` |
| `DeleteEntity` | snapshot, `remove` | restore the snapshot, `sync` |
| `SetFields` | write the new values, `sync` | write the old values, `sync` |
| `SetWaypoint` | snapshot, `setWaypoint` or `resume` | restore the snapshot |
| `SetSettings` | write wind, time, weather, targets | write the old ones |
| `Composite` | all in order, or none | all in reverse |

**Invariant.** For any sequence of commands between two ticks: undoing all of them gives the byte-identical scene from before,
redoing them the byte-identical scene from after. It holds because entity ids depend only on which entities exist (lowest free
index), because a snapshot contains every component, and because deleting raises the generation of a slot by one and
restoring sets it back.

**While the simulation runs** the world changes between a command and its undo.

- Commands name an entity through a `Ref` that all commands about it share. If its slot has been taken in the meantime, the entity
  comes back under another index and the `Ref` moves with it.
- A building or zone comes back exactly. Something that moves cannot: its old place may be taken and its flight plan stale. If any tick has
  passed, a drone is put as near to its old place as there is room, with its gains, rotor health, charge and waypoint, and a vehicle
  on the nearest lane with room.
- Creating or deleting a drone or vehicle also changes the target of the population by one. Otherwise the simulation would at once
  replace what has been deleted.

**Gestures.** A drag of a slider or of the gizmo is one command: each step is absorbed by the one before it until the gesture ends
(`History.seal`); so are all key presses on a slider until it loses the focus. A drag that is called off leaves nothing to redo. Gusts are events, not edits, and cannot be undone.

## 2. Scene files

`serializeScene` writes `Simulation.serialize()` with one row per component. `parseScene` trusts nothing: it checks the format,
the version, every type, that every number is finite and in the range its field has a meaning in, that ids are unique, ascending
and consistent, and that components appear in the combinations the systems expect. `loadScene` builds a new simulation from the
result and checks what refers to the city (lanes, routes). The scene on screen is only replaced once all of that has worked.

`text → loadScene → serializeScene` yields the same text, and both simulations go on identically.

## 3. Picking and gizmo

The ray through the pointer is tested against the static BVH (buildings and zones), a sphere around every drone that is never
smaller than 9 pixels, and the oriented box of every vehicle. The nearest wins; a zone gives way to what is inside it.

A handle whose plane is seen from its edge, or whose axis from its end (sine below 0.1), is neither drawn nor found: it could not
be dragged with any precision. Sizing everything follows the direction that was up on the screen when the drag began.

Handles have a constant size on screen. They are picked in screen space by the distance of the pointer to the projected
segments. With the pointer ray $p + t d$ and an axis $o + s a$ (unit vectors),

$$ s = \frac{(a \cdot w) - (a \cdot d)(d \cdot w)}{1 - (a \cdot d)^2}, \qquad w = p - o $$

is the point of the axis closest to the ray. Dragging moves by $s - s_0$; planes use the intersection with the plane. If the
denominator is below $10^{-4}$ the axis points at the camera and the drag is ignored. Turning uses the angle in the horizontal
plane, sizing changes the full size along a local axis by twice the drag, so the centre stays.

Snapping rounds the result, not the increment: positions to the grid, headings to 15°, sizes to the grid.

Buildings and zones change in the simulation while they are dragged, at most 12 times per second; the outline follows
every movement of the pointer.

## 4. Interface

Position error is the distance of a drone from its set-point: the nearest point of the current leg while it follows a path, the
position the controller holds otherwise, and its own position when the motors are off (`setPoint`). The frame time of the three
frames after a new scene or a hidden tab is not recorded, because it measures the pause.

React renders at most 12 times per second and never because of a frame. Charts, the flight display and the gizmo are drawn
outside of it. The snapshot is an immutable object of plain numbers; components subscribe to the parts they show.

Keyboard: `W` `E` `R` move, turn, size; `Q` select; `B` building, `N` no-fly zone, `K` drone, `V` vehicle, `P` waypoint; `X` or `Delete` removes;
`F` frames the selection; `Space` pause, `.` one tick; `1`–`4` cameras; `Ctrl+Z`, `Ctrl+Shift+Z` or `Ctrl+Y`; `Ctrl+S` save; `Esc` cancels. In free flight `W A S D Q E` belong to the camera.
