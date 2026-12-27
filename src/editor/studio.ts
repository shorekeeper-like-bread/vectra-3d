import type { Entity } from '../engine/core/ecs/world';
import { indexOf } from '../engine/core/ecs/world';
import { EVENT_LABELS, EventType } from '../engine/core/events';
import { FIXED_DT, TIME_SCALES } from '../engine/core/loop';
import { hash32, Quat, Ray, Vec3 } from '../engine/core/math';
import type { ReadonlyVec3 } from '../engine/core/math';
import { clamp } from '../engine/core/math/scalar';
import { Engine } from '../engine/engine';
import type { DroneGains } from '../engine/physics/droneController';
import { DEFAULT_GAINS } from '../engine/physics/droneController';
import { VEHICLES } from '../engine/physics/vehiclePhysics';
import type { BuildingSpec } from '../engine/procedural/building';
import { BuildingStyle, District, MIN_FOOTPRINT, MIN_HEIGHT } from '../engine/procedural/building';
import type { CityParams } from '../engine/procedural/cityGenerator';
import type { CameraMode } from '../engine/renderer/cameraRigs';
import type { DebugLayer } from '../engine/renderer/debugVisualizer';
import type { Rgba } from '../engine/renderer/overlay';
import { BoxShapes, LineShapes } from '../engine/renderer/overlay';
import type { ZoneSpec } from '../engine/simulation';
import { MIN_ZONE, Simulation } from '../engine/simulation';
import type { Chart } from './chart';
import type { CreateEntity, EditorCommand, Ref, Settings, Values } from './commands';
import { Commands, EditError, History, readSettings } from './commands';
import { inspect, kindOf, nameOf } from './entities';
import type { GizmoMode, Limits, Pose, Snap } from './gizmo';
import { Gizmo } from './gizmo';
import type { Hud } from './hud';
import type { SeriesName, Summary } from './metrics';
import { Metrics, SERIES } from './metrics';
import type { Hit } from './picking';
import { groundPoint, pick, pixelSize, pointerRay } from './picking';
import { loadScene, SceneError, serializeScene } from './serializer';
import type { Message, Snapshot, Tool, TreeRow } from './state/store';
import { useEditor } from './state/store';

/** Seconds between two snapshots for the interface, and between two lists of all entities. */
const SNAPSHOT_INTERVAL = 1 / 12;
const TREE_INTERVAL = 1;
/** Milliseconds between two changes to the simulation while something is dragged. */
const DRAG_INTERVAL = 80;
/** Heights above the ground or roof at which drones appear and to which waypoints are set. */
const DRONE_HEIGHT = 18;
const WAYPOINT_HEIGHT = 14;
const SHOWN_EVENTS = 60;
const LOG_LENGTH = 100;

const SELECTED: Rgba = [1, 0.62, 0.05, 1];
const HOVERED: Rgba = [0.55, 0.8, 1, 0.8];
const GHOST: Rgba = [0.2, 1, 0.55, 1];
const GHOST_ZONE: Rgba = [1, 0.2, 0.12, 1];
const WAYPOINT: Rgba = [1, 0.25, 0.9, 1];

/** Footprint and height of new buildings, by style. */
const SIZES: Readonly<Record<BuildingStyle, readonly [w: number, h: number, d: number]>> = {
  [BuildingStyle.SLAB]: [36, 30, 16],
  [BuildingStyle.TOWER]: [24, 90, 24],
  [BuildingStyle.SETBACK]: [32, 110, 32],
  [BuildingStyle.TWIN]: [44, 80, 22],
  [BuildingStyle.COURT]: [44, 24, 44],
  [BuildingStyle.HOUSE]: [11, 7, 9],
  [BuildingStyle.VERTIPORT]: [36, 10, 36],
};
const ZONE_SIZE = [40, 80, 40] as const;

/** The editor behind the interface: owns the engine, knows what is selected, and turns what the user does into commands. */
export class Studio {
  readonly engine: Engine;
  readonly metrics = new Metrics();
  readonly history = new History();
  readonly gizmo: Gizmo;
  readonly charts = new Set<Chart>();
  hud: Hud | null = null;
  /** Position of the pointer over the canvas in CSS pixels, or null while it is elsewhere or the camera moves. */
  pointer: { x: number; y: number } | null = null;

  private commands: Commands;
  private selection: Ref | null = null;
  private hovered: Entity = -1;
  /** Whether the shaders of outlines have been compiled. */
  private warm = false;
  private readonly outline: BoxShapes;
  private readonly lines: LineShapes;
  /** What is dragged by the gizmo at the moment, and the pose last given to the simulation. */
  private drag: { pose: Pose; applied: string; at: number; steps: number } | null = null;
  private readonly elapsed = { snapshot: 0, tree: 0 };
  private messages = 0;
  private nextChart = 0;
  private summaries: Readonly<Record<SeriesName, Summary>> | null = null;
  private last = performance.now();
  private fps = 60;
  private tickTime = 0;
  /** A new graphics context has no shaders yet. */
  private readonly cool = (): void => {
    this.warm = false;
  };

  private readonly resume = (): void => this.metrics.resume();

  constructor(readonly canvas: HTMLCanvasElement) {
    this.engine = new Engine(canvas);
    const { view } = this.engine;
    this.gizmo = new Gizmo(view.stage, view.materials);
    this.outline = new BoxShapes(view.stage, view.materials, 8, 'faint');
    this.lines = new LineShapes(view.stage, view.materials, 8, 'faint');
    this.commands = new Commands(this.engine.sim);
    this.engine.onDraw = () => this.decorate();
    this.engine.onFrame = () => this.after();
    document.addEventListener('visibilitychange', this.resume);
    canvas.addEventListener('webglcontextrestored', this.cool);
    this.adopt();
    this.engine.start();
  }

  get sim(): Simulation {
    return this.engine.sim;
  }

  // ---- edits -------------------------------------------------------------------------------------------------------

  /**
   * Runs a command. An edit that is not possible is reported to the user.
   * @param gesture one of many steps, for example of a slider; ended by `seal`
   */
  run(make: (c: Commands) => EditorCommand, gesture = false): boolean {
    return this.attempt(() => this.history.run(make(this.commands), gesture));
  }

  seal(): void {
    this.history.seal();
  }

  undo(): void {
    this.cancelDrag();
    this.attempt(() => this.history.undo());
  }

  redo(): void {
    this.cancelDrag();
    this.attempt(() => this.history.redo());
  }

  private attempt(edit: () => void): boolean {
    let done = true;
    const { version } = this.sim.world;
    try {
      edit();
    } catch (e) {
      if (!(e instanceof EditError)) throw e;
      this.notify('error', e.message);
      done = false;
    }
    if (version !== this.sim.world.version) this.listEntities();
    this.publish();
    return done;
  }

  settings(label: string, values: Partial<Settings>, gesture = false): void {
    this.run((c) => c.settings(label, values), gesture);
  }

  fields(label: string, store: 'building' | 'zone' | 'control' | 'rotor', values: Values, gesture = false): void {
    const e = this.selected;
    if (e >= 0) this.run((c) => c.fields(label, e, store, values), gesture);
  }

  setGains(gains: Partial<DroneGains>, gesture = false): void {
    this.fields('Tune controller', 'control', gains, gesture);
  }

  resetGains(): void {
    this.fields('Reset controller', 'control', { ...DEFAULT_GAINS });
  }

  /** Moves, turns or sizes the selected building or zone, within the limits of the editor. */
  setPose(values: Partial<Pose>, gesture = false): void {
    const e = this.selected;
    if (e < 0) return;
    const zone = this.sim.c.zone.present[indexOf(e)] === 1;
    const { footprint, height } = limits(zone);
    const reach = this.reach;
    const v = { ...values };
    if (v.x !== undefined) v.x = clamp(v.x, -reach, reach);
    if (v.z !== undefined) v.z = clamp(v.z, -reach, reach);
    if (v.y !== undefined) v.y = clamp(v.y, 0, 600);
    if (v.w !== undefined) v.w = clamp(v.w, footprint, 300);
    if (v.d !== undefined) v.d = clamp(v.d, footprint, 300);
    if (v.h !== undefined) v.h = clamp(v.h, height, 600);
    const verb = 'yaw' in v ? 'Turn' : 'w' in v || 'h' in v || 'd' in v ? 'Size' : 'Move';
    this.fields(`${verb} ${zone ? 'no-fly zone' : 'building'}`, zone ? 'zone' : 'building', v, gesture);
  }

  remove(): void {
    const e = this.selected;
    if (e < 0) return;
    this.cancelDrag();
    this.run((c) => c.remove(e));
  }

  setWaypoint(to: ReadonlyVec3 | null, gesture = false): void {
    const e = this.selected;
    if (e >= 0) this.run((c) => c.waypoint(e, to), gesture);
  }

  /** A gust of a few seconds that hits the selected drone from a direction that changes from one to the next. */
  gust(speed = 14): void {
    const i = this.index;
    if (i < 0 || this.sim.c.nav.present[i] === 0) return;
    const { air } = this.sim.c;
    const a = (hash32(this.sim.tick, i) / 4294967296) * 2 * Math.PI;
    air.gx[i] = Math.sin(a) * speed;
    air.gy[i] = -0.25 * speed;
    air.gz[i] = Math.cos(a) * speed;
    air.gustT[i] = 0;
    air.gustD[i] = 2.5;
    this.publish();
  }

  /** Farthest that something may be put from the middle of the city. */
  private get reach(): number {
    return Math.max(this.sim.city.halfX, this.sim.city.halfZ) + 120;
  }

  // ---- selection and tools -----------------------------------------------------------------------------------------

  /** The selected entity, or -1. */
  get selected(): Entity {
    const s = this.selection;
    return s && this.sim.world.isAlive(s.entity) ? s.entity : -1;
  }

  private get index(): number {
    const e = this.selected;
    return e < 0 ? -1 : indexOf(e);
  }

  select(entity: Entity): void {
    this.cancelDrag();
    this.seal();
    this.selection = entity >= 0 && this.sim.world.isAlive(entity) ? this.commands.ref(entity) : null;
    const i = this.index;
    const { rigs } = this.engine;
    if (i >= 0 && this.sim.c.nav.present[i] === 1) {
      if (rigs.mode === 'follow' || rigs.mode === 'fpv') rigs.subject = i;
    }
    this.publish();
  }

  setTool(tool: Tool): void {
    this.cancelDrag();
    if (tool === 'waypoint' && !(this.index >= 0 && this.sim.c.nav.present[this.index] === 1)) this.notify('info', 'Select a drone first, then click where it should fly.');
    useEditor.setState({ tool });
  }

  setGizmo(gizmo: GizmoMode): void {
    this.cancelDrag();
    this.gizmo.mode = gizmo;
    useEditor.setState({ gizmo, tool: 'select' });
  }

  /** Turns to the selected thing. */
  frame(): void {
    const e = this.selected;
    const view = e < 0 ? null : inspect(this.sim, e);
    if (!view) return;
    this.setCamera('orbit');
    const { rigs } = this.engine;
    if (view.kind === 'drone' || view.kind === 'vehicle') rigs.lookAt(...view.position, view.kind === 'drone' ? 14 : 28);
    else rigs.lookAt(view.x, view.y + view.h / 2, view.z, 1.9 * Math.hypot(view.w, view.h, view.d) + 12);
  }

  setCamera(mode: CameraMode): void {
    const i = this.index;
    const { engine } = this;
    if ((mode === 'follow' || mode === 'fpv') && i >= 0 && this.sim.c.nav.present[i] === 1) engine.rigs.subject = i;
    if ((mode === 'follow' || mode === 'fpv') && this.sim.drones.refresh().count === 0) {
      this.notify('error', 'There is no drone to follow.');
      return;
    }
    engine.setCamera(mode);
    useEditor.setState({ camera: mode });
  }

  setLayer(layer: DebugLayer, on: boolean): void {
    this.engine.view.debug[layer] = on;
    useEditor.setState({ layers: { ...this.engine.view.debug } });
  }

  // ---- time --------------------------------------------------------------------------------------------------------

  setPaused(paused: boolean): void {
    this.engine.loop.paused = paused;
    useEditor.setState({ paused });
  }

  /** One tick; stops the simulation if it is running. */
  step(): void {
    this.setPaused(true);
    this.engine.loop.stepOnce();
    this.publish();
  }

  setTimeScale(k: number): void {
    const timeScale = TIME_SCALES[clamp(Math.round(k), 0, TIME_SCALES.length - 1)];
    this.engine.loop.timeScale = timeScale;
    useEditor.setState({ timeScale });
  }

  // ---- scenes ------------------------------------------------------------------------------------------------------

  /** True if there is something that a new city would throw away. */
  get edited(): boolean {
    return this.history.size > 0;
  }

  generate(city: CityParams): void {
    const s = readSettings(this.sim);
    const sim = new Simulation({ city, drones: s.drones, vehicles: s.vehicles, clock: () => performance.now() });
    Object.assign(sim.environment, { time: s.time, cycle: s.cycle, rain: s.rain });
    Object.assign(sim.wind, { speed: s.windSpeed, heading: s.windHeading, turbulence: s.turbulence });
    this.replace(sim);
    this.notify('info', `City ${city.seed} is ready.`);
  }

  exportScene(): string {
    this.cancelDrag();
    return serializeScene(this.sim);
  }

  /** Replaces the scene. If the text is no valid scene, the present one goes on. */
  importScene(text: string): boolean {
    try {
      this.replace(loadScene(text, () => performance.now()));
    } catch (e) {
      if (!(e instanceof SceneError)) throw e;
      this.notify('error', e.message);
      return false;
    }
    this.notify('info', `Scene loaded: city ${this.sim.city.params.seed} at tick ${this.sim.tick}.`);
    return true;
  }

  private replace(sim: Simulation): void {
    this.cancelDrag();
    this.engine.load(sim);
    this.commands = new Commands(sim);
    this.history.clear();
    this.selection = null;
    this.hovered = -1;
    this.metrics.clear();
    this.adopt();
  }

  /** Tells the interface about a new simulation. */
  private adopt(): void {
    const { params } = this.sim.city;
    useEditor.setState({ ready: true, seed: params.seed, blocks: params.blocksX, capacity: this.sim.traffic.capacity });
    this.publish(true);
  }

  notify(kind: Message['kind'], text: string): void {
    const m: Message = { id: ++this.messages, kind, text };
    useEditor.setState((s) => ({ toasts: [...s.toasts.filter((t) => t.text !== text), m].slice(-4), log: s.log[0]?.text === text ? s.log : [m, ...s.log].slice(0, LOG_LENGTH) }));
  }

  // ---- pointer -----------------------------------------------------------------------------------------------------

  /** Takes hold of the handle under the pointer. */
  grab(x: number, y: number): boolean {
    const pose = this.pose();
    if (!pose || useEditor.getState().tool !== 'select') return false;
    const { width, height, camera } = this.screen();
    this.gizmo.mode = this.poseMode();
    const handle = this.gizmo.find(pose, camera, x, y, width, height);
    if (!handle || !this.gizmo.grab(handle, pose, this.ray(x, y))) return false;
    this.seal();
    this.drag = { pose, applied: JSON.stringify(pose), at: 0, steps: 0 };
    return true;
  }

  get dragging(): boolean {
    return this.drag !== null;
  }

  dragTo(x: number, y: number): void {
    const { drag } = this;
    if (!drag) return;
    const { snap, grid } = useEditor.getState();
    const s: Snap = snap ? { grid, angle: Math.PI / 12 } : { grid: 0, angle: 0 };
    const zone = this.index >= 0 && this.sim.c.zone.present[this.index] === 1;
    const pose = this.gizmo.drag(this.ray(x, y), s, limits(zone));
    if (!pose) return;
    pose.x = clamp(pose.x, -this.reach, this.reach);
    pose.z = clamp(pose.z, -this.reach, this.reach);
    drag.pose = pose;
    if (performance.now() - drag.at > DRAG_INTERVAL) this.applyDrag();
  }

  release(): void {
    if (!this.drag) return;
    this.applyDrag();
    this.endDrag();
  }

  /** Lets go and puts the thing back where it was. */
  cancelDrag(): void {
    const { drag } = this;
    if (!drag) return;
    this.endDrag();
    if (drag.steps > 0) this.attempt(() => this.history.cancel());
  }

  private endDrag(): void {
    this.gizmo.release();
    this.drag = null;
    this.seal();
  }

  /** Hands the pose of the drag to the simulation. */
  private applyDrag(): void {
    const { drag } = this;
    if (!drag || this.index < 0) return;
    const key = JSON.stringify(drag.pose);
    if (key === drag.applied) return;
    const { x, y, z, yaw, w, h, d } = drag.pose;
    drag.at = performance.now();
    if (this.sim.c.nav.present[this.index] === 1) this.setWaypoint(V.set(x, y, z), true);
    else if (this.gizmo.mode === 'translate') this.setPose({ x, y, z }, true);
    else if (this.gizmo.mode === 'rotate') this.setPose({ yaw }, true);
    else this.setPose({ w, h, d }, true);
    drag.applied = key;
    drag.steps++;
  }

  /** A click that did not become a drag. @param keep stay with the tool afterwards */
  click(x: number, y: number, keep: boolean): void {
    const { tool } = useEditor.getState();
    if (tool === 'select') {
      const hit = this.pick(x, y);
      this.select(hit ? hit.entity : -1);
      return;
    }
    const at = groundPoint(this.sim, this.ray(x, y), tool === 'drone' || tool === 'waypoint');
    if (!at) {
      this.notify('info', 'Click on the ground or on a building.');
      return;
    }
    if (tool === 'waypoint') {
      if (this.index < 0 || this.sim.c.nav.present[this.index] === 0) {
        const hit = this.pick(x, y);
        if (hit && hit.entity >= 0 && kindOf(this.sim, indexOf(hit.entity)) === 'drone') this.select(hit.entity);
        else this.notify('info', 'Select a drone first, then click where it should fly.');
        return;
      }
      this.setWaypoint(at.set(at.x, at.y + WAYPOINT_HEIGHT, at.z));
      if (!keep) this.setTool('select');
      return;
    }
    let made: CreateEntity | null = null;
    const done = this.run((c) => {
      if (tool === 'building') made = c.building(this.newBuilding(at));
      else if (tool === 'zone') made = c.zone(this.newZone(at));
      else if (tool === 'drone') made = c.drone(at.set(at.x, at.y + DRONE_HEIGHT, at.z));
      else made = c.vehicle(useEditor.getState().model, at.x, at.z);
      return made;
    });
    if (!done || !made) return;
    this.select((made as CreateEntity).entity);
    if (!keep) this.setTool('select');
  }

  private pick(x: number, y: number): Hit | null {
    const { camera, height } = this.screen();
    return pick(this.sim, this.ray(x, y), pixelSize(camera, height), this.engine.loop.alpha);
  }

  private newBuilding(at: ReadonlyVec3): BuildingSpec {
    const { style } = useEditor.getState();
    const [w, h, d] = SIZES[style as BuildingStyle];
    const { x, z } = this.snapped(at);
    const district = style === BuildingStyle.VERTIPORT ? District.VERTIPORT : style === BuildingStyle.HOUSE ? District.RESIDENTIAL : style === BuildingStyle.TOWER || style === BuildingStyle.SETBACK ? District.CBD : District.MIDRISE;
    return { x, y: 0, z, yaw: 0, w, h, d, style, seed: hash32(Math.round(x * 10), Math.round(z * 10)) & 0x7fffffff, district };
  }

  private newZone(at: ReadonlyVec3): ZoneSpec {
    const [w, h, d] = ZONE_SIZE;
    return { ...this.snapped(at), y: 0, yaw: 0, w, h, d };
  }

  private snapped(at: ReadonlyVec3): { x: number; z: number } {
    const { snap, grid } = useEditor.getState();
    const g = snap ? grid : 0.1;
    const { reach } = this;
    return { x: clamp(Math.round(at.x / g) * g, -reach, reach), z: clamp(Math.round(at.z / g) * g, -reach, reach) };
  }

  private screen(): { width: number; height: number; camera: Engine['rigs']['camera'] } {
    return { width: this.canvas.clientWidth, height: this.canvas.clientHeight, camera: this.engine.rigs.camera };
  }

  private ray(x: number, y: number): Ray {
    const { width, height, camera } = this.screen();
    return pointerRay(camera, x, y, width, height, R);
  }

  // ---- every frame -------------------------------------------------------------------------------------------------

  /** What the gizmo is attached to: a building, a zone, or the waypoint of a drone. */
  private pose(): Pose | null {
    if (this.drag) return this.drag.pose;
    const i = this.index;
    if (i < 0) return null;
    const { nav, zone, building } = this.sim.c;
    if (nav.present[i] === 1) return nav.manual[i] === 1 ? { x: nav.gx[i], y: nav.gy[i], z: nav.gz[i], yaw: 0, w: 1, h: 0, d: 1 } : null;
    const s = zone.present[i] === 1 ? zone : building.present[i] === 1 ? building : null;
    return s ? { x: s.x[i], y: s.y[i], z: s.z[i], yaw: s.yaw[i], w: s.w[i], h: s.h[i], d: s.d[i] } : null;
  }

  private poseMode(): GizmoMode {
    return this.index >= 0 && this.sim.c.nav.present[this.index] === 1 ? 'translate' : useEditor.getState().gizmo;
  }

  /** Draws the selection, the gizmo and what a tool is about to make. */
  private decorate(): void {
    const { engine, outline, lines, gizmo, pointer } = this;
    const { tool } = useEditor.getState();
    const { camera, width, height } = this.screen();
    const i = this.index;
    engine.selectedDrone = i >= 0 && this.sim.c.nav.present[i] === 1 ? i : -1;
    outline.begin();
    lines.begin();
    if (!this.warm) {
      // Drawn once below the ground: otherwise the picture would stop for these shaders at the first selection.
      outline.box(0, -50, 0, 0, 0.1, 0.1, 0.1, SELECTED, 1);
      lines.line(0, -50, 0, 0.1, -50, 0, SELECTED, 1, 0);
      this.warm = true;
    }
    if (i >= 0) this.mark(i, SELECTED, 2.5);

    const pose = this.pose();
    const shown = pose !== null && tool === 'select' && engine.rigs.mode !== 'fpv';
    gizmo.hover = null;
    this.hovered = -1;
    if (shown) {
      gizmo.mode = this.poseMode();
      if (pointer && !this.drag) gizmo.hover = gizmo.find(pose, camera, pointer.x, pointer.y, width, height);
      gizmo.draw(pose, camera, height);
    } else gizmo.hide();

    if (pointer && !this.drag) {
      if (tool === 'select') {
        if (!gizmo.hover) this.hovered = this.pick(pointer.x, pointer.y)?.entity ?? -1;
        if (this.hovered >= 0 && this.hovered !== this.selected) this.mark(indexOf(this.hovered), HOVERED, 1.5);
      } else this.ghost(tool, pointer.x, pointer.y);
    }
    this.canvas.style.cursor = tool !== 'select' ? 'crosshair' : gizmo.hover || this.drag ? 'move' : this.hovered >= 0 ? 'pointer' : 'default';
    outline.end();
    lines.end();
  }

  private ghost(tool: Exclude<Tool, 'select'>, x: number, y: number): void {
    const at = groundPoint(this.sim, this.ray(x, y), tool === 'drone' || tool === 'waypoint');
    if (!at) return;
    if (tool === 'building' || tool === 'zone') {
      const s = tool === 'building' ? this.newBuilding(at) : this.newZone(at);
      this.outline.box(s.x, s.y + s.h / 2, s.z, s.yaw, s.w / 2, s.h / 2, s.d / 2, tool === 'zone' ? GHOST_ZONE : GHOST, 2);
    } else if (tool === 'vehicle') {
      const v = VEHICLES[useEditor.getState().model];
      const near = this.sim.graph.nearestLane(at.x, at.z);
      const seg = this.sim.graph.segments[near.lane];
      const k = seg.samples;
      const yaw = Math.atan2(k[2], k[3]);
      this.outline.box(k[0] + k[2] * near.s, v.height / 2, k[1] + k[3] * near.s, yaw, v.width / 2, v.height / 2, v.length / 2, GHOST, 2);
    } else {
      const up = tool === 'drone' ? DRONE_HEIGHT : WAYPOINT_HEIGHT;
      this.lines.line(at.x, at.y, at.z, at.x, at.y + up, at.z, tool === 'drone' ? GHOST : WAYPOINT, 1.5);
      this.outline.box(at.x, at.y + up, at.z, 0, 0.9, 0.4, 0.9, tool === 'drone' ? GHOST : WAYPOINT, 2);
    }
  }

  private mark(i: number, color: Rgba, width: number): void {
    const { sim, engine, outline } = this;
    const { nav, vehicle } = sim.c;
    if (nav.present[i] === 1 || vehicle.present[i] === 1) {
      if (engine.rigs.mode === 'fpv' && engine.rigs.subject === i) return;
      sim.history.sample(i, engine.loop.alpha, V, Q);
      const spec = vehicle.present[i] === 1 ? VEHICLES[vehicle.kind[i]] : null;
      const yaw = spec ? vehicle.yaw[i] : sim.c.control.yaw[i];
      if (spec) outline.box(V.x, V.y, V.z, yaw, spec.width / 2 + 0.15, spec.height / 2 + 0.1, spec.length / 2 + 0.15, color, width);
      else outline.box(V.x, V.y, V.z, yaw, 1.15, 0.45, 1.15, color, width);
      return;
    }
    const s = sim.c.zone.present[i] === 1 ? sim.c.zone : sim.c.building;
    const p = this.drag && i === this.index ? this.drag.pose : { x: s.x[i], y: s.y[i], z: s.z[i], yaw: s.yaw[i], w: s.w[i], h: s.h[i], d: s.d[i] };
    outline.box(p.x, p.y + p.h / 2, p.z, p.yaw, p.w / 2 + 0.1, p.h / 2 + 0.1, p.d / 2 + 0.1, color, width);
  }

  private after(): void {
    const { metrics, engine, charts, elapsed } = this;
    metrics.record(engine);
    this.hud?.draw(engine);
    // One chart per frame.
    if (charts.size > 0) {
      const list = [...charts];
      list[this.nextChart++ % list.length].draw(metrics);
    }
    const now = performance.now();
    const dt = (now - this.last) / 1000;
    this.last = now;
    if (dt > 0) this.fps += (1 / dt - this.fps) * Math.min(1, dt * 3);
    const { ticks, simulation } = engine.timing;
    if (ticks > 0) this.tickTime += (simulation / ticks - this.tickTime) * 0.1;
    if ((elapsed.snapshot += dt) >= SNAPSHOT_INTERVAL) {
      elapsed.tree += elapsed.snapshot;
      elapsed.snapshot = 0;
      this.publish(elapsed.tree >= TREE_INTERVAL);
    }
  }

  /** Gives the interface a new picture of everything. @param all also of the lists that change slowly */
  private publish(all = false): void {
    const { sim, engine, metrics, history } = this;
    const { totals } = sim.events;
    const frame = metrics.at('frame', 0);
    if (all) {
      this.elapsed.tree = 0;
      this.summaries = Object.fromEntries(SERIES.map((k) => [k, metrics.summary(k)])) as Record<SeriesName, Summary>;
      this.listEvents();
      this.listEntities();
    }
    const snapshot: Snapshot = {
      tick: sim.tick,
      fps: this.fps,
      frame,
      tickTime: this.tickTime,
      calls: engine.view.stats.calls,
      triangles: engine.view.stats.triangles,
      drones: sim.drones.refresh().count,
      airborne: sim.telemetry.airborne,
      homes: sim.missions.homes,
      vehicles: sim.traffic.vehicles.refresh().count,
      standing: sim.telemetry.standing,
      delivered: sim.missions.delivered,
      lost: sim.missions.lost,
      hits: totals[EventType.DRONE_STATIC] + totals[EventType.DRONE_DRONE] + totals[EventType.DRONE_VEHICLE] + totals[EventType.VEHICLE_VEHICLE] + totals[EventType.VEHICLE_STATIC],
      misses: totals[EventType.NEAR_MISS],
      closest: sim.telemetry.closest,
      settings: readSettings(sim),
      selected: this.selected < 0 ? null : inspect(sim, this.selected),
      summaries: this.summaries,
    };
    useEditor.setState({ snapshot, undoLabel: history.undoLabel, redoLabel: history.redoLabel });
  }

  private listEntities(): void {
    const { sim } = this;
    const rows: TreeRow[] = [];
    for (const q of [sim.drones, sim.traffic.vehicles, sim.zones, sim.buildings]) {
      const { indices, count } = q.refresh();
      for (let k = 0; k < count; k++) {
        const i = indices[k];
        const kind = kindOf(sim, i);
        rows.push({ entity: sim.world.entityAt(i), kind, name: nameOf(sim, i), state: kind === 'drone' ? sim.c.nav.state[i] : -1 });
      }
    }
    useEditor.setState({ tree: rows });
  }

  private listEvents(): void {
    const { events } = this.sim;
    const rows: ReturnType<typeof useEditor.getState>['events'][number][] = [];
    let key = events.written;
    events.recent(SHOWN_EVENTS, (k) => {
      rows.push({
        key: key--, type: events.type[k], label: EVENT_LABELS[events.type[k]], time: events.tick[k] * FIXED_DT, magnitude: events.magnitude[k],
        at: [events.x[k], events.y[k], events.z[k]],
      });
    });
    useEditor.setState({ events: rows });
  }

  /** Turns the view to a point, for example where something has happened. */
  lookAt(at: readonly [number, number, number]): void {
    this.setCamera('orbit');
    this.engine.rigs.lookAt(at[0], at[1], at[2], 45);
  }

  dispose(): void {
    document.removeEventListener('visibilitychange', this.resume);
    this.canvas.removeEventListener('webglcontextrestored', this.cool);
    this.gizmo.dispose();
    this.outline.dispose();
    this.lines.dispose();
    this.engine.dispose();
    useEditor.setState({ ready: false, snapshot: null });
  }
}

function limits(zone: boolean): Limits {
  return zone ? { footprint: Math.max(2, MIN_ZONE), height: Math.max(2, MIN_ZONE) } : { footprint: MIN_FOOTPRINT, height: MIN_HEIGHT };
}

const R = new Ray();
const V = new Vec3();
const Q = new Quat();
