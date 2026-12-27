import { DEFAULT_AIRSPACE, Octree } from './ai/octree';
import { MissionManager } from './ai/missionManager';
import { SwarmAvoidance } from './ai/swarmAvoidance';
import { TrafficSystem } from './ai/trafficSystem';
import type { Components } from './components';
import { defineComponents } from './components';
import { Scheduler } from './core/ecs/scheduler';
import type { Json } from './core/ecs/store';
import { decodeNumber, encodeNumber } from './core/ecs/store';
import type { Entity, Query, WorldData } from './core/ecs/world';
import { indexOf, World } from './core/ecs/world';
import { EventRing } from './core/events';
import { Hasher } from './core/hash';
import { FIXED_DT } from './core/loop';
import { AABB } from './core/math/aabb';
import { TransformHistory } from './core/transformHistory';
import { ControlMode, DroneController } from './physics/droneController';
import { DronePhysics } from './physics/dronePhysics';
import { GROUND, NO_FLY, SOLID, StaticWorld } from './physics/staticWorld';
import { WindField } from './physics/windField';
import type { BuildingSpec } from './procedural/building';
import { MIN_FOOTPRINT, MIN_HEIGHT, placeBuilding } from './procedural/building';
import type { CityParams, CityPlan } from './procedural/cityGenerator';
import { DEFAULT_CITY, generateCity } from './procedural/cityGenerator';
import { RoadGraph } from './procedural/roadGraph';
import { RoadObstacles } from './procedural/roadObstacles';

/** No-fly zone: centre of its base, heading and full size. */
export interface ZoneSpec {
  x: number;
  y: number;
  z: number;
  yaw: number;
  w: number;
  h: number;
  d: number;
}

export interface Environment {
  /** Hour of the day, 0 to 24. */
  time: number;
  /** Does the day pass by itself? */
  cycle: boolean;
  rain: boolean;
}

/** Smallest edge of a no-fly zone. */
export const MIN_ZONE = 1;

/** Hours that pass per second while the day cycle runs: a day takes eight minutes. */
const DAY_SPEED = 24 / 480;

export const SCENE_FORMAT = 'vectra-3d-scene';
export const SCENE_VERSION = 1;

/** Complete state of a simulation. Everything that is not in here can be derived from it. */
export interface SceneData {
  readonly format: typeof SCENE_FORMAT;
  readonly version: number;
  readonly city: CityParams;
  readonly tick: number;
  /** Signature of the buildings and zones that all flights have been checked against. */
  readonly validated: string;
  readonly wind: { readonly speed: number; readonly heading: number; readonly turbulence: number; readonly drift: readonly Json[] };
  readonly environment: Readonly<Environment>;
  readonly targets: { readonly drones: number; readonly vehicles: number };
  readonly totals: { readonly delivered: number; readonly lost: number; readonly towed: number };
  readonly world: WorldData;
}

export interface SimulationOptions {
  readonly city?: CityParams;
  readonly drones?: number;
  readonly vehicles?: number;
  /** Monotonic milliseconds for the profiler. Measurements never influence the simulation. */
  readonly clock?: (() => number) | null;
}

/** What the last tick looked like. Derived from the state and never read by the simulation. */
export interface Telemetry {
  /** Drones in the air, and the distance between the two that are closest to each other (+∞ below two). */
  airborne: number;
  closest: number;
  /** Mean speed of all vehicles, and how many of them stand. */
  speed: number;
  standing: number;
}

/**
 * The whole headless simulation: a city, its airspace and roads, and everything that moves in it. One call of `step` is
 * one tick of 1/60 s. The state after a tick depends only on the state before it.
 */
export class Simulation {
  readonly world = new World(4096);
  readonly c: Components = defineComponents(this.world);
  readonly events = new EventRing();
  readonly statics = new StaticWorld();
  readonly history = new TransformHistory();
  readonly city: CityPlan;
  readonly graph: RoadGraph;
  readonly wind: WindField;
  readonly tree: Octree;
  readonly traffic: TrafficSystem;
  readonly controller: DroneController;
  readonly physics: DronePhysics;
  readonly avoidance: SwarmAvoidance;
  readonly missions: MissionManager;
  readonly scheduler: Scheduler;
  readonly environment: Environment = { time: 10, cycle: false, rain: false };
  readonly telemetry: Telemetry = { airborne: 0, closest: Infinity, speed: 0, standing: 0 };
  readonly drones: Query;
  readonly movers: Query;
  readonly buildings: Query;
  readonly zones: Query;
  /** Number of the next tick, which is also the number of ticks so far. */
  tick = 0;
  /** Vehicles that the city should have. */
  vehicleTarget = 0;

  private readonly obstacles: RoadObstacles;
  private validated = '';
  /** Buildings or zones may differ from `validated`. */
  private unchecked = true;

  constructor(options: SimulationOptions = {}, scene: SceneData | null = null) {
    const { world, c, statics, events } = this;
    this.city = generateCity(scene?.city ?? options.city ?? DEFAULT_CITY);
    const { params, halfX, halfZ } = this.city;
    this.buildings = world.query(c.building);
    this.zones = world.query(c.zone);
    this.drones = world.query(c.transform, c.body, c.rotor, c.control, c.air, c.nav);
    this.movers = world.query(c.transform);

    if (scene) world.deserialize(scene.world);
    else for (const spec of this.city.buildings) this.describe(world.create(), spec);

    statics.bulkLoad(() => {
      statics.addBox(0, -5, 0, 2000, 5, 2000, 0, SOLID | GROUND, -1);
      for (const q of [this.buildings, this.zones]) {
        q.refresh();
        for (let k = 0; k < q.count; k++) this.place(q.indices[k]);
      }
    });
    this.tree = new Octree(statics, { ...DEFAULT_AIRSPACE, halfX: halfX + 16, halfZ: halfZ + 16 });
    this.graph = new RoadGraph(this.city.grid);
    this.obstacles = new RoadObstacles(this.graph, statics);
    this.wind = new WindField(params.seed);
    this.traffic = new TrafficSystem(world, c, this.graph, events, params.seed);
    this.controller = new DroneController(c);
    this.physics = new DronePhysics(c, this.drones, statics, this.wind, this.controller, events, this.traffic);
    this.avoidance = new SwarmAvoidance(c, this.physics.hash, this.physics.slots, statics, events);
    this.missions = new MissionManager(
      world, c, statics, this.tree, this.wind, this.controller, this.avoidance, events, params.seed, halfX, halfZ,
    );
    this.missions.pads.rebuild();

    if (scene) this.adopt(scene);
    else {
      this.validated = this.signature();
      this.missions.fleetTarget = options.drones ?? 40;
      this.vehicleTarget = options.vehicles ?? 260;
      this.missions.populate(0);
      this.traffic.populate(this.vehicleTarget, 0);
    }
    this.avoidance.reserve(world.capacity);
    this.history.capture(world, this.movers, c.transform);
    this.scheduler = this.schedule(options.clock ?? null);
  }

  step(): void {
    this.scheduler.run(FIXED_DT, this.tick);
    this.tick++;
  }

  private schedule(clock: (() => number) | null): Scheduler {
    const { c, missions, traffic, physics, avoidance, controller } = this;
    return new Scheduler(clock)
      .add({ name: 'edits', stage: 'INPUT_AI', run: (_dt, tick) => this.checkEdits(tick) })
      .add({ name: 'environment', stage: 'INPUT_AI', run: () => this.advanceEnvironment() })
      .add({ name: 'missions', stage: 'INPUT_AI', run: (_dt, tick) => missions.run(tick) })
      .add({ name: 'population', stage: 'INPUT_AI', run: (_dt, tick) => traffic.manage(this.vehicleTarget, tick) })
      .add({ name: 'guidance', stage: 'CONTROL', run: (_dt, tick) => missions.guide(tick) })
      .add({
        name: 'avoidance', stage: 'CONTROL', run: (_dt, tick) => {
          physics.updateHash();
          avoidance.run(tick);
        },
      })
      .add({
        name: 'flight control', stage: 'CONTROL', run: () => {
          const { indices, count } = this.drones.refresh();
          for (let k = 0; k < count; k++) controller.outer(indices[k]);
        },
      })
      .add({ name: 'traffic', stage: 'CONTROL', run: (_dt, tick) => traffic.step(tick) })
      .add({ name: 'physics', stage: 'PHYSICS', run: (_dt, tick) => physics.step(tick) })
      .add({ name: 'navigation', stage: 'NAVIGATION', run: () => missions.plan() })
      .add({ name: 'transforms', stage: 'RENDER_SYNC', run: () => this.history.capture(this.world, this.movers, c.transform) })
      .add({ name: 'telemetry', stage: 'TELEMETRY', run: () => this.measure() });
  }

  private advanceEnvironment(): void {
    this.wind.advance(FIXED_DT);
    if (this.environment.cycle) this.environment.time = (this.environment.time + DAY_SPEED * FIXED_DT) % 24;
  }

  private measure(): void {
    const { telemetry: out } = this;
    const { control, vehicle } = this.c;
    let airborne = 0;
    let sum = 0;
    let standing = 0;
    for (let k = 0; k < this.drones.count; k++) if (control.mode[this.drones.indices[k]] === ControlMode.FLY) airborne++;
    const { vehicles } = this.traffic;
    for (let k = 0; k < vehicles.count; k++) {
      const v = vehicle.v[vehicles.indices[k]];
      sum += v;
      if (v < 0.1) standing++;
    }
    out.airborne = airborne;
    out.closest = this.avoidance.closest;
    out.speed = vehicles.count > 0 ? sum / vehicles.count : 0;
    out.standing = standing;
  }

  // ---- editing ---------------------------------------------------------------------------------------------------

  /**
   * Creates a building with everything that follows from it: colliders, voxels, pads and road closures. Throws a
   * RangeError and changes nothing if the building has no finite place or is smaller than MIN_FOOTPRINT × MIN_HEIGHT.
   */
  addBuilding(spec: Readonly<BuildingSpec>): Entity {
    assertPlaced(spec, MIN_FOOTPRINT, MIN_HEIGHT);
    const e = this.world.create();
    this.describe(e, spec);
    this.sync(indexOf(e));
    return e;
  }

  addZone(spec: Readonly<ZoneSpec>): Entity {
    assertPlaced(spec, MIN_ZONE, MIN_ZONE);
    const e = this.world.create();
    const i = this.world.add(this.c.zone, e);
    for (const f of ZONE_FIELDS) this.c.zone[f][i] = spec[f];
    this.sync(i);
    return e;
  }

  /** Removes any entity. */
  remove(e: Entity): boolean {
    if (!this.world.destroy(e)) return false;
    this.sync(indexOf(e));
    return true;
  }

  /**
   * Brings everything that is derived from the building or zone at an entity index up to date. Call it after every change
   * to one, its creation and its removal included. The flights are checked at the start of the next tick. Throws a
   * RangeError before anything happens if the new values make no building or zone.
   */
  sync(index: number): void {
    const { statics } = this;
    this.read(index);
    DIRTY.makeEmpty();
    this.addBounds(index);
    statics.removeOwner(index);
    this.place(index);
    this.addBounds(index);
    if (DIRTY.isEmpty()) return;
    this.tree.update(DIRTY);
    this.obstacles.update(DIRTY);
    this.missions.pads.rebuild();
    this.unchecked = true;
  }

  private addBounds(owner: number): void {
    for (const id of this.statics.boxesOf(owner)) DIRTY.union(this.statics.boundsOf(id, BOX));
  }

  private describe(e: Entity, spec: Readonly<BuildingSpec>): void {
    const { building: b } = this.c;
    const i = this.world.add(b, e);
    for (const f of BUILDING_FIELDS) b[f][i] = spec[f];
  }

  /** Loads the building or zone at an entity index into SPEC. Returns its collision flag, or 0 if there is neither. */
  private read(i: number): number {
    const { building: b, zone: z } = this.c;
    if (b.present[i] === 1) {
      for (const f of BUILDING_FIELDS) SPEC[f] = b[f][i];
      assertPlaced(SPEC, MIN_FOOTPRINT, MIN_HEIGHT);
      return SOLID;
    }
    if (z.present[i] === 0) return 0;
    for (const f of ZONE_FIELDS) SPEC[f] = z[f][i];
    assertPlaced(SPEC, MIN_ZONE, MIN_ZONE);
    return NO_FLY;
  }

  /** Adds the colliders of the building or zone at an entity index. */
  private place(i: number): void {
    const flag = this.read(i);
    if (flag === SOLID) placeBuilding(this.statics, SPEC, i);
    else if (flag === NO_FLY) {
      this.statics.addBox(SPEC.x, SPEC.y + SPEC.h / 2, SPEC.z, SPEC.w / 2, SPEC.h / 2, SPEC.d / 2, SPEC.yaw, NO_FLY, i);
    }
  }

  /** Lets flights and traffic react to edits made since the last tick. An edit that has been undone again is none. */
  private checkEdits(tick: number): void {
    if (!this.unchecked) return;
    this.unchecked = false;
    const now = this.signature();
    if (now === this.validated) return;
    this.validated = now;
    this.missions.revalidate(tick);
    this.traffic.clearFootprints(this.statics, tick);
  }

  /** Hash of all buildings and zones. */
  private signature(): string {
    const { building: b, zone: z } = this.c;
    H.reset();
    this.buildings.refresh();
    for (let k = 0; k < this.buildings.count; k++) {
      const i = this.buildings.indices[k];
      H.u32(i);
      for (const f of BUILDING_FIELDS) H.f64(b[f][i]);
    }
    H.u32(-1);
    this.zones.refresh();
    for (let k = 0; k < this.zones.count; k++) {
      const i = this.zones.indices[k];
      H.u32(i);
      for (const f of ZONE_FIELDS) H.f64(z[f][i]);
    }
    return H.digest();
  }

  // ---- saving ----------------------------------------------------------------------------------------------------

  serialize(): SceneData {
    const { wind: w, missions: m } = this;
    return {
      format: SCENE_FORMAT,
      version: SCENE_VERSION,
      city: { ...this.city.params },
      tick: this.tick,
      validated: this.validated,
      wind: { speed: w.speed, heading: w.heading, turbulence: w.turbulence, drift: [w.drift.x, w.drift.y, w.drift.z].map(encodeNumber) },
      environment: { ...this.environment },
      targets: { drones: m.fleetTarget, vehicles: this.vehicleTarget },
      totals: { delivered: m.delivered, lost: m.lost, towed: this.traffic.towed },
      world: this.world.serialize(),
    };
  }

  private adopt(scene: SceneData): void {
    this.tick = scene.tick;
    this.validated = scene.validated;
    this.wind.speed = scene.wind.speed;
    this.wind.heading = scene.wind.heading;
    this.wind.turbulence = scene.wind.turbulence;
    const [x, y, z] = scene.wind.drift.map(decodeNumber);
    this.wind.drift.set(x, y, z);
    Object.assign(this.environment, scene.environment);
    this.missions.fleetTarget = scene.targets.drones;
    this.vehicleTarget = scene.targets.vehicles;
    this.missions.delivered = scene.totals.delivered;
    this.missions.lost = scene.totals.lost;
    this.traffic.towed = scene.totals.towed;
  }

  /** Hash of the complete state. Equal hashes mean that both simulations will go on in exactly the same way. */
  hash(): string {
    const h = new Hasher();
    const { params } = this.city;
    const { wind: w, environment: e, missions: m } = this;
    for (const v of [
      params.seed, params.blocksX, params.blocksZ, this.tick,
      w.speed, w.heading, w.turbulence, w.drift.x, w.drift.y, w.drift.z,
      e.time, Number(e.cycle), Number(e.rain),
      m.fleetTarget, this.vehicleTarget, m.delivered, m.lost, this.traffic.towed,
    ]) h.f64(v);
    h.str(this.validated);
    return this.world.hash(h);
  }
}

const BUILDING_FIELDS = ['x', 'y', 'z', 'yaw', 'w', 'h', 'd', 'style', 'seed', 'district'] as const satisfies readonly (keyof BuildingSpec)[];
const ZONE_FIELDS = ['x', 'y', 'z', 'yaw', 'w', 'h', 'd'] as const satisfies readonly (keyof ZoneSpec)[];
const SPEC: BuildingSpec = { x: 0, y: 0, z: 0, yaw: 0, w: 0, h: 0, d: 0, style: 0, seed: 0, district: 0 };

function assertPlaced(s: Readonly<ZoneSpec>, footprint: number, height: number): void {
  for (const f of ZONE_FIELDS) if (!Number.isFinite(s[f])) throw new RangeError(`Building or zone with ${f} = ${s[f]}`);
  if (s.w < footprint || s.d < footprint || s.h < height) throw new RangeError(`Building or zone too small: ${s.w} × ${s.h} × ${s.d} m`);
}

const DIRTY = new AABB();
const BOX = new AABB();
const H = new Hasher();
