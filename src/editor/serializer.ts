import { NavState } from '../engine/ai/missionManager';
import type { Components } from '../engine/components';
import { defineComponents } from '../engine/components';
import type { Json } from '../engine/core/ecs/store';
import { decodeNumber } from '../engine/core/ecs/store';
import type { WorldData } from '../engine/core/ecs/world';
import { indexOf, World } from '../engine/core/ecs/world';
import { VEHICLES } from '../engine/physics/vehiclePhysics';
import { BuildingStyle, District, MIN_FOOTPRINT, MIN_HEIGHT } from '../engine/procedural/building';
import { MAX_BLOCKS, MIN_BLOCKS } from '../engine/procedural/cityGenerator';
import { SegmentKind } from '../engine/procedural/roadGraph';
import type { SceneData } from '../engine/simulation';
import { MIN_ZONE, SCENE_FORMAT, SCENE_VERSION, Simulation } from '../engine/simulation';

/** What is wrong with a scene file, in words for the user. */
export class SceneError extends Error {}

/** More than any city needs, and little enough to load. */
const MAX_ENTITIES = 50000;
/** Nothing in a scene is farther from the origin. */
const MAX_COORDINATE = 1e5;

export function serializeScene(sim: Simulation): string {
  const { world, ...head } = sim.serialize();
  // One line per column: readable, and a change to one entity is a small change to the file.
  const lines = (o: Readonly<Record<string, unknown>>, pad: string): string => {
    const rows = Object.entries(o).map(([k, v]) => `${pad}  ${JSON.stringify(k)}: ${JSON.stringify(v)}`);
    return rows.length > 0 ? `{\n${rows.join(',\n')}\n${pad}}` : '{}';
  };
  const stores = Object.entries(world.stores).map(([k, s]) => `      ${JSON.stringify(k)}: {\n        "ids": ${JSON.stringify(s.ids)},\n        "fields": ${lines(s.fields, '        ')}\n      }`);
  const body = `{
    "entities": ${JSON.stringify(world.entities)},
    "generations": ${JSON.stringify(world.generations)},
    "stores": {\n${stores.join(',\n')}\n    },
    "maps": ${lines(world.maps, '    ')}
  }`;
  return `${lines(head, '').slice(0, -2)},\n  "world": ${body}\n}\n`;
}

/** Reads and checks a scene. Throws a SceneError that says what is wrong. */
export function parseScene(text: string): SceneData {
  let raw: Json;
  try {
    raw = JSON.parse(text) as Json;
  } catch {
    throw new SceneError('This file is not valid JSON.');
  }
  const o = object(raw, 'scene');
  if (o.format !== SCENE_FORMAT) throw new SceneError('This is not a VECTRA-3D scene.');
  if (o.version !== SCENE_VERSION) throw new SceneError(`Scene version ${JSON.stringify(o.version)} is not supported; this program reads version ${SCENE_VERSION}.`);
  const city = object(o.city, 'city');
  const wind = object(o.wind, 'wind');
  const env = object(o.environment, 'environment');
  const targets = object(o.targets, 'targets');
  const totals = object(o.totals, 'totals');
  const drift = array(wind.drift, 'wind.drift');
  if (drift.length !== 3) throw new SceneError('wind.drift needs three numbers.');
  if (typeof o.validated !== 'string') throw new SceneError('validated is missing.');
  const count = (v: Json | undefined, name: string): number => integer(v, name, 0, 0x7fffffff);
  return {
    format: SCENE_FORMAT,
    version: SCENE_VERSION,
    city: {
      seed: integer(city.seed, 'city.seed', -0x80000000, 0xffffffff),
      blocksX: integer(city.blocksX, 'city.blocksX', MIN_BLOCKS, MAX_BLOCKS),
      blocksZ: integer(city.blocksZ, 'city.blocksZ', MIN_BLOCKS, MAX_BLOCKS),
    },
    tick: count(o.tick, 'tick'),
    validated: o.validated,
    wind: {
      speed: number(wind.speed, 'wind.speed', 0, 100),
      heading: number(wind.heading, 'wind.heading', -100, 100),
      turbulence: number(wind.turbulence, 'wind.turbulence', 0, 5),
      drift: drift.map((v, i) => {
        number(v, `wind.drift[${i}]`, -1e12, 1e12);
        return v;
      }),
    },
    environment: {
      time: number(env.time, 'environment.time', 0, 24),
      cycle: flag(env.cycle, 'environment.cycle'),
      rain: flag(env.rain, 'environment.rain'),
    },
    targets: { drones: count(targets.drones, 'targets.drones'), vehicles: count(targets.vehicles, 'targets.vehicles') },
    totals: { delivered: count(totals.delivered, 'totals.delivered'), lost: count(totals.lost, 'totals.lost'), towed: count(totals.towed, 'totals.towed') },
    world: world(o.world),
  };
}

/** Builds a simulation from the text of a scene. */
export function loadScene(text: string, clock: (() => number) | null = null): Simulation {
  const scene = parseScene(text);
  let sim: Simulation;
  try {
    sim = new Simulation({ clock }, scene);
  } catch (e) {
    throw new SceneError(`The scene is inconsistent: ${e instanceof Error ? e.message : String(e)}`);
  }
  checkRoads(sim);
  return sim;
}

// ---- parts ---------------------------------------------------------------------------------------------------------

type Obj = Readonly<Record<string, Json | undefined>>;

function object(v: Json | undefined, name: string): Obj {
  if (typeof v !== 'object' || v === null || Array.isArray(v)) throw new SceneError(`${name} is missing or no object.`);
  return v;
}

function array(v: Json | undefined, name: string): readonly Json[] {
  if (!Array.isArray(v)) throw new SceneError(`${name} is missing or no list.`);
  return v;
}

function flag(v: Json | undefined, name: string): boolean {
  if (typeof v !== 'boolean') throw new SceneError(`${name} has to be true or false.`);
  return v;
}

function number(v: Json | undefined, name: string, min: number, max: number): number {
  let n = NaN;
  try {
    n = decodeNumber(v);
  } catch {
    // Reported below.
  }
  if (!(n >= min && n <= max)) throw new SceneError(`${name} is ${JSON.stringify(v) ?? 'missing'}; it has to be a number from ${min} to ${max}.`);
  return n;
}

function integer(v: Json | undefined, name: string, min: number, max: number): number {
  const n = number(v, name, min, max);
  if (!Number.isInteger(n)) throw new SceneError(`${name} has to be a whole number.`);
  return n;
}

type Range = readonly [min: number, max: number];
const UNIT: Range = [0, 1];
const PLACE: Range = [-MAX_COORDINATE, MAX_COORDINATE];
const SIZE: Range = [0, 5000];

/** Fields whose values mean something only within a range. Everything else just has to be finite and of its type. */
const RANGES: Readonly<Record<string, Readonly<Record<string, Range>>>> = {
  transform: { px: PLACE, py: PLACE, pz: PLACE, qx: [-1, 1], qy: [-1, 1], qz: [-1, 1], qw: [-1, 1] },
  body: { mass: [0.1, 1e4] },
  rotor: { e0: UNIT, e1: UNIT, e2: UNIT, e3: UNIT, energy: [0, 1e9] },
  control: { mode: [0, 2] },
  vehicle: { kind: [0, VEHICLES.length - 1], v: [0, 100] },
  nav: { state: [0, NavState.LOST], plan: [0, 3], outbound: UNIT, manual: UNIT, retire: UNIT, gx: PLACE, gy: PLACE, gz: PLACE },
  building: {
    x: PLACE, y: PLACE, z: PLACE, w: [MIN_FOOTPRINT, SIZE[1]], h: [MIN_HEIGHT, SIZE[1]], d: [MIN_FOOTPRINT, SIZE[1]],
    style: [0, BuildingStyle.VERTIPORT], district: [0, District.VERTIPORT],
  },
  zone: { x: PLACE, y: PLACE, z: PLACE, w: [MIN_ZONE, SIZE[1]], h: [MIN_ZONE, SIZE[1]], d: [MIN_ZONE, SIZE[1]] },
};
const TYPES = { f64: [-1e15, 1e15], f32: [-1e15, 1e15], i32: [-0x80000000, 0x7fffffff], u8: [0, 255] } as const satisfies Record<string, Range>;

/** Components of each kind of entity. */
const KINDS: Readonly<Record<string, readonly string[]>> = {
  building: ['building'],
  zone: ['zone'],
  vehicle: ['transform', 'vehicle'],
  nav: ['transform', 'body', 'rotor', 'control', 'air', 'nav'],
};

function world(v: Json | undefined): WorldData {
  const o = object(v, 'world');
  const list = array(o.entities, 'world.entities');
  if (list.length > MAX_ENTITIES) throw new SceneError(`The scene has more than ${MAX_ENTITIES} entities.`);
  const alive = new Set<number>();
  let last = -1;
  const entities = list.map((e, k) => {
    const id = integer(e, `world.entities[${k}]`, 0, 0x7fffffff);
    const i = indexOf(id);
    if (i <= last || i >= MAX_ENTITIES * 2) throw new SceneError('world.entities is not in order.');
    alive.add((last = i));
    return id;
  });
  last = -1;
  const generations = array(o.generations, 'world.generations').map((g, k) => {
    const pair = array(g, `world.generations[${k}]`);
    const i = integer(pair[0], `world.generations[${k}]`, 0, MAX_ENTITIES * 2 - 1);
    if (pair.length !== 2 || i <= last || alive.has(i)) throw new SceneError('world.generations is inconsistent.');
    last = i;
    return [i, integer(pair[1], `world.generations[${k}]`, 1, 0x7ff)] as const;
  });

  const { stores: known, maps: lists } = layout();
  const given = object(o.stores, 'world.stores');
  const owners: Record<string, ReadonlySet<number>> = {};
  const stores: Record<string, { ids: readonly number[]; fields: Record<string, readonly (number | string)[]> }> = {};
  for (const { name, fieldNames, schema } of known) {
    const s = object(given[name], `world.stores.${name}`);
    const ids = indices(s.ids, `world.stores.${name}.ids`, alive);
    const columns = object(s.fields, `world.stores.${name}.fields`);
    const fields: Record<string, readonly (number | string)[]> = {};
    for (const f of fieldNames) {
      const path = `${name}.${f}`;
      const column = array(columns[f], path);
      if (column.length !== ids.length) throw new SceneError(`${path} has ${column.length} values for ${ids.length} entities.`);
      const type = schema[f];
      const [min, max] = RANGES[name]?.[f] ?? TYPES[type];
      const whole = type === 'i32' || type === 'u8';
      column.forEach((x, k) => (whole ? integer(x, `${path}[${k}]`, min, max) : number(x, `${path}[${k}]`, min, max)));
      fields[f] = column as readonly (number | string)[];
    }
    owners[name] = new Set(ids);
    stores[name] = { ids, fields };
  }
  checkKinds(alive, owners);
  checkRotations(stores.transform.fields);

  const chains = object(o.maps, 'world.maps');
  const maps: Record<string, (readonly [number, Json])[]> = {};
  for (const name of lists) {
    last = -1;
    const owner = owners[name === 'path' ? 'nav' : 'vehicle'];
    maps[name] = array(chains[name], `world.maps.${name}`).map((e, k) => {
      const path = `${name}[${k}]`;
      const pair = array(e, path);
      const i = integer(pair[0], path, 0, 0x7fffffff);
      if (pair.length !== 2 || i <= last || !owner.has(i)) throw new SceneError(`${path} belongs to nothing.`);
      last = i;
      const values = array(pair[1], path);
      if (name === 'path') {
        if (values.length % 3 !== 0) throw new SceneError(`${path} is no list of points.`);
        values.forEach((x) => number(x, path, ...PLACE));
      } else values.forEach((x) => integer(x, path, 0, 0x7fffffff));
      return [i, pair[1]] as const;
    });
  }
  const paths = new Map(maps.path.map(([i, p]) => [i, (p as Json[]).length / 3]));
  stores.nav.ids.forEach((i, k) => {
    const leg = Number(stores.nav.fields.leg[k]);
    if (leg < 0 || leg > (paths.get(i) ?? leg)) throw new SceneError(`Drone ${i} is on a leg that its path does not have.`);
  });
  return { entities, generations, stores, maps };
}

/** What the engine stores, from the engine itself. */
function layout(): { stores: readonly { name: string; fieldNames: readonly string[]; schema: Components['nav']['schema'] }[]; maps: readonly string[] } {
  const c = defineComponents(new World(1));
  const all = (Object.keys(c) as (keyof Components)[]).map((k) => c[k]);
  return { stores: all.filter((s) => 'schema' in s).filter((s) => !s.transient), maps: [c.route.name, c.path.name] };
}

function indices(v: Json | undefined, name: string, alive: ReadonlySet<number>): number[] {
  let last = -1;
  return array(v, name).map((x) => {
    const i = integer(x, name, 0, 0x7fffffff);
    if (i <= last || !alive.has(i)) throw new SceneError(`${name} is inconsistent with the list of entities.`);
    return (last = i);
  });
}

function checkKinds(alive: ReadonlySet<number>, owners: Readonly<Record<string, ReadonlySet<number>>>): void {
  for (const i of alive) {
    const kind = Object.keys(KINDS).filter((k) => owners[k].has(i));
    const parts = Object.keys(owners).filter((k) => owners[k].has(i));
    if (kind.length !== 1 || parts.length !== KINDS[kind[0]].length || !KINDS[kind[0]].every((k) => parts.includes(k))) {
      throw new SceneError(`Entity ${i} is neither a building, a zone, a vehicle nor a drone.`);
    }
  }
}

function checkRotations(t: Readonly<Record<string, readonly (number | string)[]>>): void {
  t.qx.forEach((_, k) => {
    const n = Math.hypot(...['qx', 'qy', 'qz', 'qw'].map((f) => decodeNumber(t[f][k])));
    if (Math.abs(n - 1) > 1e-6) throw new SceneError(`transform[${k}] has no valid rotation.`);
  });
}

/** Lanes and routes of the vehicles have to exist in the road network of the city. */
function checkRoads(sim: Simulation): void {
  const { segments, roads } = sim.graph;
  const { vehicle: a, route } = sim.c;
  const { indices: who, count } = sim.traffic.vehicles.refresh();
  for (let k = 0; k < count; k++) {
    const i = who[k];
    const seg = segments[a.seg[i]];
    const way = route.get(i) as ArrayLike<number> | undefined;
    const connector = (id: number): boolean => segments[id]?.kind === SegmentKind.CONNECTOR;
    if (
      !seg || !way || a.s[i] < -1 || a.s[i] > seg.length + 1 || !seg.next.includes(a.next[i]) || (a.resv[i] !== -1 && !connector(a.resv[i]))
      || (a.lcFrom[i] !== -1 && segments[a.lcFrom[i]]?.kind !== SegmentKind.LANE)
      || Array.from(way).some((r) => !roads[r]) || a.leg[i] < 0 || a.leg[i] > way.length
    ) throw new SceneError(`Vehicle ${i} is on a road that does not exist.`);
  }
}
