import { NavState } from '../engine/ai/missionManager';
import type { Entity, EntitySnapshot } from '../engine/core/ecs/world';
import { indexOf, NULL_ENTITY } from '../engine/core/ecs/world';
import { Vec3 } from '../engine/core/math';
import type { ReadonlyVec3 } from '../engine/core/math';
import { VEHICLES } from '../engine/physics/vehiclePhysics';
import type { BuildingSpec } from '../engine/procedural/building';
import { SegmentKind } from '../engine/procedural/roadGraph';
import type { Simulation, ZoneSpec } from '../engine/simulation';

/** An edit that is not possible right now. The message is meant for the user. */
export class EditError extends Error {}

export interface EditorCommand {
  readonly label: string;
  /** Does the whole edit, or throws and changes nothing. */
  execute(): void;
  /** Reverts exactly what `execute` did, or throws and changes nothing. */
  undo(): void;
  /** Becomes one command with the next step of the same gesture, which has been executed already. */
  absorb?(next: EditorCommand): boolean;
}

/** How commands name an entity. It keeps pointing at the same thing when that has to come back under another id. */
export interface Ref {
  entity: Entity;
}

const HISTORY_LIMIT = 400;

export class History {
  private readonly done: EditorCommand[] = [];
  private readonly undone: EditorCommand[] = [];
  private open = false;
  /** Changes whenever the stacks do. */
  version = 0;

  /**
   * Executes a command and remembers it.
   * @param gesture the command is one step of a gesture that goes on until `seal`
   */
  run(command: EditorCommand, gesture = false): void {
    command.execute();
    this.version++;
    this.undone.length = 0;
    const last = this.done.at(-1);
    const absorbed = gesture && this.open && last?.absorb?.(command) === true;
    this.open = gesture;
    if (absorbed) return;
    this.done.push(command);
    if (this.done.length > HISTORY_LIMIT) this.done.shift();
  }

  /** Ends the gesture that is going on. */
  seal(): void {
    this.open = false;
  }

  /** Label of the command that has been undone, or null if there was none. */
  undo(): string | null {
    return this.move(this.done, this.undone, (c) => c.undo());
  }

  redo(): string | null {
    return this.move(this.undone, this.done, (c) => c.execute());
  }

  /** Undoes a gesture that has been called off, which leaves nothing to redo. */
  cancel(): void {
    if (this.undo() !== null) this.undone.pop();
  }

  private move(from: EditorCommand[], to: EditorCommand[], act: (c: EditorCommand) => void): string | null {
    this.seal();
    const command = from.at(-1);
    if (!command) return null;
    act(command);
    from.pop();
    to.push(command);
    this.version++;
    return command.label;
  }

  get undoLabel(): string | null {
    return this.done.at(-1)?.label ?? null;
  }

  get redoLabel(): string | null {
    return this.undone.at(-1)?.label ?? null;
  }

  get size(): number {
    return this.done.length;
  }

  clear(): void {
    this.done.length = this.undone.length = 0;
    this.open = false;
    this.version++;
  }
}

/** Everything the user can set that belongs to no entity. */
export interface Settings {
  time: number;
  cycle: boolean;
  rain: boolean;
  /** m/s, radians, and standard deviation relative to the mean. */
  windSpeed: number;
  windHeading: number;
  turbulence: number;
  drones: number;
  vehicles: number;
}

export type BuildingField = keyof BuildingSpec;
export type FieldStore = 'building' | 'zone' | 'control' | 'rotor';
export type Values = Readonly<Record<string, number>>;

/** Makes the commands for one simulation. */
export class Commands {
  private readonly refs = new Map<Entity, Ref>();

  constructor(readonly sim: Simulation) {}

  ref(entity: Entity): Ref {
    let r = this.refs.get(entity);
    if (!r) this.refs.set(entity, (r = { entity }));
    return r;
  }

  building(spec: Readonly<BuildingSpec>): CreateEntity {
    const copy = { ...spec };
    return new CreateEntity(this, 'Add building', () => this.sim.addBuilding(copy));
  }

  zone(spec: Readonly<ZoneSpec>): CreateEntity {
    const copy = { ...spec };
    return new CreateEntity(this, 'Add no-fly zone', () => this.sim.addZone(copy));
  }

  drone(at: ReadonlyVec3): CreateEntity {
    const p = new Vec3().copy(at);
    return new CreateEntity(this, 'Spawn drone', () => {
      const e = this.sim.missions.spawnAt(p);
      if (e < 0) throw new EditError('No room for a drone here: too close to something solid or to another drone, or outside the city.');
      return e;
    });
  }

  vehicle(kind: number, x: number, z: number): CreateEntity {
    return new CreateEntity(this, `Spawn ${VEHICLES[kind].name.toLowerCase()}`, () => {
      const e = putOnRoad(this.sim, kind, x, z, 30);
      if (e === NULL_ENTITY) throw new EditError('No room on a lane near this point.');
      return e;
    });
  }

  remove(entity: Entity): DeleteEntity {
    return new DeleteEntity(this, this.ref(entity));
  }

  fields(label: string, entity: Entity, store: FieldStore, values: Values): SetFields {
    return new SetFields(this, label, this.ref(entity), store, values);
  }

  waypoint(entity: Entity, to: ReadonlyVec3 | null): SetWaypoint {
    return new SetWaypoint(this, this.ref(entity), to ? new Vec3().copy(to) : null);
  }

  settings(label: string, values: Partial<Settings>): SetSettings {
    return new SetSettings(this.sim, label, { ...values });
  }

  /** Gives a snapshot its slot back, or another one if that has been used since. */
  restore(ref: Ref, snap: EntitySnapshot): EntitySnapshot {
    const { world } = this.sim;
    const i = indexOf(snap.entity);
    const free = i < world.capacity && world.alive[i] === 0 && ((world.entityAt(i) - snap.entity) >> 20 & 0x7ff) <= 1;
    if (!free) {
      snap = { ...snap, entity: world.create() };
      this.move(ref, snap.entity);
    }
    world.restore(snap);
    return snap;
  }

  move(ref: Ref, to: Entity): void {
    if (ref.entity === to) return;
    if (this.refs.get(ref.entity) === ref) this.refs.delete(ref.entity);
    ref.entity = to;
    this.refs.set(to, ref);
  }
}

/** Index of the entity of a Ref. */
function live(sim: Simulation, ref: Ref): number {
  if (!sim.world.isAlive(ref.entity)) throw new EditError('It no longer exists.');
  return indexOf(ref.entity);
}

const Kind = { STATIC: 0, DRONE: 1, VEHICLE: 2 } as const;
type Kind = (typeof Kind)[keyof typeof Kind];

/** An entity that can be put into the world and taken out again; creating and deleting are the two directions of this. */
abstract class Existence {
  abstract readonly label: string;
  protected snap: EntitySnapshot | null = null;
  private tick = -1;
  /** What taking the entity out did to the target of its population. */
  private change = 0;
  protected what: Kind = Kind.STATIC;

  constructor(protected readonly commands: Commands, protected ref: Ref) {}

  protected kind(i: number): Kind {
    const { c } = this.commands.sim;
    return c.nav.present[i] === 1 ? Kind.DRONE : c.vehicle.present[i] === 1 ? Kind.VEHICLE : Kind.STATIC;
  }

  /** @param forget leave no trace in the generation of the slot */
  protected take(forget: boolean): void {
    const { sim } = this.commands;
    const { entity } = this.ref;
    const i = indexOf(entity);
    let counts = true;
    // A vehicle or drone may have left on its own. Then the simulation has replaced it, and only the target is to change.
    if (sim.world.isAlive(entity)) {
      this.what = this.kind(i);
      this.snap = sim.world.snapshot(entity);
      this.tick = sim.tick;
      // Wrecks and drones on their way out do not count.
      const { nav } = sim.c;
      counts = this.what !== Kind.DRONE || (nav.state[i] !== NavState.LOST && nav.retire[i] === 0);
      if (forget) sim.world.revertCreate(entity);
      else sim.world.destroy(entity);
      sim.sync(i);
    } else this.tick = -1;
    const target = this.what === Kind.DRONE ? sim.missions.fleetTarget : sim.vehicleTarget;
    this.change = counts ? Math.max(0, target - 1) - target : 0;
    this.retarget(this.what, this.change);
  }

  protected bring(): void {
    const { sim } = this.commands;
    const { snap } = this;
    if (!snap) throw new EditError('Nothing to restore.');
    const kind = this.what;
    if (kind === Kind.STATIC || this.tick === sim.tick) {
      this.snap = this.commands.restore(this.ref, snap);
      sim.sync(indexOf(this.ref.entity));
    } else {
      // A wreck would have been cleared away by now.
      if (kind === Kind.DRONE && column(sim, snap, 'nav', 'state') === NavState.LOST) return;
      this.commands.move(this.ref, kind === Kind.DRONE ? bringDrone(sim, snap) : bringVehicle(sim, snap));
    }
    if (kind !== Kind.STATIC) sim.history.place(sim.world, indexOf(this.ref.entity), sim.c.transform);
    this.retarget(kind, -this.change);
  }

  protected retarget(kind: Kind, by: number): void {
    const { sim } = this.commands;
    if (kind === Kind.DRONE) sim.missions.fleetTarget += by;
    else if (kind === Kind.VEHICLE) sim.vehicleTarget += by;
  }
}

export class CreateEntity extends Existence implements EditorCommand {
  constructor(commands: Commands, readonly label: string, private readonly make: () => Entity) {
    super(commands, { entity: NULL_ENTITY });
  }

  /** The new entity, once the command has been executed. */
  get entity(): Entity {
    return this.ref.entity;
  }

  execute(): void {
    if (this.snap) {
      this.bring();
      return;
    }
    const { sim } = this.commands;
    const e = this.make();
    this.ref = this.commands.ref(e);
    const i = indexOf(e);
    this.what = this.kind(i);
    if (this.what === Kind.STATIC) return;
    sim.history.place(sim.world, i, sim.c.transform);
    this.retarget(this.what, 1);
  }

  undo(): void {
    this.take(true);
  }
}

export class DeleteEntity extends Existence implements EditorCommand {
  readonly label: string;

  constructor(commands: Commands, ref: Ref) {
    super(commands, ref);
    const { c } = commands.sim;
    const i = indexOf(ref.entity);
    this.label = `Delete ${c.building.present[i] === 1 ? 'building' : c.zone.present[i] === 1 ? 'no-fly zone' : c.nav.present[i] === 1 ? 'drone' : 'vehicle'}`;
  }

  execute(): void {
    if (!this.snap) live(this.commands.sim, this.ref);
    this.take(false);
  }

  undo(): void {
    this.bring();
  }
}

/** Sets some fields of one component: the shape of a building or zone, the gains or the rotors of a drone. */
export class SetFields implements EditorCommand {
  private before: Values | null = null;

  constructor(private readonly commands: Commands, readonly label: string, private readonly ref: Ref, private readonly store: FieldStore, private after: Values) {}

  execute(): void {
    // Nothing is left to change if a drone has gone since the first time.
    if (this.before && !this.commands.sim.world.isAlive(this.ref.entity)) return;
    const old = this.read();
    this.write(this.after, old);
    this.before = old;
  }

  undo(): void {
    if (this.before && this.commands.sim.world.isAlive(this.ref.entity)) this.write(this.before, this.read());
  }

  absorb(next: EditorCommand): boolean {
    if (!(next instanceof SetFields) || next.ref !== this.ref || next.store !== this.store) return false;
    const mine = Object.keys(this.after);
    if (mine.length !== Object.keys(next.after).length || !mine.every((k) => k in next.after)) return false;
    this.after = next.after;
    return true;
  }

  private read(): Values {
    const i = live(this.commands.sim, this.ref);
    const s = this.commands.sim.c[this.store];
    return Object.fromEntries(Object.keys(this.after).map((k) => [k, s.field(k)[i]]));
  }

  private write(values: Values, old: Values): void {
    const { sim } = this.commands;
    const i = live(sim, this.ref);
    const s = sim.c[this.store];
    const put = (v: Values): void => {
      for (const k of Object.keys(v)) s.field(k)[i] = v[k];
    };
    put(values);
    if (this.store !== 'building' && this.store !== 'zone') return;
    try {
      sim.sync(i);
    } catch (e) {
      put(old);
      if (e instanceof RangeError) throw new EditError(e.message);
      throw e;
    }
  }
}

/** Sends a drone to a point, or back to its mission. */
export class SetWaypoint implements EditorCommand {
  readonly label: string;
  private snap: EntitySnapshot | null = null;
  private tick = -1;

  constructor(private readonly commands: Commands, private readonly ref: Ref, private to: Vec3 | null) {
    this.label = to ? 'Set waypoint' : 'Resume mission';
  }

  execute(): void {
    const { sim } = this.commands;
    if (this.snap && !sim.world.isAlive(this.ref.entity)) return;
    const i = live(sim, this.ref);
    const before = sim.world.snapshot(this.ref.entity);
    if (!this.to) sim.missions.resume(i, sim.tick);
    else if (!sim.missions.setWaypoint(i, this.to, sim.tick)) throw new EditError('This drone cannot take a waypoint: it is landing for good, or its battery is low.');
    this.snap = before;
    this.tick = sim.tick;
  }

  undo(): void {
    const { sim } = this.commands;
    const { snap } = this;
    if (!snap || !sim.world.isAlive(this.ref.entity)) return;
    const i = indexOf(this.ref.entity);
    if (this.tick === sim.tick) sim.world.restore({ ...snap, entity: this.ref.entity });
    else if (this.old('manual') === 1) sim.missions.setWaypoint(i, new Vec3(this.old('gx'), this.old('gy'), this.old('gz')), sim.tick);
    else sim.missions.resume(i, sim.tick);
  }

  absorb(next: EditorCommand): boolean {
    if (!(next instanceof SetWaypoint) || next.ref !== this.ref || !this.to || !next.to) return false;
    this.to = next.to;
    // Only an undo within the tick of the first step can be exact.
    if (next.tick !== this.tick) this.tick = -1;
    return true;
  }

  private old(field: string): number {
    return column(this.commands.sim, this.snap, 'nav', field);
  }
}

export class SetSettings implements EditorCommand {
  private before: Partial<Settings> | null = null;

  constructor(private readonly sim: Simulation, readonly label: string, private after: Partial<Settings>) {}

  execute(): void {
    const now = readSettings(this.sim);
    this.before = Object.fromEntries((Object.keys(this.after) as (keyof Settings)[]).map((k) => [k, now[k]]));
    writeSettings(this.sim, this.after);
  }

  undo(): void {
    if (this.before) writeSettings(this.sim, this.before);
  }

  absorb(next: EditorCommand): boolean {
    if (!(next instanceof SetSettings) || next.label !== this.label) return false;
    this.after = { ...this.after, ...next.after };
    this.before = { ...next.before, ...this.before };
    return true;
  }
}

export class Composite implements EditorCommand {
  constructor(readonly label: string, private readonly parts: readonly EditorCommand[]) {}

  execute(): void {
    this.all(this.parts, (c) => c.execute(), (c) => c.undo());
  }

  undo(): void {
    this.all([...this.parts].reverse(), (c) => c.undo(), (c) => c.execute());
  }

  private all(parts: readonly EditorCommand[], act: (c: EditorCommand) => void, revert: (c: EditorCommand) => void): void {
    let n = 0;
    try {
      for (; n < parts.length; n++) act(parts[n]);
    } catch (e) {
      while (n-- > 0) revert(parts[n]);
      throw e;
    }
  }
}

export function readSettings(sim: Simulation): Settings {
  const { environment: e, wind: w } = sim;
  return {
    time: e.time, cycle: e.cycle, rain: e.rain, windSpeed: w.speed, windHeading: w.heading, turbulence: w.turbulence,
    drones: sim.missions.fleetTarget, vehicles: sim.vehicleTarget,
  };
}

function writeSettings(sim: Simulation, s: Partial<Settings>): void {
  const { environment: e, wind: w } = sim;
  if (s.time !== undefined) e.time = s.time;
  if (s.cycle !== undefined) e.cycle = s.cycle;
  if (s.rain !== undefined) e.rain = s.rain;
  if (s.windSpeed !== undefined) w.speed = s.windSpeed;
  if (s.windHeading !== undefined) w.heading = s.windHeading;
  if (s.turbulence !== undefined) w.turbulence = s.turbulence;
  if (s.drones !== undefined) sim.missions.fleetTarget = s.drones;
  if (s.vehicles !== undefined) sim.vehicleTarget = s.vehicles;
}

/** One field of a snapshot. */
function column(sim: Simulation, snap: EntitySnapshot | null, store: 'nav' | 'transform' | 'control' | 'rotor' | 'vehicle', field: string): number {
  return Number(snap?.stores[store][sim.c[store].fieldNames.indexOf(field)]);
}

/** Puts a drone back near its old place some time after it has been deleted. */
function bringDrone(sim: Simulation, snap: EntitySnapshot): Entity {
  const at = (f: string): number => column(sim, snap, 'transform', f);
  const nav = (f: string): number => column(sim, snap, 'nav', f);
  const p = new Vec3();
  for (let up = 0; up <= 60; up += 3) {
    const e = sim.missions.spawnAt(p.set(at('px'), at('py') + up, at('pz')));
    if (e < 0) continue;
    const i = indexOf(e);
    const { control, rotor } = sim.c;
    for (const f of ['posP', 'velP', 'velI', 'velD', 'attP', 'rateP', 'rateI', 'rateD'] as const) control[f][i] = column(sim, snap, 'control', f);
    for (const f of ['e0', 'e1', 'e2', 'e3', 'energy'] as const) rotor[f][i] = column(sim, snap, 'rotor', f);
    sim.c.nav.delivered[i] = nav('delivered');
    if (nav('manual') === 1) sim.missions.setWaypoint(i, p.set(nav('gx'), nav('gy'), nav('gz')), sim.tick);
    return e;
  }
  throw new EditError('There is no room for the drone where it was.');
}

function bringVehicle(sim: Simulation, snap: EntitySnapshot): Entity {
  const old = (f: string): number => column(sim, snap, 'vehicle', f);
  const e = putOnRoad(sim, old('kind'), column(sim, snap, 'transform', 'px'), column(sim, snap, 'transform', 'pz'), 400);
  if (e === NULL_ENTITY) throw new EditError('There is no room for the vehicle near where it was.');
  sim.c.vehicle.color[indexOf(e)] = old('color');
  return e;
}

/** Puts a standing vehicle on a lane, as near to a point as there is room within a radius. */
function putOnRoad(sim: Simulation, kind: number, x: number, z: number, radius: number): Entity {
  const { graph, traffic } = sim;
  const places: { lane: number; s: number; d: number }[] = [];
  for (const seg of graph.segments) {
    if (seg.kind !== SegmentKind.LANE) continue;
    const p = seg.samples;
    const end = p.length - 4;
    // Lanes are straight: samples hold x, z and more per point.
    const ex = p[end] - p[0];
    const ez = p[end + 1] - p[1];
    const l = Math.hypot(ex, ez);
    const s = ((x - p[0]) * ex + (z - p[1]) * ez) / l;
    const across = Math.abs((x - p[0]) * ez - (z - p[1]) * ex) / l;
    if (across > radius || s < -radius || s > l + radius) continue;
    for (let step = 0; step <= radius; step += 3) {
      for (const t of step === 0 ? [s] : [s - step, s + step]) if (t > 0 && t < l) places.push({ lane: seg.id, s: t, d: Math.hypot(across, step) });
    }
  }
  places.sort((a, b) => a.d - b.d || a.lane - b.lane || a.s - b.s);
  for (const p of places) {
    const e = traffic.spawn(kind, p.lane, p.s, 0, sim.tick);
    if (e !== NULL_ENTITY) return e;
  }
  return NULL_ENTITY;
}
