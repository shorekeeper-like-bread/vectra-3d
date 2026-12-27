import { describe, expect, it } from 'vitest';
import type { EditorCommand } from '../../src/editor/commands';
import { Commands, Composite, CreateEntity, EditError, History, readSettings } from '../../src/editor/commands';
import { serializeScene } from '../../src/editor/serializer';
import { NavState } from '../../src/engine/ai/missionManager';
import { EventType } from '../../src/engine/core/events';
import { indexOf } from '../../src/engine/core/ecs/world';
import { Rng, Vec3 } from '../../src/engine/core/math';
import { VEHICLES } from '../../src/engine/physics/vehiclePhysics';
import { BuildingStyle, District } from '../../src/engine/procedural/building';
import { Simulation } from '../../src/engine/simulation';
import { at, expectSane, list, run, until } from '../helpers/sim';

const CITY = { seed: 21, blocksX: 6, blocksZ: 6 };
const make = (drones = 12, vehicles = 40): Simulation => new Simulation({ city: CITY, drones, vehicles });
const tower = (x: number, z: number, h = 60) => ({ x, y: 0, z, yaw: 0.3, w: 20, h, d: 16, style: BuildingStyle.TOWER, seed: 5, district: District.CBD });
const zone = (x: number, z: number) => ({ x, y: 10, z, yaw: 0, w: 30, h: 50, d: 24 });

/** A random edit that is possible now. */
function randomCommand(c: Commands, rng: Rng): EditorCommand {
  const { sim } = c;
  const { halfX, halfZ } = sim.city;
  const x = rng.range(-halfX, halfX) * 0.9;
  const z = rng.range(-halfZ, halfZ) * 0.9;
  const any = (q: { refresh(): { indices: Int32Array; count: number } }): number => sim.world.entityAt(rng.pick(list(q)));
  switch (rng.int(0, 10)) {
    case 0: return c.building(tower(x, z, rng.range(5, 200)));
    case 1: return c.zone(zone(x, z));
    case 2: return c.drone(new Vec3(x, rng.range(210, 300), z));
    case 3: return c.vehicle(rng.int(0, VEHICLES.length - 1), x, z);
    case 4: return c.remove(any(sim.buildings));
    case 5: return c.remove(any(rng.chance(0.5) ? sim.drones : sim.traffic.vehicles));
    case 6: return c.fields('Move building', any(sim.buildings), 'building', { x, z, yaw: rng.range(-3, 3), h: rng.range(4, 150) });
    case 7: return c.fields('Gains', any(sim.drones), 'control', { velP: rng.range(1, 4), rateI: rng.range(0, 20) });
    case 8: return c.settings('Wind', { windSpeed: rng.range(0, 9), windHeading: rng.range(-3, 3), time: rng.range(0, 24) });
    case 9: return new Composite('Two at once', [c.zone(zone(x, z)), c.remove(any(sim.buildings)), c.settings('Rain', { rain: true })]);
    default: {
      const flying = list(sim.drones).filter((i) => sim.c.nav.state[i] === NavState.CRUISE);
      return flying.length > 0 ? c.waypoint(sim.world.entityAt(rng.pick(flying)), new Vec3(x, 150, z)) : c.zone(zone(x, z));
    }
  }
}

/** Runs random commands until `count` have worked. Those that are refused must not leave a trace. */
function edit(sim: Simulation, history: History, commands: Commands, rng: Rng, count: number, between = 0): void {
  for (let n = 0; n < count;) {
    const before = between === 0 ? sim.hash() : '';
    try {
      history.run(randomCommand(commands, rng));
      n++;
      run(sim, between);
    } catch (e) {
      if (!(e instanceof EditError)) throw e;
      if (between === 0) expect(sim.hash()).toBe(before);
    }
  }
}

describe('undo and redo', () => {
  it.each([1, 2, 3, 4])('25 mixed commands, undone and redone twice, give byte-identical worlds (seed %i)', (seed) => {
    const sim = run(make(), 900);
    const history = new History();
    const rng = new Rng(seed);
    const before = serializeScene(sim);
    const states = [before];
    const commands = new Commands(sim);
    for (let n = 0; n < 25; n++) {
      edit(sim, history, commands, rng, 1);
      states.push(serializeScene(sim));
    }
    expect(new Set(states).size).toBe(26);
    expect(history.size).toBe(25);
    for (let round = 0; round < 2; round++) {
      for (let n = 24; n >= 0; n--) {
        expect(history.undo()).not.toBeNull();
        expect(serializeScene(sim) === states[n]).toBe(true);
      }
      expect(history.undo()).toBeNull();
      for (let n = 1; n <= 25; n++) {
        expect(history.redo()).not.toBeNull();
        expect(serializeScene(sim) === states[n]).toBe(true);
      }
      expect(history.redo()).toBeNull();
    }
    while (history.undo() !== null);
    expect(serializeScene(sim)).toBe(before);
  });

  it('a simulation whose edits have all been undone goes on as if there had been none', () => {
    const sim = run(make(), 900);
    const twin = run(make(), 900);
    const history = new History();
    edit(sim, history, new Commands(sim), new Rng(8), 25);
    while (history.undo() !== null);
    expect(run(sim, 600).hash()).toBe(run(twin, 600).hash());
    // The derived structures are the same as well.
    expect(sim.statics.bvh.root).toBeGreaterThanOrEqual(0);
    expect(sim.tree.count).toBe(twin.tree.count);
  });

  it.each([11, 12, 13])('while the simulation runs, edits, undo and redo in any order keep the world sound (seed %i)', (seed) => {
    const sim = run(make(), 600);
    const history = new History();
    const commands = new Commands(sim);
    const rng = new Rng(seed);
    const buildings = list(sim.buildings).length;
    const vehicles = sim.vehicleTarget;
    let refused = 0;
    for (let n = 0; n < 120; n++) {
      const what = rng.next();
      try {
        if (what < 0.5) history.run(randomCommand(commands, rng));
        else if (what < 0.8) history.undo();
        else history.redo();
      } catch (e) {
        if (!(e instanceof EditError)) throw e;
        refused++;
      }
      run(sim, rng.int(0, 40), () => expectSane(sim));
      expect(sim.vehicleTarget).toBeGreaterThanOrEqual(0);
      expect(sim.missions.fleetTarget).toBeGreaterThanOrEqual(0);
    }
    expect(refused).toBeLessThan(60);
    for (let n = 0; history.undoLabel !== null && n < 400; n++) {
      try {
        history.undo();
      } catch (e) {
        if (!(e instanceof EditError)) throw e;
        run(sim, 60);
      }
    }
    expect(history.undoLabel).toBeNull();
    expect(list(sim.buildings).length).toBe(buildings);
    expect(list(sim.zones).length).toBe(0);
    expect(sim.vehicleTarget).toBe(vehicles);
    expect(sim.missions.fleetTarget).toBe(12);
    run(sim, 300, () => expectSane(sim));
  });
});

describe('commands', () => {
  it('a deleted building whose slot has been taken comes back elsewhere, and older commands about it still find it', () => {
    const sim = run(make(4, 10), 60);
    const history = new History();
    const c = new Commands(sim);
    const e = sim.world.entityAt(list(sim.buildings)[3]);
    const { building: b } = sim.c;
    const h = b.h[indexOf(e)];
    history.run(c.fields('Resize', e, 'building', { h: h + 20 }));
    history.run(c.remove(e));
    const other = sim.addZone(zone(0, 0));
    expect(indexOf(other)).toBe(indexOf(e));
    history.undo();
    const now = list(sim.buildings).filter((i) => b.h[i] === h + 20);
    expect(now).toHaveLength(1);
    expect(now[0]).not.toBe(indexOf(e));
    expect(sim.statics.boxesOf(now[0]).length).toBeGreaterThan(0);
    history.undo();
    expect(b.h[now[0]]).toBe(h);
    expect(sim.world.isAlive(other)).toBe(true);
    history.redo();
    history.redo();
    expect(b.present[now[0]]).toBe(0);
  });

  it('a drone that is deleted and brought back later keeps what it had learned, and flies', () => {
    const sim = make(6, 0);
    const i = until(sim, (k) => sim.c.nav.state[k] === NavState.CRUISE);
    const e = sim.world.entityAt(i);
    const history = new History();
    const c = new Commands(sim);
    history.run(c.fields('Gains', e, 'control', { velP: 3.21 }));
    const p = at(sim, i);
    history.run(c.remove(e));
    expect(sim.missions.fleetTarget).toBe(5);
    run(sim, 200);
    history.undo();
    expect(sim.missions.fleetTarget).toBe(6);
    const back = list(sim.drones).find((k) => sim.c.control.velP[k] === 3.21)!;
    expect(at(sim, back).distanceTo(p)).toBeLessThan(10);
    run(sim, 1200, () => expectSane(sim));
    expect(sim.world.isAlive(sim.world.entityAt(back))).toBe(true);
    history.undo();
    expect(sim.c.control.velP[back]).not.toBe(3.21);
  });

  it('what moves comes back beside whatever has taken its place meanwhile', () => {
    const sim = run(make(6, 40), 600);
    const history = new History();
    const c = new Commands(sim);
    const drone = c.drone(new Vec3(0, 260, 0));
    history.run(drone);
    history.run(c.remove(drone.entity));
    // Vehicles queue where one has been deleted, so its old place on the lane is soon taken.
    const car = list(sim.traffic.vehicles).find((i) => sim.c.vehicle.v[i] > 5) ?? -1;
    history.run(c.remove(sim.world.entityAt(car)));
    sim.step();
    const other = sim.missions.spawnAt(new Vec3(0.2, 260, 0.1));
    expect(other).toBeGreaterThanOrEqual(0);
    const cars = list(sim.traffic.vehicles).length;
    history.undo();
    history.undo();
    expect(list(sim.traffic.vehicles)).toHaveLength(cars + 1);
    const back = drone.entity;
    expect(sim.world.isAlive(back)).toBe(true);
    const gap = at(sim, indexOf(back)).distanceTo(at(sim, indexOf(other)));
    expect(gap).toBeGreaterThan(1.5);
    expect(gap).toBeLessThan(20);
    const hits = sim.events.totals[EventType.DRONE_DRONE];
    run(sim, 600, () => expectSane(sim));
    expect(sim.events.totals[EventType.DRONE_DRONE]).toBe(hits);
  });

  it('commands about a drone that has gone on its own do not block the history', () => {
    const sim = make(4, 0);
    const i = until(sim, (k) => sim.c.nav.state[k] === NavState.CRUISE);
    const e = sim.world.entityAt(i);
    const history = new History();
    const c = new Commands(sim);
    history.run(c.settings('Time', { time: 3 }));
    history.run(c.fields('Gains', e, 'control', { velP: 3 }));
    history.run(c.waypoint(e, new Vec3(0, 200, 0)));
    sim.remove(e);
    while (history.undo() !== null);
    expect(sim.environment.time).toBe(10);
    while (history.redo() !== null);
    expect(sim.environment.time).toBe(3);
    expect(() => history.run(c.fields('Gains', e, 'control', { velP: 3 }))).toThrow(EditError);
  });

  it('one gesture is one command, and the next gesture another', () => {
    const sim = make(2, 0);
    const history = new History();
    const c = new Commands(sim);
    const e = sim.world.entityAt(list(sim.buildings)[0]);
    const { building: b } = sim.c;
    const x = b.x[indexOf(e)];
    const before = sim.hash();
    for (let k = 1; k <= 10; k++) history.run(c.fields('Move', e, 'building', { x: x + k }), true);
    expect(history.size).toBe(1);
    history.seal();
    for (let k = 1; k <= 10; k++) history.run(c.fields('Move', e, 'building', { x: x + 20 + k }), true);
    expect(history.size).toBe(2);
    // Another field or another entity is another command even without a pause.
    history.run(c.fields('Turn', e, 'building', { yaw: 1 }), true);
    history.run(c.settings('Wind', { windSpeed: 7 }), true);
    history.run(c.settings('Wind', { turbulence: 0.4 }), true);
    expect(history.size).toBe(4);
    history.undo();
    expect(readSettings(sim)).toMatchObject({ windSpeed: 5, turbulence: 0.25 });
    history.undo();
    history.undo();
    expect(b.x[indexOf(e)]).toBe(x + 10);
    history.undo();
    expect(sim.hash()).toBe(before);
    history.redo();
    expect(b.x[indexOf(e)]).toBe(x + 10);
  });

  it('refused commands and half-done composites leave nothing behind', () => {
    const sim = run(make(6, 20), 300);
    const history = new History();
    const c = new Commands(sim);
    const before = serializeScene(sim);
    const e = sim.world.entityAt(list(sim.buildings)[0]);
    const inside = new Vec3(sim.c.building.x[indexOf(e)], 1, sim.c.building.z[indexOf(e)]);
    expect(() => history.run(c.drone(inside))).toThrow(EditError);
    expect(() => history.run(c.vehicle(0, 5000, 5000))).toThrow(EditError);
    expect(() => history.run(c.fields('Shrink', e, 'building', { w: 0.1 }))).toThrow(EditError);
    expect(() => history.run(new Composite('Half', [c.zone(zone(0, 0)), c.remove(e), c.drone(inside)]))).toThrow(EditError);
    expect(history.size).toBe(0);
    expect(serializeScene(sim)).toBe(before);
  });

  it('spawned vehicles and drones stay: the targets grow with them', () => {
    const sim = run(make(5, 30), 300);
    const history = new History();
    const c = new Commands(sim);
    const lane = sim.graph.segments.reduce((a, b) => (b.kind === 0 && b.length > a.length ? b : a));
    const v = c.vehicle(1, (lane.samples[0] + lane.samples[4]) / 2, (lane.samples[1] + lane.samples[5]) / 2);
    const d = c.drone(new Vec3(0, 260, 0));
    history.run(v);
    history.run(d);
    expect(v).toBeInstanceOf(CreateEntity);
    expect(sim.vehicleTarget).toBe(31);
    run(sim, 300);
    expect(sim.world.isAlive(v.entity)).toBe(true);
    expect(sim.world.isAlive(d.entity)).toBe(true);
    // Shown at once, not only after the next tick.
    const e = c.drone(new Vec3(40, 270, 40));
    history.run(e);
    const p = new Vec3();
    sim.history.sample(indexOf(e.entity), 0.3, p, { set: () => ({ normalize: () => undefined }) } as never);
    expect(p.y).toBeCloseTo(270);
  });
});
