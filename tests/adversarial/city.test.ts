import { describe, expect, it } from 'vitest';
import { NavState, PlanState } from '../../src/engine/ai/missionManager';
import { EventType } from '../../src/engine/core/events';
import { OBB, Rng, Vec3 } from '../../src/engine/core/math';
import { obbOverlap } from '../../src/engine/physics/collision';
import { ControlMode } from '../../src/engine/physics/droneController';
import { DRONE } from '../../src/engine/physics/droneSpec';
import type { BuildingSpec } from '../../src/engine/procedural/building';
import { BuildingStyle } from '../../src/engine/procedural/building';
import { SegmentKind } from '../../src/engine/procedural/roadGraph';
import type { ZoneSpec } from '../../src/engine/simulation';
import { Simulation } from '../../src/engine/simulation';
import { bytesPerCall } from '../helpers/alloc';
import * as helpers from '../helpers/sim';

const { list, at, expectSane } = helpers;
const run = (sim: Simulation, ticks: number): Simulation => helpers.run(sim, ticks, () => expectSane(sim));
const tower = (x: number, z: number, w = 20, h = 120): BuildingSpec => ({ x, y: 0, z, yaw: 0, w, h, d: w, style: BuildingStyle.SLAB, seed: 5, district: 0 });

describe('Hostile places', () => {
  it('zones that appear around flying drones let them out, through no wall and back into no zone', () => {
    const sim = run(new Simulation({ city: { seed: 5, blocksX: 10, blocksZ: 10 }, drones: 24, vehicles: 0 }), 1500);
    const { nav } = sim.c;
    const caught = list(sim.drones).filter((i) => nav.state[i] === NavState.CRUISE).slice(0, 8);
    expect(caught.length).toBe(8);
    const rng = new Rng(3);
    const zones = caught.map((i) => {
      const p = at(sim, i);
      return sim.addZone({ x: p.x + rng.range(-8, 8), y: rng.range(0, p.y - 5), z: p.z + rng.range(-8, 8), yaw: rng.range(-3, 3), w: rng.range(25, 90), h: rng.range(90, 160), d: rng.range(25, 90) }) & 0xfffff;
    });
    const inside = (i: number): boolean => zones.some((q) => sim.statics.boxesOf(q).some((id) => sim.statics.distanceTo(id, at(sim, i)) && sim.statics.hit.t < -0.3));
    expect(caught.every(inside)).toBe(true);
    const out = new Map<number, number>();
    for (let k = 0; k < 2400; k++) {
      run(sim, 1);
      for (const i of list(sim.drones)) {
        if (nav.state[i] === NavState.LOST) continue;
        if (!inside(i)) {
          if (!out.has(i)) out.set(i, k);
        } else if (out.has(i) && nav.state[i] === NavState.CRUISE) throw new Error(`Drone ${i} flew into a zone at tick ${sim.tick}`);
      }
    }
    for (const i of caught) expect(out.get(i)).toBeLessThan(600);
    expect(sim.missions.lost).toBe(0);
    expect(sim.events.totals[EventType.DRONE_STATIC]).toBe(0);
  });

  it('a customer behind walls on all sides is given up at bounded cost, and a waypoint there is reached once they are gone', () => {
    const sim = new Simulation({ city: { seed: 7, blocksX: 8, blocksZ: 8 }, drones: 0, vehicles: 0 });
    // A cage of zones around the goal, with a lid.
    const cage = [
      [0, 230, -40, 100, 60, 20], [0, 230, 40, 100, 60, 20], [-40, 230, 0, 20, 60, 100], [40, 230, 0, 20, 60, 100], [0, 280, 0, 100, 20, 100], [0, 215, 0, 100, 20, 100],
    ].map(([x, y, z, w, h, d]) => sim.addZone({ x, y, z, yaw: 0, w, h, d }));
    const goal = new Vec3(0, 260, 0);
    expect(sim.tree.isFree(goal)).toBe(true);
    const i = sim.missions.spawnAt(new Vec3(120, 260, 0)) & 0xfffff;
    run(sim, 30);
    expect(sim.missions.setWaypoint(i, goal, sim.tick)).toBe(true);
    let worst = 0;
    for (let k = 0; k < 900; k++) {
      run(sim, 1);
      worst = Math.max(worst, sim.missions.planner.expansions);
    }
    expect(sim.c.nav.plan[i]).not.toBe(PlanState.READY);
    expect(worst).toBeLessThanOrEqual(1500);
    expect(at(sim, i).distanceTo(new Vec3(120, 260, 0))).toBeLessThan(3);
    for (const e of cage) sim.remove(e);
    run(sim, 1500);
    expect(at(sim, i).distanceTo(goal)).toBeLessThan(1);
    expect(sim.missions.lost).toBe(0);
  });

  it('a customer whose roof disappears during the final descent is replaced by another one', () => {
    const sim = new Simulation({ city: { seed: 21, blocksX: 8, blocksZ: 8 }, drones: 12, vehicles: 0 });
    const { nav, transform: t, control: c } = sim.c;
    for (const state of [NavState.DESCEND, NavState.DELIVER]) {
      let i = -1;
      for (let k = 0; k < 6000 && i < 0; k++) {
        run(sim, 1);
        i = list(sim.drones).find((n) => nav.state[n] === state && nav.outbound[n] === 1 && t.py[n] - c.ty[n] < 6) ?? -1;
      }
      expect(i).toBeGreaterThanOrEqual(0);
      const old = nav.drop[i];
      const had = nav.delivered[i];
      sim.remove(sim.world.entityAt(sim.statics.owner[old]));
      run(sim, 1);
      expect(nav.state[i]).toBe(NavState.CRUISE);
      expect(nav.drop[i]).not.toBe(old);
      for (let k = 0; k < 6000 && nav.delivered[i] === had; k++) run(sim, 1);
      expect(nav.delivered[i]).toBe(had + 1);
    }
    expect(sim.missions.lost).toBe(0);
    expect(sim.events.totals[EventType.DRONE_STATIC]).toBe(0);
  });

  it('refuses drones inside walls, outside the city and nowhere at all', () => {
    const sim = new Simulation({ city: { seed: 7, blocksX: 6, blocksZ: 6 }, drones: 2, vehicles: 0 });
    const e = sim.addBuilding(tower(0, 0, 40, 100));
    const before = sim.hash();
    for (const p of [new Vec3(0, 50, 0), new Vec3(20.5, 50, 0), new Vec3(5000, 50, 0), new Vec3(0, -20, 0), new Vec3(0, 5000, 0), new Vec3(NaN, 50, 0), new Vec3(0, Infinity, 0)]) {
      expect(sim.missions.spawnAt(p)).toBe(-1);
    }
    expect(sim.hash()).toBe(before);
    const i = sim.missions.spawnAt(new Vec3(30, 103, 0)) & 0xfffff;
    // A waypoint in a wall, in the ground or beyond the edge leads to the nearest place where a drone can be.
    for (const p of [new Vec3(0, 50, 0), new Vec3(10, -30, 60), new Vec3(4000, 100, 0)]) {
      expect(sim.missions.setWaypoint(i, p, sim.tick)).toBe(true);
      run(sim, 3000);
      const { nav } = sim.c;
      expect(at(sim, i).distanceTo(new Vec3(nav.gx[i], nav.gy[i], nav.gz[i]))).toBeLessThan(1);
    }
    for (const p of [new Vec3(NaN, 0, 0), new Vec3(0, Infinity, 0), new Vec3(0, 50, -Infinity)]) expect(sim.missions.setWaypoint(i, p, sim.tick)).toBe(false);
    expect(sim.missions.lost).toBe(0);
    expect(sim.world.isAlive(e)).toBe(true);
  });

  it('refuses buildings and zones without a size or a place, and changes nothing', () => {
    const sim = run(new Simulation({ city: { seed: 7, blocksX: 6, blocksZ: 6 }, drones: 4, vehicles: 10 }), 100);
    const before = sim.hash();
    const zone: ZoneSpec = { x: 0, y: 0, z: 0, yaw: 0, w: 20, h: 20, d: 20 };
    for (const bad of [NaN, Infinity, -Infinity]) {
      for (const f of ['x', 'y', 'z', 'yaw', 'w', 'h', 'd'] as const) {
        expect(() => sim.addBuilding({ ...tower(0, 0), [f]: bad })).toThrow(RangeError);
        expect(() => sim.addZone({ ...zone, [f]: bad })).toThrow(RangeError);
      }
    }
    for (const f of ['w', 'h', 'd'] as const) {
      for (const bad of [0, -5]) {
        expect(() => sim.addBuilding({ ...tower(0, 0), [f]: bad })).toThrow(RangeError);
        expect(() => sim.addZone({ ...zone, [f]: bad })).toThrow(RangeError);
      }
    }
    expect(sim.hash()).toBe(before);
    run(sim, 100);
  });
});

describe('Hostile weather and hardware', () => {
  it('a storm that breaks loose around the fleet costs drones at worst, and the city recovers', () => {
    const sim = run(new Simulation({ city: { seed: 9, blocksX: 10, blocksZ: 10 }, drones: 24, vehicles: 40 }), 1500);
    expect(sim.telemetry.airborne).toBeGreaterThan(15);
    sim.wind.speed = 12;
    sim.wind.turbulence = 0.6;
    run(sim, 1800);
    sim.wind.speed = 3;
    sim.wind.turbulence = 0.2;
    const { delivered } = sim.missions;
    run(sim, 4500);
    expect(sim.drones.refresh().count).toBe(24);
    expect(list(sim.drones).filter((i) => sim.c.nav.state[i] === NavState.LOST).length).toBe(0);
    expect(sim.missions.delivered).toBeGreaterThan(delivered + 10);
  });

  it('a drone with a weak rotor flies on, one with a dead rotor falls, is cleared away and replaced', () => {
    const sim = run(new Simulation({ city: { seed: 9, blocksX: 8, blocksZ: 8 }, drones: 10, vehicles: 0 }), 1200);
    const { rotor, nav } = sim.c;
    const [weak, dead] = list(sim.drones).filter((i) => nav.state[i] === NavState.CRUISE);
    const gone = sim.world.entityAt(dead);
    rotor.e1[weak] = 0.75;
    rotor.e2[dead] = 0;
    run(sim, 900);
    expect(sim.missions.lost).toBe(1);
    expect(sim.world.isAlive(gone)).toBe(false);
    expect(sim.drones.refresh().count).toBe(10);
    expect(nav.state[weak]).not.toBe(NavState.LOST);
    const had = nav.delivered[weak];
    for (let k = 0; k < 8000 && nav.delivered[weak] === had; k++) run(sim, 1);
    expect(nav.delivered[weak]).toBe(had + 1);
    expect(sim.missions.lost).toBe(1);
  });

  it('a drone that is thrown out of the city is written off, not simulated for ever', () => {
    const sim = run(new Simulation({ city: { seed: 9, blocksX: 6, blocksZ: 6 }, drones: 5, vehicles: 0 }), 900);
    const { transform: t } = sim.c;
    const [a, b, c] = list(sim.drones).map((i) => sim.world.entityAt(i));
    t.px[a & 0xfffff] = 3000;
    t.py[b & 0xfffff] = 4000;
    t.py[c & 0xfffff] = -400;
    run(sim, 420);
    for (const e of [a, b, c]) expect(sim.world.isAlive(e)).toBe(false);
    expect(sim.missions.lost).toBe(3);
    expect(sim.drones.refresh().count).toBe(5);
  });

  it('impossible fleet and traffic targets end at what the city can hold', () => {
    const sim = new Simulation({ city: { seed: 9, blocksX: 6, blocksZ: 6 }, drones: 5000, vehicles: 50_000 });
    const homes = Array.from(sim.missions.pads.home.subarray(0, sim.missions.pads.count)).filter((h) => h === 1).length;
    expect(sim.drones.refresh().count).toBeLessThanOrEqual(homes);
    run(sim, 1200);
    expect(sim.drones.refresh().count).toBeLessThanOrEqual(homes);
    expect(sim.drones.count).toBeGreaterThan(homes / 2);
    expect(sim.traffic.vehicles.count).toBeLessThanOrEqual(sim.traffic.capacity);
    sim.missions.fleetTarget = -3;
    sim.vehicleTarget = -7;
    run(sim, sim.traffic.capacity + 1);
    expect(sim.traffic.vehicles.count).toBe(0);
  });
});

describe('Buildings on streets', () => {
  it('traffic drives into none of them, however suddenly they appear, and flows around them', () => {
    const sim = run(new Simulation({ city: { seed: 3, blocksX: 8, blocksZ: 8 }, drones: 0, vehicles: 150 }), 900);
    const { vehicle, transform: t } = sim.c;
    const rng = new Rng(4);
    const hull = new OBB();
    const wall = new OBB();
    const velocity = new Vec3();
    const walls: number[] = [];
    for (let n = 0; n < 12; n++) {
      // Four to fourteen metres in front of the bumper of somebody at full speed, sometimes in a junction.
      const quick = list(sim.traffic.vehicles).filter((i) => vehicle.v[i] > 6);
      const i = rng.pick(quick);
      const d = rng.range(8, 18);
      const e = sim.addBuilding(tower(t.px[i] + d * Math.sin(vehicle.yaw[i]), t.pz[i] + d * Math.cos(vehicle.yaw[i]), rng.range(6, 9), 12));
      walls.push(e & 0xfffff);
      for (let k = 0; k < 150; k++) {
        run(sim, 1);
        for (let q = 0; q < sim.traffic.vehicles.count; q++) {
          sim.traffic.load(q, hull, velocity);
          for (const w of walls) {
            for (const id of sim.statics.boxesOf(w)) {
              if (obbOverlap(hull, sim.statics.getOBB(id, wall))) throw new Error(`tick ${sim.tick}: vehicle ${sim.traffic.entity(q)} is in wall ${w}`);
            }
          }
        }
      }
    }
    expect(sim.graph.closed.filter((v) => v === 1).length).toBeGreaterThan(12);
    run(sim, 1800);
    expect(sim.events.totals[EventType.VEHICLE_VEHICLE]).toBe(0);
    // Nobody is left standing in front of a wall, least of all inside a junction where others have to pass.
    for (const i of list(sim.traffic.vehicles)) {
      const on = sim.graph.segments[vehicle.seg[i]];
      const way = on.kind === SegmentKind.CONNECTOR ? [on.id, on.next[0]] : vehicle.resv[i] < 0 ? [on.id] : [on.id, vehicle.resv[i], sim.graph.segments[vehicle.resv[i]].next[0]];
      if (vehicle.stopT[i] > 25 && way.some((id, k) => sim.graph.obstacleAhead(id, k === 0 ? vehicle.s[i] : 0) < Infinity)) {
        throw new Error(`vehicle ${i} has been standing for ${vehicle.stopT[i].toFixed(0)} s at ${vehicle.s[i].toFixed(1)} of segment ${on.id}, on its way over ${way.join(', ')}`);
      }
    }
    // The city is not jammed: most vehicles move, and the target is met again.
    expect(sim.telemetry.speed).toBeGreaterThan(2);
    expect(sim.traffic.vehicles.count).toBeGreaterThan(140);
    for (const w of walls) sim.remove(sim.world.entityAt(w));
    expect(sim.graph.closed.every((v) => v === 0)).toBe(true);
    const lane = sim.graph.segments.find((s) => s.kind === SegmentKind.LANE);
    expect(lane).toBeDefined();
  });
});

describe('Cost', () => {
  it('a whole tick with forty drones and two hundred vehicles allocates a few kilobytes', () => {
    const sim = new Simulation({ city: { seed: 1337, blocksX: 14, blocksZ: 14 }, drones: 40, vehicles: 200 });
    for (let k = 0; k < 2500; k++) sim.step();
    expect(sim.telemetry.airborne).toBeGreaterThan(25);
    const bytes = bytesPerCall(() => sim.step(), 200, 100, 15);
    expect(bytes).toBeLessThan(10_000);
    expect(list(sim.drones).filter((i) => sim.c.control.mode[i] === ControlMode.FLY && sim.c.rotor.energy[i] > 0.3 * DRONE.battery).length).toBeGreaterThan(20);
  });
});
