import { describe, expect, it } from 'vitest';
import { NavState, PlanState } from '../../src/engine/ai/missionManager';
import { APPROACH_HEIGHT } from '../../src/engine/ai/pads';
import { Avoid } from '../../src/engine/ai/swarmAvoidance';
import { EventType } from '../../src/engine/core/events';
import { Vec3 } from '../../src/engine/core/math';
import { ControlMode } from '../../src/engine/physics/droneController';
import { DRONE } from '../../src/engine/physics/droneSpec';
import { SOLID } from '../../src/engine/physics/staticWorld';
import type { BuildingSpec } from '../../src/engine/procedural/building';
import { BuildingStyle } from '../../src/engine/procedural/building';
import { Simulation } from '../../src/engine/simulation';
import { at, list, run, until } from '../helpers/sim';

/** Above all roofs of the small city. */
const HIGH = 290;
const make = (drones: number, blocks = 8): Simulation => new Simulation({ city: { seed: 21, blocksX: blocks, blocksZ: blocks }, drones, vehicles: 0 });
const block = (x: number, y: number, z: number, w: number, h: number, style: number = BuildingStyle.SLAB): BuildingSpec => ({ x, y, z, yaw: 0, w, h, d: w, style, seed: 4, district: 0 });
const speed = (sim: Simulation, i: number): number => Math.hypot(sim.c.body.vx[i], sim.c.body.vy[i], sim.c.body.vz[i]);
const outbound = (sim: Simulation, state: number, min = 0) => (i: number): boolean =>
  sim.c.nav.state[i] === state && sim.c.nav.outbound[i] === 1 && sim.c.nav.plan[i] === PlanState.READY && speed(sim, i) > min;
const customer = (sim: Simulation, i: number): number => sim.statics.owner[sim.c.nav.drop[i]];
const unharmed = (sim: Simulation): void => {
  expect(sim.missions.lost).toBe(0);
  for (const type of [EventType.DRONE_STATIC, EventType.DRONE_DRONE]) expect(sim.events.totals[type]).toBe(0);
};

describe('Landing pads', () => {
  it('need a free column up to the ceiling, free voxels beside it and room to turn below the ceiling', () => {
    const sim = make(0);
    const { pads } = sim.missions;
    // Pads at y = 4n − 0.7, so that the voxels around a low obstacle end below the height from which voxels matter.
    const top = 279.3;
    const x = 2;
    const z = 2;
    sim.addBuilding(block(x, 262, z, 30, top - 0.3 - 262, BuildingStyle.VERTIPORT));
    const usable = (px: number, pz: number, y = top): boolean => {
      for (let k = 0; k < pads.count; k++) if (Math.hypot(pads.x[k] - px, pads.y[k] - y, pads.z[k] - pz) < 0.1) return pads.usable[k] === 1;
      throw new Error('no such pad');
    };
    const spacing = 10.5;
    const others = (): boolean => [[-1, -1], [-1, 0], [-1, 1], [1, -1], [1, 0], [1, 1]].every(([a, b]) => usable(x + a * spacing, z + b * spacing));
    expect(usable(x, z) && others()).toBe(true);

    const obstacles: [string, () => number][] = [
      ['a zone low above the pad', () => sim.addZone({ x, y: top + 3.5, z, yaw: 0, w: 2, h: 1, d: 2 })],
      ['a crane beside its axis', () => sim.addBuilding(block(x, top + 0.3, z + 5, 6, 3))],
      ['a zone high up beside the column', () => sim.addZone({ x: x + 4.5, y: top + 16, z, yaw: 0, w: 2, h: 10, d: 2 })],
    ];
    for (const [what, add] of obstacles) {
      const e = add();
      expect(usable(x, z), what).toBe(false);
      sim.remove(e);
      expect(usable(x, z), what).toBe(true);
    }
    for (const [y, ok] of [[304.3, true], [306.3, false]] as const) {
      const e = sim.addBuilding(block(100, 290, 100, 30, y - 0.3 - 290, BuildingStyle.VERTIPORT));
      expect(usable(100, 100, y)).toBe(ok);
      sim.remove(e);
    }
  });
});

describe('Battery', () => {
  it('drones charge to half before they take off', () => {
    const sim = make(12);
    const { nav, rotor: r } = sim.c;
    for (const i of list(sim.drones)) r.energy[i] = 0.3 * DRONE.battery;
    const off = new Map<number, number>();
    run(sim, 2400, () => {
      for (const i of list(sim.drones)) if (nav.state[i] !== NavState.IDLE && !off.has(i)) off.set(i, r.energy[i] / DRONE.battery);
    });
    expect(off.size).toBe(12);
    for (const charge of off.values()) expect(charge).toBeGreaterThan(0.499);
  });

  it.each([[0, 'no wind', 0.33], [7, 'the wind behind it', 0.33], [7, 'the wind against it', 0.78]])('a drone at the other end of the city turns back in time (%i m/s, %s)', (wind, how, most) => {
    const sim = make(1, 20);
    const { nav, rotor: r } = sim.c;
    const [i] = list(sim.drones);
    const home = at(sim, i);
    sim.wind.speed = 0;
    expect(sim.missions.setWaypoint(i, new Vec3(home.x > 0 ? -640 : 640, 300, home.z > 0 ? -640 : 640), sim.tick)).toBe(true);
    const corner = new Vec3(nav.gx[i], nav.gy[i], nav.gz[i]);
    expect(Math.hypot(corner.x - home.x, corner.z - home.z)).toBeGreaterThan(1300);
    until(sim, () => at(sim, i).distanceTo(corner) < 5, 9000);
    sim.wind.speed = wind;
    sim.wind.heading = Math.atan2(corner.x - home.x, corner.z - home.z) + (how === 'the wind behind it' ? Math.PI : 0);
    // It waits there until the battery sends it home. That is not to take all night.
    until(sim, () => {
      if (nav.manual[i] === 1) r.energy[i] -= 2e-4 * DRONE.battery;
      return nav.manual[i] === 0;
    }, 9000);
    expect(r.energy[i] / DRONE.battery).toBeLessThan(most);
    until(sim, () => nav.state[i] === NavState.IDLE, 20000);
    expect(r.energy[i]).toBeGreaterThan(0.12 * DRONE.battery);
    unharmed(sim);
  });

  it('a drone that runs low breaks off its mission or its waypoint, and gets home', () => {
    const sim = make(12);
    const { nav, rotor: r } = sim.c;
    const i = until(sim, outbound(sim, NavState.CRUISE, 8));
    r.energy[i] = 0.17 * DRONE.battery;
    sim.step();
    expect([nav.outbound[i], nav.drop[i]]).toEqual([0, -1]);
    const k = until(sim, (n) => n !== i && outbound(sim, NavState.CRUISE, 8)(n));
    expect(sim.missions.setWaypoint(k, new Vec3(0, 200, 0), sim.tick)).toBe(true);
    run(sim, 30);
    r.energy[k] = 0.17 * DRONE.battery;
    sim.step();
    expect(nav.manual[k]).toBe(0);
    expect(sim.missions.setWaypoint(k, new Vec3(0, 200, 0), sim.tick)).toBe(false);
    for (const n of [i, k]) {
      const made = nav.delivered[n];
      until(sim, (m) => m === n && nav.state[m] === NavState.IDLE);
      expect(nav.delivered[n]).toBe(made);
      expect(r.energy[n]).toBeGreaterThan(0.1 * DRONE.battery);
    }
    unharmed(sim);
  });

  it.each([140, 300])('a drone with an empty battery %i m up comes down in time, and softly', (height) => {
    const sim = make(0);
    const { nav, rotor: r, body: b } = sim.c;
    const i = sim.missions.spawnAt(new Vec3(120, height, 90)) & 0xfffff;
    // The heaviest case: it still has its parcel.
    b.mass[i] += 1.5;
    r.energy[i] = 0.0999 * DRONE.battery;
    let hardest = 0;
    let ticks = 0;
    for (; nav.state[i] !== NavState.LOST && ticks < 9000; ticks++) {
      sim.step();
      expect(nav.state[i] === NavState.EMERGENCY || nav.state[i] === NavState.LOST).toBe(true);
      hardest = Math.max(hardest, b.impact[i]);
    }
    expect(r.energy[i]).toBeGreaterThan(0);
    expect(hardest).toBeLessThan(1.5);
    const p = at(sim, i);
    expect(sim.statics.raycast(p, new Vec3(0, -1, 0), 10, SOLID) && sim.statics.hit.t).toBeLessThan(0.3);
    expect(sim.events.totals[EventType.DRONE_STATIC]).toBe(0);
    run(sim, 400);
    expect(sim.drones.refresh().count).toBe(0);
  });
});

describe('Emergency landings', () => {
  it('beside a roof the hull reaches over its edge, and touches it softly', () => {
    const sim = make(0);
    const { rotor: r, nav, body: b } = sim.c;
    sim.wind.speed = 0;
    // A slab that ends 0.6 m beside the axis of the drone, high above everything else.
    const roof = 262 + 20;
    sim.addBuilding(block(20, 262, 0, 40, 20, BuildingStyle.HOUSE));
    const i = sim.missions.spawnAt(new Vec3(-0.6, roof + 28, 0)) & 0xfffff;
    r.energy[i] = 0.0999 * DRONE.battery;
    let first = 0;
    for (let k = 0; k < 2400 && first === 0; k++) {
      sim.step();
      first = b.impact[i];
    }
    expect(at(sim, i).y).toBeGreaterThan(roof);
    expect(first).toBeGreaterThan(0);
    expect(first).toBeLessThan(1.3);
    expect(sim.avoidance.mode[i]).toBe(Avoid.SINK);
    // Wherever it goes from there, it does not fall.
    until(sim, () => nav.state[i] === NavState.LOST, 6000);
    expect(sim.events.totals[EventType.DRONE_STATIC]).toBe(0);
  });
});

describe('Waypoints', () => {
  it('take a drone out of whatever it is doing, without going down first, and it carries on afterwards', () => {
    const sim = make(12);
    const { nav, control: c } = sim.c;
    const used: number[] = [];
    const moments: [string, (i: number) => boolean][] = [
      ['on the way up', (i) => nav.state[i] === NavState.CLIMB && nav.outbound[i] === 1 && at(sim, i).y > 45],
      ['cruising', (i) => nav.state[i] === NavState.CRUISE && nav.outbound[i] === 1],
      ['coming down to a customer', (i) => nav.state[i] === NavState.DESCEND && nav.outbound[i] === 1 && at(sim, i).y > 45],
      ['delivering', (i) => nav.state[i] === NavState.DELIVER],
      ['on the way up from a customer', (i) => nav.state[i] === NavState.CLIMB && nav.outbound[i] === 0 && at(sim, i).y > 45],
      ['coming down at home', (i) => nav.state[i] === NavState.DESCEND && nav.outbound[i] === 0 && at(sim, i).y > 45],
      ['landing', (i) => nav.state[i] === NavState.LAND && c.mode[i] === ControlMode.FLY],
      ['settling on its pad', (i) => nav.state[i] === NavState.LAND && c.mode[i] === ControlMode.SETTLE],
      ['charging', (i) => nav.state[i] === NavState.IDLE && nav.delivered[i] > 0],
    ];
    for (const [what, moment] of moments) {
      const i = until(sim, (n) => !used.includes(n) && moment(n), 9000);
      used.push(i);
      const from = at(sim, i);
      expect(sim.missions.setWaypoint(i, new Vec3(-from.x, 140, -from.z), sim.tick), what).toBe(true);
      const goal = new Vec3(nav.gx[i], nav.gy[i], nav.gz[i]);
      let ticks = 0;
      for (; ticks < 3600 && at(sim, i).distanceTo(goal) > 1.5; ticks++) {
        sim.step();
        expect(at(sim, i).y, what).toBeGreaterThan(from.y - 2);
      }
      expect(ticks, what).toBeLessThan(3600);
    }
    const made = used.map((i) => nav.delivered[i]);
    for (const i of used) sim.missions.resume(i, sim.tick);
    run(sim, 11000);
    used.forEach((i, k) => expect(nav.delivered[i], moments[k][0]).toBeGreaterThan(made[k]));
    unharmed(sim);
  });

  it('are refused by a drone that is lost, and nobody brings it back', () => {
    const sim = make(0);
    const { nav, rotor: r, control: c } = sim.c;
    const i = sim.missions.spawnAt(new Vec3(0, HIGH, 0)) & 0xfffff;
    expect(sim.missions.setWaypoint(i, new Vec3(50, HIGH, 0), sim.tick)).toBe(true);
    r.e0[i] = r.e1[i] = 0;
    until(sim, () => nav.state[i] === NavState.LOST, 600);
    expect(sim.missions.setWaypoint(i, new Vec3(0, HIGH, 0), sim.tick)).toBe(false);
    sim.missions.resume(i, sim.tick);
    run(sim, 5);
    expect([nav.state[i], c.mode[i]]).toEqual([NavState.LOST, ControlMode.OFF]);
  });
});

describe('Losses', () => {
  it('a drone that tumbles is given up in the air, one that crashes at once', () => {
    const sim = make(0);
    const { nav, rotor: r, body: b, control: c } = sim.c;
    const tumbling = sim.missions.spawnAt(new Vec3(0, HIGH, 0)) & 0xfffff;
    r.e0[tumbling] = 0;
    until(sim, () => nav.state[tumbling] === NavState.LOST, 600);
    expect(at(sim, tumbling).y).toBeGreaterThan(200);
    expect(c.mode[tumbling]).toBe(0);

    sim.addBuilding(block(80, 262, 80, 20, 50));
    const fast = sim.missions.spawnAt(new Vec3(67, HIGH, 80)) & 0xfffff;
    b.vx[fast] = 13;
    until(sim, () => b.impact[fast] > 0, 60);
    run(sim, 1);
    expect(nav.state[fast]).toBe(NavState.LOST);
    expect(sim.missions.lost).toBe(2);
    expect(sim.events.totals[EventType.DRONE_LOST]).toBe(2);
  });

  it('a drone that a new wall comes within a hand of is lost, one that has room to breathe is not', () => {
    const sim = make(0);
    const { nav } = sim.c;
    const [near, clear] = [0, 60].map((x) => sim.missions.spawnAt(new Vec3(x, HIGH, 0)) & 0xfffff);
    run(sim, 1);
    // The faces of a slab stand exactly on its footprint.
    sim.addBuilding(block(at(sim, near).x + 10.03, 262, 0, 20, 50));
    sim.addBuilding(block(at(sim, clear).x + 11.6, 262, 0, 20, 50));
    run(sim, 1);
    expect(nav.state[near]).toBe(NavState.LOST);
    expect(nav.state[clear]).not.toBe(NavState.LOST);
    run(sim, 300);
    expect(sim.missions.lost).toBe(1);
  });

  it('nobody appears where another drone is', () => {
    const sim = make(0);
    expect(sim.missions.spawnAt(new Vec3(0, HIGH, 0))).toBeGreaterThanOrEqual(0);
    expect(sim.missions.spawnAt(new Vec3(2, HIGH + 1, 2))).toBe(-1);
    expect(sim.missions.spawnAt(new Vec3(4, HIGH + 1, 2))).toBeGreaterThanOrEqual(0);
    expect(sim.drones.refresh().count).toBe(2);
  });
});

describe('Edits on the way', () => {
  it('a roof or a zone that appears above a climbing drone is flown around', () => {
    for (const kind of ['roof', 'zone'] as const) {
      const sim = make(12);
      const { nav, control: c, transform: t } = sim.c;
      const i = until(sim, (n) => outbound(sim, NavState.CLIMB, 4)(n) && c.ty[n] - t.py[n] > 32);
      const p = at(sim, i);
      const made = nav.delivered[i];
      const e = kind === 'roof' ? sim.addBuilding(block(p.x, p.y + 14, p.z, 24, 8)) : sim.addZone({ x: p.x, y: p.y + 14, z: p.z, yaw: 0, w: 24, h: 8, d: 24 });
      let inside = 0;
      run(sim, 1);
      expect(nav.state[i]).toBe(NavState.CRUISE);
      run(sim, 600, () => {
        for (const id of sim.statics.boxesOf(e & 0xfffff)) if (sim.statics.distanceTo(id, at(sim, i)).t < 1.2) inside++;
      });
      expect(inside).toBe(0);
      until(sim, (n) => n === i && nav.delivered[n] > made);
      unharmed(sim);
    }
  });

  it('a customer whose building goes is replaced at once, one whose roof goes up is served up there', () => {
    const sim = make(12);
    const { nav, building: b } = sim.c;
    const i = until(sim, outbound(sim, NavState.CRUISE, 8));
    const old = nav.drop[i];
    sim.remove(sim.world.entityAt(customer(sim, i)));
    sim.step();
    expect(nav.drop[i]).not.toBe(old);
    expect(nav.drop[i]).toBeGreaterThanOrEqual(0);

    const { pads } = sim.missions;
    const k = until(sim, (n) => outbound(sim, NavState.CRUISE, 8)(n) && Math.hypot(nav.gx[n] - at(sim, n).x, nav.gz[n] - at(sim, n).z) > 90);
    const roof = customer(sim, k);
    const drop = nav.drop[k];
    b.h[roof] += nav.gy[k] - pads.y[pads.find(drop)] + 30;
    sim.sync(roof);
    sim.step();
    expect(nav.drop[k]).toBe(drop);
    expect(nav.gy[k]).toBeGreaterThanOrEqual(pads.y[pads.find(drop)] + APPROACH_HEIGHT);
    const made = nav.delivered[k];
    until(sim, (n) => n === k && nav.state[n] === NavState.DELIVER);
    expect(nav.drop[k]).toBe(drop);
    expect(at(sim, k).y).toBeGreaterThan(pads.y[pads.find(drop)]);
    until(sim, (n) => n === k && nav.delivered[n] > made);
    unharmed(sim);
  });

  it('a customer nobody can reach any more is dropped for another one', () => {
    const sim = make(12);
    const { nav } = sim.c;
    const i = until(sim, (n) => outbound(sim, NavState.CRUISE, 8)(n) && Math.hypot(nav.gx[n] - at(sim, n).x, nav.gz[n] - at(sim, n).z) > 90);
    const old = nav.drop[i];
    // A shaft of zones up to the ceiling, wide enough to keep the pad itself usable.
    const [x, z] = [nav.gx[i], nav.gz[i]];
    for (const [a, b] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
      sim.addZone({ x: x + 20 * a, y: 0, z: z + 20 * b, yaw: 0, w: a === 0 ? 48 : 6, h: 340, d: a === 0 ? 6 : 48 });
    }
    const { pads } = sim.missions;
    expect(pads.findUsable(old)).toBeGreaterThanOrEqual(0);
    const made = nav.delivered[i];
    until(sim, (n) => n === i && nav.drop[n] !== old && nav.plan[n] === PlanState.READY, 400);
    until(sim, (n) => n === i && nav.delivered[n] > made);
    unharmed(sim);
  });
});

describe('Flight plans', () => {
  it('are made in the order they were asked for, a bounded amount of work per tick', () => {
    const sim = make(0, 14);
    const { nav } = sim.c;
    const { planner } = sim.missions;
    const spent: number[] = [];
    const plan = planner.plan.bind(planner);
    planner.plan = (from, to) => {
      const result = plan(from, to);
      spent.push(planner.expansions + 200);
      return result;
    };
    const drones = Array.from({ length: 48 }, (_, k) => sim.missions.spawnAt(new Vec3(-300 + 12 * k, 300, k % 2 === 0 ? -300 : 300)) & 0xfffff);
    run(sim, 70);
    const goal = (k: number): Vec3 => new Vec3(300 - 12 * k, 60 + k, k % 2 === 0 ? 300 : -300);
    const waiting = (): number[] => drones.filter((i) => nav.plan[i] === PlanState.QUEUED);
    // One half now, and before those are through the other half, whose indices are lower.
    for (let k = 24; k < 48; k++) sim.missions.setWaypoint(drones[k], goal(k), sim.tick);
    let ticks = 0;
    for (; ticks < 100 && (ticks < 2 || waiting().length > 0); ticks++) {
      const queue = waiting();
      spent.length = 0;
      sim.step();
      expect(spent.reduce((s, n) => s + n, 0) - spent[spent.length - 1]).toBeLessThan(6000);
      const left = waiting();
      const done = queue.filter((i) => !left.includes(i));
      if (left.length > 0) expect(Math.max(...done.map((i) => nav.asked[i]))).toBeLessThanOrEqual(Math.min(...left.map((i) => nav.asked[i])));
      if (ticks === 0) {
        expect(left.length).toBeGreaterThan(0);
        for (let k = 0; k < 24; k++) sim.missions.setWaypoint(drones[k], goal(k), sim.tick);
      }
    }
    expect(ticks).toBeGreaterThan(3);
    expect(ticks).toBeLessThan(40);
    expect(drones.every((i) => nav.plan[i] === PlanState.READY)).toBe(true);
  });

  it('are made anew when a drone has been blown off its path', () => {
    const sim = make(12);
    const { nav, transform: t } = sim.c;
    const i = until(sim, outbound(sim, NavState.CRUISE, 12));
    const asked = nav.asked[i];
    // As far up as nobody else is.
    t.py[i] += 6;
    run(sim, 2);
    expect(nav.asked[i]).toBe(asked);
    t.py[i] += 6;
    run(sim, 1);
    expect(nav.asked[i]).toBe(sim.tick - 1);
    expect(nav.plan[i]).toBe(PlanState.READY);
    expect(sim.c.path.get(i)![1]).toBeCloseTo(t.py[i], 0);
  });

  it('lead out of a new zone, and only on that leg the zone does not count', () => {
    const sim = make(12);
    const { nav } = sim.c;
    const i = until(sim, outbound(sim, NavState.CRUISE, 12));
    const p = at(sim, i);
    sim.addZone({ x: p.x, y: p.y - 20, z: p.z, yaw: 0, w: 30, h: 40, d: 30 });
    run(sim, 2);
    expect([nav.leg[i], sim.avoidance.mode[i]]).toEqual([0, Avoid.ESCAPE]);
    until(sim, () => nav.leg[i] > 0, 600);
    run(sim, 2);
    expect(sim.avoidance.mode[i]).toBe(Avoid.FULL);
    unharmed(sim);
  });

  it('are made anew when a drone gets stuck', () => {
    const sim = make(0);
    const { nav } = sim.c;
    const i = sim.missions.spawnAt(new Vec3(-60, HIGH, 0)) & 0xfffff;
    // A wall that the voxels do not know about.
    sim.statics.addBox(0, HIGH, 0, 2, 25, 40, 0, SOLID, 999999);
    run(sim, 20);
    sim.missions.setWaypoint(i, new Vec3(60, HIGH, 0), sim.tick);
    run(sim, 60);
    const asked = nav.asked[i];
    let stood = 0;
    for (let k = 0; k < 1500 && nav.asked[i] === asked; k++) {
      sim.step();
      if (speed(sim, i) < 0.7) stood++;
    }
    expect(nav.asked[i]).not.toBe(asked);
    expect(stood).toBeGreaterThan(200);
    expect(stood).toBeLessThan(330);
    expect(at(sim, i).x).toBeLessThan(-3);
    unharmed(sim);
  });
});

describe('Reservations and the fleet', () => {
  it('a drone whose home goes while it delivers finds another one, and does not keep the customer', () => {
    const sim = make(6);
    const { nav } = sim.c;
    const i = until(sim, (n) => nav.state[n] === NavState.DELIVER);
    const old = nav.home[i];
    sim.remove(sim.world.entityAt(sim.statics.owner[old]));
    until(sim, () => nav.delivered[i] === 1, 600);
    expect(nav.drop[i]).toBe(-1);
    expect(nav.home[i]).not.toBe(old);
    expect(nav.home[i]).toBeGreaterThanOrEqual(0);
    until(sim, () => nav.state[i] === NavState.IDLE);
    unharmed(sim);
  });

  it('a drone that has to come down where it is gives up its customer and its user at once', () => {
    const sim = make(6);
    const { nav, rotor: r } = sim.c;
    const i = until(sim, (k) => nav.state[k] === NavState.CRUISE && nav.outbound[k] === 1);
    expect(nav.drop[i]).toBeGreaterThanOrEqual(0);
    sim.missions.setWaypoint(i, new Vec3(0, 150, 0), sim.tick);
    expect([nav.manual[i], nav.drop[i] >= 0]).toEqual([1, true]);
    r.energy[i] = 0.0999 * DRONE.battery;
    sim.step();
    expect([nav.state[i], nav.manual[i], nav.outbound[i], nav.drop[i]]).toEqual([NavState.EMERGENCY, 0, 0, -1]);
  });

  it('a customer can be served again as soon as the drone has left the column above it', () => {
    const sim = make(12);
    const { nav } = sim.c;
    const i = until(sim, (n) => nav.delivered[n] === 1);
    const drop = nav.drop[i];
    expect(drop).toBeGreaterThanOrEqual(0);
    expect(nav.state[i]).toBe(NavState.CLIMB);
    until(sim, (n) => n === i && nav.state[n] === NavState.CRUISE);
    expect(nav.drop[i]).toBe(-1);
  });

  it('the largest fleet is the number of usable home pads, also after one has been built over', () => {
    const sim = make(1000);
    const { missions } = sim;
    expect(missions.homes).toBeGreaterThan(20);
    expect(sim.drones.refresh().count).toBe(missions.homes);
    const { pads } = missions;
    const k = list(sim.drones).map((i) => pads.find(sim.c.nav.home[i]))[0];
    const before = missions.homes;
    sim.addZone({ x: pads.x[k], y: pads.y[k] + 5, z: pads.z[k], yaw: 0, w: 4, h: 20, d: 4 });
    sim.step();
    expect(missions.homes).toBeLessThan(before);
  });

  it('a smaller fleet leaves drones in the hands of the user alone until they are released', () => {
    const sim = make(12);
    const { nav } = sim.c;
    const flying = (n: number): boolean => nav.state[n] === NavState.CRUISE;
    const all = list(sim.drones);
    until(sim, () => all.filter(flying).length >= 5);
    const mine = all.filter(flying).slice(-3);
    mine.forEach((i, k) => expect(sim.missions.setWaypoint(i, new Vec3(40 * k, 250, 0), sim.tick)).toBe(true));
    // One of them was already on its way out.
    nav.retire[mine[0]] = 1;
    sim.missions.setWaypoint(mine[0], new Vec3(0, 250, 0), sim.tick);
    expect(nav.retire[mine[0]]).toBe(0);
    sim.missions.fleetTarget = 1;
    run(sim, 9000);
    expect(list(sim.drones)).toEqual(mine);
    mine.forEach((i, k) => expect(at(sim, i).distanceTo(new Vec3(40 * k, 250, 0))).toBeLessThan(1.5));
    for (const i of mine) sim.missions.resume(i, sim.tick);
    run(sim, 9000);
    expect(sim.drones.refresh().count).toBe(1);
    unharmed(sim);
  });
});
