import { describe, expect, it } from 'vitest';
import { NavState, PlanState } from '../../src/engine/ai/missionManager';
import { CLIMB_SPEED, CRUISE_SPEED, DESCENT_SPEED } from '../../src/engine/ai/pathFollower';
import { Avoid } from '../../src/engine/ai/swarmAvoidance';
import { EventType } from '../../src/engine/core/events';
import { Vec3 } from '../../src/engine/core/math';
import { DRONE } from '../../src/engine/physics/droneSpec';
import { Simulation } from '../../src/engine/simulation';
import { BuildingStyle } from '../../src/engine/procedural/building';
import { at } from '../helpers/sim';

/** Above all roofs of the small city, so that only the drones matter. */
const HIGH = 290;
const sky = (): Simulation => new Simulation({ city: { seed: 7, blocksX: 6, blocksZ: 6 }, drones: 0, vehicles: 0 });

function pilots(sim: Simulation, from: readonly Vec3[], to: readonly Vec3[]): number[] {
  const ids = from.map((p) => sim.missions.spawnAt(p) & 0xfffff);
  for (let k = 0; k < 50; k++) sim.step();
  ids.forEach((i, k) => expect(sim.missions.setWaypoint(i, to[k], sim.tick)).toBe(true));
  return ids;
}

/** Flies until everybody is within 2.5 m of its goal. Returns the smallest distance between two drones on the way. */
function fly(sim: Simulation, ids: readonly number[], goals: readonly Vec3[], limit: number): { closest: number; ticks: number } {
  let closest = Infinity;
  let ticks = 0;
  while (ticks < limit && !ids.every((i, k) => at(sim, i).distanceTo(goals[k]) < 2.5)) {
    sim.step();
    ticks++;
    closest = Math.min(closest, sim.telemetry.closest);
  }
  return { closest, ticks };
}

const harmless = (sim: Simulation): void => {
  for (const type of [EventType.DRONE_DRONE, EventType.DRONE_STATIC, EventType.NEAR_MISS, EventType.DRONE_LOST]) expect(sim.events.totals[type]).toBe(0);
};

/** Flies drones by hand: every one gets the velocity it wishes for, as far as avoidance and controller allow. */
function steer(sim: Simulation, ids: readonly number[], ticks: number, wish: (k: number) => Vec3, each: () => void, mode: (k: number) => number = () => Avoid.FULL): void {
  const { control: c } = sim.c;
  for (let n = 0; n < ticks; n++) {
    sim.physics.updateHash();
    ids.forEach((i, k) => {
      const v = wish(k);
      c.rvx[i] = v.x;
      c.rvy[i] = v.y;
      c.rvz[i] = v.z;
      sim.avoidance.mode[i] = mode(k);
    });
    sim.avoidance.run(sim.tick);
    for (const i of ids) sim.controller.outer(i);
    sim.physics.step(sim.tick);
    each();
  }
}

function calm(sim: Simulation): Simulation {
  sim.wind.speed = sim.wind.turbulence = 0;
  return sim;
}

describe('Collision avoidance', () => {
  it('stops a drone that wants to fly into a wall, lets it slide along, and limits climb and descent', () => {
    const sim = sky();
    sim.addZone({ x: 25, y: 262, z: 100, yaw: 0, w: 10, h: 58, d: 400 });
    const i = sim.missions.spawnAt(new Vec3(-60, HIGH, 0)) & 0xfffff;
    const { transform: t, body: b, control: c } = sim.c;
    let nearest = -Infinity;
    const watch = (): void => void (nearest = Math.max(nearest, t.px[i]));
    steer(sim, [i], 900, () => new Vec3(14, 0, 0), watch);
    // Wall at x = 20, and nothing of the hull is further than 1.21 m from its centre.
    expect(t.px[i]).toBeGreaterThan(17.5);
    expect(Math.abs(b.vx[i])).toBeLessThan(0.3);
    const z = t.pz[i];
    steer(sim, [i], 600, () => new Vec3(9, 0, 9), watch);
    expect(t.pz[i] - z).toBeGreaterThan(70);
    expect(nearest).toBeLessThan(18.7);
    let up = 0;
    let down = 0;
    steer(sim, [i], 60, () => new Vec3(-5, 13, 0), () => void (up = Math.max(up, c.rvy[i])));
    steer(sim, [i], 60, () => new Vec3(-5, -13, 0), () => void (down = Math.min(down, c.rvy[i])));
    expect(up).toBeCloseTo(7, 6);
    expect(down).toBeCloseTo(-6, 6);
    harmless(sim);
  });

  it('on the way out of a zone the zone is no wall, but a building still is', () => {
    const sim = calm(sky());
    sim.addZone({ x: 0, y: 262, z: 0, yaw: 0, w: 10, h: 58, d: 60 });
    sim.addBuilding({ x: 45, y: 262, z: 0, yaw: 0, w: 10, h: 50, d: 60, style: BuildingStyle.SLAB, seed: 1, district: 0 });
    const i = sim.missions.spawnAt(new Vec3(-30, HIGH, 0)) & 0xfffff;
    steer(sim, [i], 900, () => new Vec3(12, 0, 0), () => undefined, () => Avoid.ESCAPE);
    expect(at(sim, i).x).toBeGreaterThan(37.5);
    expect(at(sim, i).x).toBeLessThan(38.8);
    harmless(sim);
  });

  it('a drone in an emergency gives way to walls, but not to drones or zones', () => {
    const sim = calm(sky());
    sim.addZone({ x: 0, y: 262, z: 0, yaw: 0, w: 10, h: 58, d: 60 });
    sim.addBuilding({ x: 45, y: 262, z: 0, yaw: 0, w: 10, h: 50, d: 60, style: BuildingStyle.SLAB, seed: 1, district: 0 });
    const [i, other] = [new Vec3(-60, HIGH, 0), new Vec3(-20, HIGH, 0)].map((p) => sim.missions.spawnAt(p) & 0xfffff);
    let aside = 0;
    let closest = Infinity;
    steer(sim, [i, other], 1100, (k) => new Vec3(k === 0 ? 8 : 0, 0, 0), () => {
      aside = Math.max(aside, Math.abs(at(sim, i).z), Math.abs(at(sim, i).y - HIGH));
      closest = Math.min(closest, at(sim, i).distanceTo(at(sim, other)));
    }, (k) => (k === 0 ? Avoid.SINK : Avoid.FULL));
    expect(aside).toBeLessThan(0.3);
    expect(closest).toBeGreaterThan(4.8);
    expect(at(sim, i).x).toBeGreaterThan(37.5);
    expect(at(sim, i).x).toBeLessThan(38.8);
    harmless(sim);
  });

  it('keeps the full separation from a drone that does not react', () => {
    for (const [p, v] of [[new Vec3(0, HIGH, -80), new Vec3(0, 0, 12)], [new Vec3(80, HIGH, 0.5), new Vec3(-12, 0, 0)], [new Vec3(0, HIGH + 25, 0), new Vec3(0, -4, 0)]]) {
      const sim = calm(sky());
      const ids = [new Vec3(-80, HIGH, 0), p].map((q) => sim.missions.spawnAt(q) & 0xfffff);
      let closest = Infinity;
      steer(sim, ids, 800, (k) => (k === 0 ? new Vec3(12, 0, 0) : v), () => {
        closest = Math.min(closest, at(sim, ids[0]).distanceTo(at(sim, ids[1])));
      }, (k) => (k === 0 ? Avoid.FULL : Avoid.NONE));
      expect(closest).toBeGreaterThan(5.15);
      expect(closest).toBeLessThan(6);
    }
  });

  it('two drones on exactly the same line pass each other, each on its right', () => {
    const sim = calm(sky());
    const [a, b] = [-70, 70].map((x) => sim.missions.spawnAt(new Vec3(x, HIGH, 0)) & 0xfffff);
    const { transform: t } = sim.c;
    let side = NaN;
    let closest = Infinity;
    steer(sim, [a, b], 900, (k) => new Vec3(k === 0 ? 13 : -13, 0, 0), () => {
      if (t.px[a] >= t.px[b] && Number.isNaN(side)) side = t.pz[a] - t.pz[b];
      closest = Math.min(closest, at(sim, a).distanceTo(at(sim, b)));
    });
    expect(t.px[a] - t.px[b]).toBeGreaterThan(100);
    expect(side).toBeGreaterThan(4);
    expect(closest).toBeGreaterThan(4.8);
    harmless(sim);
  });

  it('reports a near miss once, however long it lasts', () => {
    const sim = calm(sky());
    const [a, b] = [new Vec3(0, HIGH, 0), new Vec3(-30, HIGH, 3)].map((p) => sim.missions.spawnAt(p) & 0xfffff);
    const count = (): number => sim.events.totals[EventType.NEAR_MISS];
    steer(sim, [a, b], 720, (k) => new Vec3(k === 0 ? 0 : 5, 0, 0), () => undefined, () => Avoid.NONE);
    expect(at(sim, b).x).toBeGreaterThan(10);
    expect(count()).toBe(1);
    expect(sim.events.magnitude[0]).toBeLessThan(4);
    steer(sim, [a, b], 720, (k) => new Vec3(k === 0 ? 0 : -5, 0, 0), () => undefined, () => Avoid.NONE);
    expect(count()).toBe(2);
  });

  it.each([[2, 60, 4.8], [16, 80, 4.8], [30, 100, 4.2], [40, 110, 4]])('%i drones that all want to pass through the same point do so apart', (n, r, apart) => {
    const sim = sky();
    const around = (k: number, side: number): Vec3 => {
      const a = (2 * Math.PI * k) / n + 0.1;
      return new Vec3(side * r * Math.cos(a), HIGH, side * r * Math.sin(a));
    };
    const goals = Array.from({ length: n }, (_, k) => around(k, -1));
    const { closest, ticks } = fly(sim, pilots(sim, goals.map((_, k) => around(k, 1)), goals), goals, 2700);
    expect(ticks).toBeLessThan(2700);
    expect(closest).toBeGreaterThan(apart);
    harmless(sim);
  });

  it('two drones meet head-on between walls and pass without touching either', () => {
    const sim = sky();
    for (const side of [-1, 1]) sim.addZone({ x: side * 13, y: 262, z: 0, yaw: 0, w: 10, h: 58, d: 200 });
    const goals = [new Vec3(0, HIGH, 120), new Vec3(0, HIGH, -120)];
    const ids = pilots(sim, [new Vec3(0, HIGH, -120), new Vec3(0, HIGH, 120)], goals);
    let gap = Infinity;
    let closest = Infinity;
    for (let k = 0; k < 2400; k++) {
      sim.step();
      closest = Math.min(closest, sim.telemetry.closest);
      for (const i of ids) if (Math.abs(at(sim, i).z) < 100) gap = Math.min(gap, 8 - Math.abs(at(sim, i).x));
    }
    ids.forEach((i, k) => expect(at(sim, i).distanceTo(goals[k])).toBeLessThan(1.5));
    expect(closest).toBeGreaterThan(4.5);
    expect(gap).toBeGreaterThan(1.3);
    harmless(sim);
  });

  it('traffic gives way to a drone that comes down with an empty battery', () => {
    const sim = sky();
    const n = 10;
    const start = (k: number): Vec3 => new Vec3(k % 2 === 0 ? -90 - 12 * k : 90 + 12 * k, 250, (k - 4.5) * 1.5);
    const goals = Array.from({ length: n }, (_, k) => new Vec3(-start(k).x, 250, start(k).z));
    const ids = pilots(sim, goals.map((_, k) => start(k)), goals);
    const failing = sim.missions.spawnAt(new Vec3(0, 285, 0)) & 0xfffff;
    sim.c.rotor.energy[failing] = 0.049 * DRONE.battery;
    let crossed = false;
    let closest = Infinity;
    for (let k = 0; k < 3000; k++) {
      sim.step();
      const p = at(sim, failing);
      if (sim.c.nav.state[failing] === NavState.EMERGENCY && Math.abs(p.y - 250) < 1) crossed = true;
      if (sim.c.nav.state[failing] !== NavState.LOST) for (const i of ids) closest = Math.min(closest, at(sim, i).distanceTo(p));
    }
    expect(crossed).toBe(true);
    expect(closest).toBeGreaterThan(4);
    ids.forEach((i, k) => expect(at(sim, i).distanceTo(goals[k])).toBeLessThan(1.5));
    expect(sim.events.totals[EventType.DRONE_DRONE]).toBe(0);
  });
});

describe('Path following', () => {
  it('takes sharp corners without leaving the corridor, and climbs and descends no faster than allowed', () => {
    const sim = sky();
    const i = sim.missions.spawnAt(new Vec3(-60, 230, -60)) & 0xfffff;
    const { nav, path, body: b } = sim.c;
    // Right angles, a hairpin, steep legs up and down.
    const p = [-60, 230, -60, 60, 230, -60, 60, 230, 40, -20, 230, 40, 50, 230, 60, 56, 290, 60, 40, 290, 80, 34, 225, 86];
    for (let k = 0; k < 40; k++) sim.step();
    path.set(i, p);
    nav.state[i] = NavState.MANUAL;
    nav.manual[i] = 1;
    nav.plan[i] = PlanState.READY;
    nav.leg[i] = 0;
    [nav.gx[i], nav.gy[i], nav.gz[i]] = p.slice(-3);
    let off = 0;
    let up = 0;
    let down = 0;
    let quickest = 0;
    let ticks = 0;
    for (; ticks < 6000 && at(sim, i).distanceTo(new Vec3(34, 225, 86)) > 1; ticks++) {
      sim.step();
      expect(path.get(i)).toBe(p);
      off = Math.max(off, distanceToPath(p, at(sim, i)));
      up = Math.max(up, b.vy[i]);
      down = Math.max(down, -b.vy[i]);
      quickest = Math.max(quickest, Math.hypot(b.vx[i], b.vz[i]));
    }
    expect(ticks).toBeLessThan(3900);
    expect(nav.leg[i]).toBe(6);
    expect(off).toBeLessThan(2.5);
    expect(up).toBeLessThan(CLIMB_SPEED + 1);
    expect(down).toBeLessThan(DESCENT_SPEED + 1);
    expect(quickest).toBeGreaterThan(0.85 * CRUISE_SPEED);
    harmless(sim);
  });

  it('stays close to the path in the wind, keeps the speed limit and brakes for the end', () => {
    const sim = new Simulation({ city: { seed: 7, blocksX: 14, blocksZ: 14 }, drones: 8, vehicles: 0 });
    const { nav, path, body: b } = sim.c;
    const off: number[] = [];
    const speeds: number[] = [];
    let arrival = 0;
    const last = new Map<number, number>();
    for (let tick = 0; tick < 6000; tick++) {
      sim.step();
      for (const i of sim.drones.indices.subarray(0, sim.drones.count)) {
        const p = path.get(i);
        const v = Math.hypot(b.vx[i], b.vy[i], b.vz[i]);
        if (nav.state[i] === NavState.DESCEND && last.get(i) === NavState.CRUISE) arrival = Math.max(arrival, v);
        last.set(i, nav.state[i]);
        if (nav.state[i] !== NavState.CRUISE || nav.plan[i] !== PlanState.READY || p === undefined) continue;
        off.push(distanceToPath(p, at(sim, i)));
        speeds.push(v);
      }
    }
    off.sort((x, y) => x - y);
    speeds.sort((x, y) => x - y);
    // The voxels keep every path 4 m away from everything, and a hull reaches 1.2 m from its centre.
    expect(off[off.length - 1]).toBeLessThan(2.5);
    expect(off[off.length >> 1]).toBeLessThan(0.4);
    expect(speeds[speeds.length - 1]).toBeLessThan(CRUISE_SPEED + 2.5);
    expect(speeds[speeds.length >> 1]).toBeGreaterThan(0.8 * CRUISE_SPEED);
    expect(arrival).toBeLessThan(1.6);
    harmless(sim);
  });
});

function distanceToPath(p: readonly number[], q: Vec3): number {
  let best = Infinity;
  for (let k = 0; 3 * k + 5 < p.length; k++) {
    const a = new Vec3(p[3 * k], p[3 * k + 1], p[3 * k + 2]);
    const d = new Vec3(p[3 * k + 3], p[3 * k + 4], p[3 * k + 5]).sub(a);
    const u = Math.min(1, Math.max(0, q.clone().sub(a).dot(d) / Math.max(1e-12, d.lengthSq())));
    best = Math.min(best, q.distanceTo(a.addScaled(d, u)));
  }
  return best;
}
