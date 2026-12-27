import { describe, expect, it } from 'vitest';
import { NavState, PlanState } from '../../src/engine/ai/missionManager';
import { NULL_ENTITY } from '../../src/engine/core/ecs/world';
import { EventType } from '../../src/engine/core/events';
import { AABB, Rng, Vec3 } from '../../src/engine/core/math';
import { ControlMode } from '../../src/engine/physics/droneController';
import { DRONE } from '../../src/engine/physics/droneSpec';
import { NO_FLY, SOLID } from '../../src/engine/physics/staticWorld';
import type { SceneData } from '../../src/engine/simulation';
import { Simulation } from '../../src/engine/simulation';
import * as helpers from '../helpers/sim';

const { list, at, expectSane } = helpers;
const run = (sim: Simulation, ticks: number): Simulation => helpers.run(sim, ticks, () => expectSane(sim));

describe('Random edits while everything moves', () => {
  it.each([1, 2, 3, 4])('seed %i: flights stay clear, losses have a reason, and nothing derived goes stale', (seed) => {
    const sim = new Simulation({ city: { seed, blocksX: 10, blocksZ: 10 }, drones: 26, vehicles: 110 });
    const rng = new Rng(seed * 77 + 5);
    const { building: b, zone: z, nav, transform: t, path } = sim.c;
    const mine: number[] = [];
    const edits: { tick: number; box: AABB }[] = [];
    const lost: { tick: number; p: Vec3 }[] = [];
    const wrecks = new Set<number>();
    const box = new AABB();
    const note = (owner: number): void => {
      const all = new AABB().makeEmpty();
      for (const id of sim.statics.boxesOf(owner)) all.union(sim.statics.boundsOf(id, box));
      edits.push({ tick: sim.tick, box: all });
    };
    const change = (i: number, edit: () => void): void => {
      note(i);
      edit();
      sim.sync(i);
      note(i);
    };
    let checked = 0;

    for (let k = 0; k < 2400; k++) {
      const edited = k % 45 === 44;
      if (edited) {
        const i = rng.pick(list(sim.drones));
        const kind = rng.int(0, 5);
        const p = path.get(i);
        if (kind === 0 && p !== undefined) {
          // Somewhere on the leg that a drone is flying right now.
          const o = 3 * Math.min(nav.leg[i], p.length / 3 - 2);
          const u = rng.range(0.2, 1);
          mine.push(sim.addBuilding({
            x: t.px[i] + u * (p[o + 3] - t.px[i]), y: 0, z: t.pz[i] + u * (p[o + 5] - t.pz[i]), yaw: rng.range(-3, 3),
            w: rng.range(10, 40), h: rng.range(60, 200), d: rng.range(10, 40), style: rng.int(0, 6), seed: rng.int(0, 1e9), district: 0,
          }) & 0xfffff);
          note(mine[mine.length - 1]);
        } else if (kind === 1) {
          mine.push(sim.addZone({
            x: t.px[i] + rng.range(-40, 40), y: rng.range(0, 60), z: t.pz[i] + rng.range(-40, 40), yaw: rng.range(-3, 3),
            w: rng.range(10, 120), h: rng.range(10, 200), d: rng.range(10, 120),
          }) & 0xfffff);
        } else if (kind === 2 && mine.length > 0) {
          const m = rng.pick(mine);
          const s = b.present[m] === 1 ? b : z;
          change(m, () => {
            s.x[m] += rng.range(-30, 30);
            s.z[m] += rng.range(-30, 30);
            s.yaw[m] += rng.range(-1, 1);
          });
        } else if (kind === 3 && mine.length > 0) {
          const [m] = mine.splice(rng.int(0, mine.length - 1), 1);
          sim.remove(sim.world.entityAt(m));
        } else if (kind >= 4) {
          // A building of the city, every other time the station of a drone.
          const m = nav.home[i] >= 0 && rng.chance(0.5) ? sim.statics.owner[nav.home[i]] : rng.pick(list(sim.buildings));
          const what = rng.int(0, 3);
          if (what === 0) sim.remove(sim.world.entityAt(m));
          else change(m, () => {
            if (what === 1) b.x[m] += rng.range(-20, 20);
            else if (what === 2) b.yaw[m] += rng.range(-1.5, 1.5);
            else b.h[m] = Math.max(3, b.h[m] * rng.range(0.4, 2));
          });
        }
      }
      sim.step();
      expectSane(sim);
      for (const i of list(sim.drones)) {
        if (nav.state[i] !== NavState.LOST || wrecks.has(sim.world.entityAt(i))) continue;
        wrecks.add(sim.world.entityAt(i));
        lost.push({ tick: sim.tick, p: at(sim, i) });
      }
      if (!edited) continue;

      // One tick after an edit nobody follows a path that leads through anything.
      for (const i of list(sim.drones)) {
        const p = path.get(i);
        if (p === undefined || nav.plan[i] !== PlanState.READY || nav.state[i] !== NavState.CRUISE) continue;
        const here = at(sim, i);
        const caught = !sim.tree.isFree(here);
        for (let leg = nav.leg[i]; 3 * leg + 5 < p.length; leg++) {
          const o = 3 * leg;
          if (leg === nav.leg[i] && caught) continue;
          const from = leg === nav.leg[i] ? here : new Vec3(p[o], p[o + 1], p[o + 2]);
          expect(sim.statics.corridorBlocked(from, new Vec3(p[o + 3], p[o + 4], p[o + 5]), leg === nav.leg[i] ? 0.5 : 2.4, SOLID | NO_FLY)).toBe(false);
          checked++;
        }
      }
    }
    expect(checked).toBeGreaterThan(200);

    // Only a building that comes down on a drone, or right in front of it, may bring it down.
    for (const { tick, p } of lost) {
      const near = edits.some((e) => tick - e.tick < 240 && e.box.clone().inflate(12).containsPoint(p));
      if (!near) throw new Error(`Drone lost at tick ${tick} at ${p.x.toFixed(1)}, ${p.y.toFixed(1)}, ${p.z.toFixed(1)} for no reason`);
    }
    // Most of the 53 edits hit the neighbourhood of a drone, and one at 14 m/s needs 15–20 m to stop.
    expect(lost.length).toBeLessThan(12);
    expect(sim.missions.lost).toBe(lost.length);
    for (const type of [EventType.DRONE_DRONE, EventType.DRONE_VEHICLE, EventType.VEHICLE_VEHICLE]) expect(sim.events.totals[type]).toBe(0);

    // A stale collider, voxel, pad or road closure would make the original and its copy part ways.
    const copy = new Simulation({}, JSON.parse(JSON.stringify(sim.serialize())) as SceneData);
    for (let k = 0; k < 400; k++) {
      sim.step();
      copy.step();
    }
    expect(copy.hash()).toBe(sim.hash());
    for (let k = 0; k < 2000; k++) sim.step();
    expect(sim.missions.delivered).toBeGreaterThan(10);
  });
});

describe('Random commands', () => {
  it.each([1, 2, 3, 4])('seed %i: waypoints and releases at any moment, drones and vehicles that come and go, and turning wind harm nobody', (seed) => {
    const sim = new Simulation({ city: { seed: seed + 40, blocksX: 8, blocksZ: 8 }, drones: 24, vehicles: 70 });
    const rng = new Rng(seed * 91 + 3);
    const { nav, rotor: r, control: c } = sim.c;
    const reserved = new Set<number>();
    const check = (): void => {
      expectSane(sim);
      reserved.clear();
      for (const i of list(sim.drones)) {
        // Every pad belongs to one drone, be it as its home or as its destination.
        for (const pad of nav.drop[i] >= 0 ? [nav.home[i], nav.drop[i]] : [nav.home[i]]) {
          if (pad >= 0 && reserved.has(pad)) throw new Error(`tick ${sim.tick}: pad ${pad} is reserved twice`);
          reserved.add(pad);
        }
        const grounded = nav.state[i] === NavState.IDLE || nav.state[i] === NavState.LAND || nav.state[i] === NavState.LOST;
        if (!grounded && c.mode[i] !== ControlMode.FLY) throw new Error(`tick ${sim.tick}: drone ${i} is in the air with its motors off`);
      }
    };
    run(sim, 600);
    let given = 0;
    let appeared = 0;
    helpers.run(sim, 7200, () => {
      check();
      if (sim.tick % 15 !== 0) return;
      const i = rng.pick(list(sim.drones));
      const kind = rng.int(0, 13);
      if (kind === 10) sim.remove(sim.world.entityAt(i));
      else if (kind === 11) {
        const e = sim.missions.spawnAt(new Vec3(rng.range(-300, 300), rng.range(-10, 330), rng.range(-300, 300)));
        if (e >= 0) appeared++;
      } else if (kind === 12) sim.remove(sim.world.entityAt(rng.pick(list(sim.traffic.vehicles))));
      else if (kind === 13) {
        const { lane, s } = sim.graph.nearestLane(rng.range(-300, 300), rng.range(-300, 300));
        if (sim.traffic.spawn(rng.int(0, 4), lane, s, 10, sim.tick) !== NULL_ENTITY) appeared++;
      } else if (kind < 5) {
        // Anywhere: inside buildings, above the ceiling and outside the city as well.
        if (sim.missions.setWaypoint(i, new Vec3(rng.range(-450, 450), rng.range(-20, 400), rng.range(-450, 450)), sim.tick)) given++;
      } else if (kind < 8) sim.missions.resume(i, sim.tick);
      else if (kind === 8) {
        sim.missions.fleetTarget = rng.int(12, 30);
        sim.vehicleTarget = rng.int(30, 90);
      } else sim.wind.heading = rng.range(-3, 3);
    });
    expect(given).toBeGreaterThan(100);
    expect(appeared).toBeGreaterThan(20);
    const manual = list(sim.drones).filter((i) => nav.manual[i] === 1);
    expect(manual.length).toBeGreaterThan(3);
    helpers.run(sim, 4500, check);
    // All those that are still in the hands of the user have arrived, and hold their place.
    for (const i of manual) if (nav.manual[i] === 1) expect(at(sim, i).distanceTo(new Vec3(nav.gx[i], nav.gy[i], nav.gz[i]))).toBeLessThan(3);

    sim.missions.fleetTarget = 24;
    for (const i of list(sim.drones)) sim.missions.resume(i, sim.tick);
    helpers.run(sim, 600, check);
    const fleet = list(sim.drones).filter((i) => nav.retire[i] === 0);
    const made = fleet.map((i) => nav.delivered[i]);
    // Long enough for the emptiest battery: the way home, a full charge, and a delivery.
    helpers.run(sim, 13000, check);
    fleet.forEach((i, k) => {
      if (nav.delivered[i] <= made[k]) throw new Error(`Drone ${i} has not delivered anything since: state ${nav.state[i]}, charge ${r.energy[i] / DRONE.battery}`);
    });
    expect(sim.drones.refresh().count).toBe(24);
    expect(sim.missions.lost).toBe(0);
    for (const type of [EventType.DRONE_STATIC, EventType.DRONE_DRONE, EventType.DRONE_VEHICLE, EventType.VEHICLE_VEHICLE]) expect(sim.events.totals[type]).toBe(0);
  });
});
