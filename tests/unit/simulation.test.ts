import { describe, expect, it } from 'vitest';
import { NavState, PlanState } from '../../src/engine/ai/missionManager';
import { Octree } from '../../src/engine/ai/octree';
import { EventType } from '../../src/engine/core/events';
import { OBB, Quat, Rng, Vec3 } from '../../src/engine/core/math';
import { ControlMode } from '../../src/engine/physics/droneController';
import { GROUND, NO_FLY, SOLID } from '../../src/engine/physics/staticWorld';
import { obbOverlap } from '../../src/engine/physics/collision';
import { BuildingStyle } from '../../src/engine/procedural/building';
import { SegmentKind } from '../../src/engine/procedural/roadGraph';
import type { SceneData, SimulationOptions } from '../../src/engine/simulation';
import { Simulation } from '../../src/engine/simulation';
import { list, run } from '../helpers/sim';

const SMALL: SimulationOptions = { city: { seed: 21, blocksX: 8, blocksZ: 8 }, drones: 12, vehicles: 60 };

/** Through text, as a file would be. */
const reload = (sim: Simulation): Simulation => new Simulation({}, JSON.parse(JSON.stringify(sim.serialize())) as SceneData);

describe('Simulation', () => {
  it('is deterministic, and a saved scene goes on exactly like the original', () => {
    const a = run(new Simulation(SMALL), 700);
    const b = run(new Simulation(SMALL), 700);
    expect(b.hash()).toBe(a.hash());
    expect(run(new Simulation({ ...SMALL, city: { seed: 22, blocksX: 8, blocksZ: 8 } }), 700).hash()).not.toBe(a.hash());

    // An edited city, weather and a waypoint have to survive as well.
    a.addBuilding({ x: 20, y: 0, z: 30, yaw: 0.3, w: 30, h: 150, d: 24, style: BuildingStyle.TOWER, seed: 3, district: 1 });
    a.addZone({ x: -60, y: 10, z: 0, yaw: 0, w: 60, h: 100, d: 40 });
    a.remove(a.world.entityAt(list(a.buildings)[3]));
    a.wind.speed = 6.5;
    a.wind.turbulence = 0.31;
    a.environment.time = 21.25;
    a.environment.cycle = true;
    a.environment.rain = true;
    a.missions.setWaypoint(list(a.drones)[2], new Vec3(10, 90, -40), a.tick);
    // Unsaved between the edit and the tick that reacts to it, and in the middle of everything.
    for (const wait of [0, 1, 1700]) {
      run(a, wait);
      const c = reload(a);
      expect(c.hash()).toBe(a.hash());
      expect(JSON.stringify(c.serialize())).toBe(JSON.stringify(a.serialize()));
      run(a, 300);
      run(c, 300);
      expect(c.hash()).toBe(a.hash());
    }
    expect(a.missions.delivered).toBeGreaterThan(0);
  });

  it('forgets an edit that is undone before the next tick', () => {
    const a = run(new Simulation(SMALL), 500);
    const b = reload(a);
    const i = list(a.buildings)[5];
    const home = a.statics.owner[a.c.nav.home[list(a.drones)[0]]];
    const { building } = a.c;
    const e = a.addBuilding({ x: 0, y: 0, z: 0, yaw: 0, w: 40, h: 200, d: 40, style: BuildingStyle.SETBACK, seed: 1, district: 0 });
    for (const k of [i, home]) {
      const saved = [building.x[k], building.h[k]];
      building.x[k] += 13;
      building.h[k] *= 1.7;
      a.sync(k);
      [building.x[k], building.h[k]] = saved;
      a.sync(k);
    }
    const kept = a.world.snapshot(a.world.entityAt(i));
    a.remove(a.world.entityAt(i));
    a.world.restore(kept);
    a.sync(i);
    a.world.revertCreate(e);
    a.sync(e & 0xfffff);
    expect(a.hash()).toBe(b.hash());
    let checks = 0;
    const revalidate = a.missions.revalidate.bind(a.missions);
    a.missions.revalidate = (tick) => {
      checks++;
      revalidate(tick);
    };
    expect(run(a, 400).hash()).toBe(run(b, 400).hash());
    // Nobody had to look at an edit that is no longer there; at one that stays, everybody has to, once.
    expect(checks).toBe(0);
    building.h[i] += 9;
    a.sync(i);
    run(a, 5);
    expect(checks).toBe(1);
  });

  it('keeps colliders, voxels, pads and road closures equal to those of a city built from scratch', () => {
    const sim = run(new Simulation(SMALL), 60);
    const { building: b, zone: z } = sim.c;
    const rng = new Rng(8);
    const added: number[] = [];
    for (let k = 0; k < 60; k++) {
      const kind = rng.int(0, 4);
      if (kind === 0) {
        added.push(sim.addBuilding({ x: rng.range(-200, 200), y: 0, z: rng.range(-200, 200), yaw: rng.range(-3, 3), w: rng.range(6, 40), h: rng.range(4, 150), d: rng.range(6, 40), style: rng.int(0, 6), seed: k, district: 0 }) & 0xfffff);
      } else if (kind === 1) {
        added.push(sim.addZone({ x: rng.range(-200, 200), y: rng.range(0, 60), z: rng.range(-200, 200), yaw: rng.range(-3, 3), w: rng.range(5, 90), h: rng.range(5, 90), d: rng.range(5, 90) }) & 0xfffff);
      } else {
        const i = rng.chance(0.5) && added.length > 0 ? rng.pick(added) : rng.pick(list(sim.buildings));
        if (rng.chance(0.3)) sim.remove(sim.world.entityAt(i));
        else {
          const store = b.present[i] === 1 ? b : z;
          if (store.present[i] === 0) continue;
          store.x[i] += rng.range(-30, 30);
          store.yaw[i] += rng.range(-1, 1);
          store.h[i] *= rng.range(0.6, 1.5);
          sim.sync(i);
        }
      }
      if (k % 20 !== 19) continue;
      const fresh = reload(sim);
      const boxes = (s: Simulation): number[][] => {
        const out: number[][] = [];
        for (let id = 0; id < s.statics.highWater; id++) {
          if (s.statics.alive[id] === 1) out.push([id, s.statics.cx[id], s.statics.cy[id], s.statics.cz[id], s.statics.hx[id], s.statics.hy[id], s.statics.hz[id], s.statics.sin[id], s.statics.flags[id], s.statics.owner[id]]);
        }
        return out;
      };
      const pads = (s: Simulation): number[][] => {
        const { pads: p } = s.missions;
        return Array.from({ length: p.count }, (_, n) => [p.id[n], p.x[n], p.y[n], p.z[n], p.home[n], p.usable[n]]);
      };
      expect(boxes(sim)).toEqual(boxes(fresh));
      expect(sim.tree.count).toBe(fresh.tree.count);
      expect(Buffer.from(sim.tree.child.buffer, 0, sim.tree.count * 4).equals(Buffer.from(fresh.tree.child.buffer, 0, fresh.tree.count * 4))).toBe(true);
      expect(pads(sim)).toEqual(pads(fresh));
      expect(sim.graph.closed).toEqual(fresh.graph.closed);
      for (const seg of sim.graph.segments) {
        for (const s of [-1, seg.length / 3, (2 * seg.length) / 3]) expect(sim.graph.obstacleAhead(seg.id, s)).toBe(fresh.graph.obstacleAhead(seg.id, s));
      }
      sim.step();
    }
    expect(sim.tree).toBeInstanceOf(Octree);
  });

  it('counts what is in the air and on the road', () => {
    const sim = run(new Simulation(SMALL), 900);
    const { control, transform: t, vehicle } = sim.c;
    const air = list(sim.drones).filter((i) => control.mode[i] === ControlMode.FLY);
    const cars = list(sim.traffic.vehicles);
    expect(sim.telemetry.airborne).toBe(air.length);
    expect(sim.telemetry.standing).toBe(cars.filter((i) => vehicle.v[i] < 0.1).length);
    expect(sim.telemetry.speed).toBeCloseTo(cars.reduce((s, i) => s + vehicle.v[i], 0) / cars.length, 9);
    // The swarm looked at the positions before the tick moved everybody.
    const before = air.map((i) => new Vec3(t.px[i], t.py[i], t.pz[i]));
    sim.step();
    let closest = Infinity;
    before.forEach((p, m) => before.slice(0, m).forEach((q) => (closest = Math.min(closest, p.distanceTo(q)))));
    if (closest < 55) expect(sim.telemetry.closest).toBeCloseTo(closest, 9);
    expect(sim.scheduler.timings.every((ms) => ms === 0)).toBe(true);
  });
});

describe('Live edits', () => {
  it('a building on a street removes the vehicles below it, closes the lanes, and opens them when it goes', () => {
    const sim = run(new Simulation({ ...SMALL, vehicles: 120 }), 300);
    const { vehicle, transform: t } = sim.c;
    const inBlock = (k: number): boolean => {
      const seg = sim.graph.segments[vehicle.seg[k]];
      return seg.kind === SegmentKind.LANE && vehicle.s[k] > 12 && vehicle.s[k] < seg.length - 12;
    };
    const i = list(sim.traffic.vehicles).find((k) => vehicle.v[k] > 5 && inBlock(k)) ?? -1;
    expect(i).toBeGreaterThanOrEqual(0);
    const seg = vehicle.seg[i];
    const at = new Vec3(t.px[i], 0, t.pz[i]);
    const wall = sim.addBuilding({ x: at.x, y: 0, z: at.z, yaw: 0, w: 12, h: 20, d: 12, style: BuildingStyle.SLAB, seed: 1, district: 0 });
    expect(sim.graph.closed[seg]).toBe(1);
    sim.step();
    expect(sim.world.isAlive(sim.world.entityAt(i)) && vehicle.present[i] === 1 && Math.hypot(t.px[i] - at.x, t.pz[i] - at.z) < 8).toBe(false);
    expect(sim.traffic.towed).toBeGreaterThan(0);
    // Vehicles behind them may have hit it as well, but those stay on the road.
    expect(sim.events.totals[EventType.VEHICLE_STATIC]).toBeGreaterThanOrEqual(sim.traffic.towed);

    // Nobody ever touches it, and the city goes back to its number of vehicles.
    const hull = new OBB();
    const box = new OBB();
    const center = new Vec3();
    for (let k = 0; k < 2400; k++) {
      sim.step();
      for (let n = 0; n < sim.traffic.vehicles.count; n++) {
        sim.traffic.load(n, hull, center);
        if (Math.hypot(hull.center.x - at.x, hull.center.z - at.z) > 14) continue;
        for (const id of sim.statics.boxesOf(wall & 0xfffff)) expect(obbOverlap(hull, sim.statics.getOBB(id, box))).toBe(false);
      }
    }
    expect(sim.events.totals[EventType.VEHICLE_VEHICLE]).toBe(0);
    expect(sim.traffic.vehicles.count).toBeGreaterThanOrEqual(118);
    sim.remove(wall);
    expect(sim.graph.closed[seg]).toBe(0);
  });

  it('parked drones go where their pad goes, and leave when it is gone', () => {
    const sim = run(new Simulation(SMALL), 1);
    const { nav, transform: t, building: b, body } = sim.c;
    const { pads } = sim.missions;
    const [first, second] = list(sim.drones).filter((i) => nav.state[i] === NavState.IDLE);
    const station = sim.statics.owner[nav.home[first]];
    b.h[station] += 9;
    b.x[station] += 6;
    b.yaw[station] += 0.5;
    sim.sync(station);
    sim.step();
    const k = pads.find(nav.home[first]);
    expect(t.px[first]).toBeCloseTo(pads.x[k], 2);
    expect(t.pz[first]).toBeCloseTo(pads.z[k], 2);
    expect(t.py[first] - pads.y[k]).toBeCloseTo(0.18, 1);
    run(sim, 60);
    expect(Math.hypot(body.vx[first], body.vy[first], body.vz[first])).toBeLessThan(0.01);

    const other = sim.statics.owner[nav.home[second]] === station ? station : sim.statics.owner[nav.home[second]];
    const old = nav.home[second];
    sim.remove(sim.world.entityAt(other));
    run(sim, 2);
    expect(nav.state[second]).not.toBe(NavState.IDLE);
    expect(nav.home[second]).not.toBe(old);
    expect(pads.findUsable(nav.home[second])).toBeGreaterThanOrEqual(0);
    run(sim, 6000);
    expect(sim.missions.lost).toBe(0);
    expect(sim.events.totals[EventType.DRONE_STATIC]).toBe(0);
  });

  it('a drone above a pad follows it up, down and away, and leaves a zone that appears around it', () => {
    const sim = new Simulation({ ...SMALL, vehicles: 0 });
    const { nav, transform: t, building: b, control: c } = sim.c;
    const above = (state: number): number => list(sim.drones).find((i) => nav.state[i] === state && nav.outbound[i] === 1 && t.py[i] - c.ty[i] > 12) ?? -1;
    let i = -1;
    for (let k = 0; k < 6000 && i < 0; k++) {
      sim.step();
      i = above(NavState.DESCEND);
    }
    const roof = sim.statics.owner[nav.drop[i]];
    // Up by as much as leaves room to stop, down again, then sideways.
    b.h[roof] += 5;
    sim.sync(roof);
    sim.step();
    expect(nav.state[i]).toBe(NavState.DESCEND);
    expect(c.ty[i]).toBeCloseTo(sim.missions.pads.y[sim.missions.pads.find(nav.drop[i])] + 2.5, 9);
    b.h[roof] -= 8;
    sim.sync(roof);
    sim.step();
    expect(c.ty[i]).toBeCloseTo(sim.missions.pads.y[sim.missions.pads.find(nav.drop[i])] + 2.5, 9);
    b.x[roof] += 11;
    sim.sync(roof);
    sim.step();
    expect(nav.state[i]).toBe(NavState.CRUISE);
    for (let k = 0; k < 3000 && nav.delivered[i] === 0; k++) sim.step();
    expect(nav.delivered[i]).toBe(1);

    let cruising = -1;
    for (let k = 0; k < 3000 && cruising < 0; k++) {
      sim.step();
      cruising = list(sim.drones).find((n) => nav.state[n] === NavState.CRUISE && nav.plan[n] === PlanState.READY && sim.c.body.vx[n] ** 2 + sim.c.body.vz[n] ** 2 > 100) ?? -1;
    }
    sim.addZone({ x: t.px[cruising], y: t.py[cruising] - 30, z: t.pz[cruising], yaw: 0.2, w: 50, h: 70, d: 50 });
    const inside = (k: number): boolean => {
      for (const id of sim.statics.boxesOf(sim.zones.indices[0])) if (sim.statics.distanceTo(id, new Vec3(t.px[k], t.py[k], t.pz[k])) && sim.statics.hit.t < 0) return true;
      return false;
    };
    sim.zones.refresh();
    let left = 0;
    for (let k = 0; k < 900; k++) {
      sim.step();
      if (inside(cruising)) left = k + 1;
    }
    expect(left).toBeLessThan(400);
    expect(sim.missions.lost).toBe(0);
    expect(sim.events.totals[EventType.DRONE_STATIC]).toBe(0);
  });
});

describe('Fleet', () => {
  it('grows and shrinks to its target, and nobody is taken out of the air', () => {
    const sim = run(new Simulation({ ...SMALL, vehicles: 0 }), 600);
    const { nav, control, transform: t } = sim.c;
    sim.missions.fleetTarget = 17;
    run(sim, 100);
    expect(sim.drones.refresh().count).toBe(17);
    sim.missions.fleetTarget = 4;
    let before = new Set(list(sim.drones));
    let removedInAir = 0;
    for (let k = 0; k < 9000 && sim.drones.refresh().count > 4; k++) {
      const air = new Set(list(sim.drones).filter((i) => control.mode[i] === ControlMode.FLY));
      sim.step();
      const now = new Set(list(sim.drones));
      for (const i of before) if (!now.has(i) && air.has(i)) removedInAir++;
      before = now;
    }
    expect(sim.drones.refresh().count).toBe(4);
    expect(removedInAir).toBe(0);
    expect(list(sim.drones).every((i) => nav.retire[i] === 0)).toBe(true);
    expect(list(sim.drones).every((i) => Number.isFinite(t.px[i]))).toBe(true);
    sim.missions.fleetTarget = 0;
    run(sim, 9000);
    expect(sim.drones.refresh().count).toBe(0);
    expect(sim.missions.lost).toBe(0);
  });

  it('stays on the ground in a storm and carries on afterwards', () => {
    const sim = new Simulation({ ...SMALL, vehicles: 0 });
    sim.wind.speed = 14;
    expect(sim.missions.flyable()).toBe(false);
    run(sim, 1200);
    expect(sim.telemetry.airborne).toBe(0);
    sim.wind.speed = 4;
    run(sim, 1200);
    expect(sim.telemetry.airborne).toBe(12);
  });
});

describe('TransformHistory', () => {
  it('blends the last two ticks, and starts anew for whatever has just appeared', () => {
    const sim = run(new Simulation(SMALL), 900);
    const { transform: t } = sim.c;
    const i = list(sim.drones).find((k) => sim.c.body.vx[k] ** 2 + sim.c.body.vz[k] ** 2 > 25) ?? -1;
    const from = new Vec3(t.px[i], t.py[i], t.pz[i]);
    sim.step();
    const to = new Vec3(t.px[i], t.py[i], t.pz[i]);
    const p = new Vec3();
    const q = new Quat();
    for (const alpha of [0, 0.25, 1]) {
      sim.history.sample(i, alpha, p, q);
      expect(p.distanceTo(from.clone().addScaled(to.clone().sub(from), alpha))).toBeLessThan(1e-3);
      expect(Math.hypot(q.x, q.y, q.z, q.w)).toBeCloseTo(1, 6);
    }
    // The index of a removed entity is used again far away: no streak across the city.
    sim.world.destroy(sim.world.entityAt(i));
    const e = sim.missions.spawnAt(new Vec3(-300, 200, 250));
    expect(e & 0xfffff).toBe(i);
    sim.step();
    sim.history.sample(i, 0, p, q);
    expect(p.distanceTo(new Vec3(-300, 200, 250))).toBeLessThan(0.5);
  });
});

describe('Static flags', () => {
  it('zones stop drones but not vehicles, and the ground is neither', () => {
    const sim = new Simulation({ ...SMALL, drones: 0, vehicles: 30 });
    const e = sim.addZone({ x: 0, y: 0, z: 0, yaw: 0, w: 150, h: 60, d: 150 });
    const [id] = sim.statics.boxesOf(e & 0xfffff);
    expect(sim.statics.flags[id]).toBe(NO_FLY);
    expect(sim.graph.closed.some((v) => v === 1)).toBe(false);
    expect(sim.statics.flags[sim.statics.boxesOf(-1)[0]]).toBe(SOLID | GROUND);
    expect(sim.tree.isFree(new Vec3(0, 30, 0))).toBe(false);
    run(sim, 600);
    expect(sim.traffic.towed).toBe(0);
  });
});
