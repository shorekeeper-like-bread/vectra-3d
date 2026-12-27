import { beforeAll, describe, expect, it } from 'vitest';
import { NavState, PlanState } from '../../src/engine/ai/missionManager';
import { APPROACH_HEIGHT } from '../../src/engine/ai/pads';
import { PlanResult } from '../../src/engine/ai/pathfinder3D';
import { EventType } from '../../src/engine/core/events';
import { OBB, Rng, Vec3 } from '../../src/engine/core/math';
import { ControlMode } from '../../src/engine/physics/droneController';
import { Contact } from '../../src/engine/physics/dronePhysics';
import { NO_FLY, SOLID } from '../../src/engine/physics/staticWorld';
import { BuildingStyle } from '../../src/engine/procedural/building';
import type { SceneData } from '../../src/engine/simulation';
import { Simulation } from '../../src/engine/simulation';
import { segmentHitsObb } from '../helpers/oracles';

/** The three proofs the specification asks for in phase 3. */

const waypoint = (p: readonly number[], k: number): Vec3 => new Vec3(p[3 * k], p[3 * k + 1], p[3 * k + 2]);

/** Every box of the city, one after the other and without the BVH: does the segment touch it? */
function boxesOnSegment(sim: Simulation, a: Vec3, b: Vec3): number[] {
  const { statics } = sim;
  const box = new OBB();
  const out: number[] = [];
  for (let id = 0; id < statics.highWater; id++) {
    if (statics.alive[id] === 1 && segmentHitsObb(a, b, statics.getOBB(id, box))) out.push(id);
  }
  return out;
}

function expectClear(sim: Simulation, path: readonly number[]): void {
  for (let k = 0; 3 * k + 5 < path.length; k++) {
    const a = waypoint(path, k);
    const b = waypoint(path, k + 1);
    expect(boxesOnSegment(sim, a, b)).toEqual([]);
    // The same question to the BVH, for the whole body of a drone and with a metre to spare.
    expect(sim.statics.corridorBlocked(a, b, 2.4, SOLID | NO_FLY)).toBe(false);
  }
}

describe('Proof 1: planned paths', () => {
  it.each([[1337, 12], [7, 14], [2024, 16], [31415, 18], [99991, 20]])('city seed %i with %i × n blocks: no path touches a building', (seed, blocks) => {
    const sim = new Simulation({ city: { seed, blocksX: blocks, blocksZ: blocks }, drones: 40, vehicles: 0 });
    const { missions } = sim;
    const { pads, planner } = missions;
    const rng = new Rng(seed);
    const over = (k: number): Vec3 => new Vec3(pads.x[k], pads.y[k] + APPROACH_HEIGHT + rng.range(0, 60), pads.z[k]);
    let segments = 0;
    let bent = 0;
    for (let n = 0; n < 40; n++) {
      const from = over(rng.int(0, pads.count - 1));
      const to = over(rng.int(0, pads.count - 1));
      expect(planner.plan(from, to)).toBe(PlanResult.OK);
      expectClear(sim, Array.from(planner.points.subarray(0, 3 * planner.count)));
      segments += planner.count - 1;
      if (planner.count > 2) bent++;
    }
    expect(segments).toBeGreaterThan(40);
    expect(bent).toBeGreaterThan(5);

    // The same for the paths that the fleet asks for itself.
    const seen = new Set<readonly number[]>();
    for (let k = 0; k < 900; k++) {
      sim.step();
      for (const i of sim.drones.indices.subarray(0, sim.drones.count)) {
        const path = sim.c.path.get(i);
        if (path === undefined || seen.has(path)) continue;
        seen.add(path);
        expectClear(sim, path);
      }
    }
    expect(seen.size).toBeGreaterThanOrEqual(40);
  });
});

describe('Proof 2: a skyscraper on the path', () => {
  let scene: SceneData;
  beforeAll(() => {
    const sim = new Simulation({ city: { seed: 1337, blocksX: 14, blocksZ: 14 }, drones: 24, vehicles: 0 });
    for (let k = 0; k < 1100; k++) sim.step();
    scene = sim.serialize();
  });

  it('updates the octree locally in less than 50 ms, and the drones in question detour and deliver', () => {
    const slowest: number[] = [];
    let tested = 0;
    const all = new Simulation({}, scene);
    const flying = Array.from(all.drones.refresh().indices.subarray(0, all.drones.count)).filter((i) => all.c.nav.state[i] === NavState.CRUISE);
    for (const i of flying) {
      if (tested === 6) break;
      const sim = new Simulation({}, scene);
      const { transform: t, nav, path } = sim.c;
      const old = path.get(i) ?? [];
      const leg = Math.min(nav.leg[i], old.length / 3 - 2);
      const p = new Vec3(t.px[i], t.py[i], t.pz[i]);
      const ahead = waypoint(old, leg + 1);
      if (p.distanceTo(ahead) < 130) continue;
      // Dead ahead, far enough to stop, and higher than any drone flies.
      const at = p.clone().addScaled(ahead.clone().sub(p), 75 / p.distanceTo(ahead));
      // Nobody could stop in front of a tower that appears a few metres ahead.
      const { indices, count } = sim.drones.refresh();
      if (indices.subarray(0, count).some((j) => j !== i && Math.hypot(t.px[j] - at.x, t.pz[j] - at.z) < 60)) continue;
      const nodes = sim.tree.count;
      const before = performance.now();
      const e = sim.addBuilding({ x: at.x, y: 0, z: at.z, yaw: 0.4, w: 34, h: 240, d: 34, style: BuildingStyle.SLAB, seed: 5, district: 0 });
      slowest.push(performance.now() - before);
      expect(Math.abs(sim.tree.count - nodes)).toBeLessThan(nodes * 0.05);
      const mine = sim.statics.boxesOf(e & 0xfffff);
      expect(boxesOnSegment(sim, p, ahead).some((id) => mine.includes(id))).toBe(true);

      sim.step();
      expect(nav.plan[i]).toBe(PlanState.READY);
      const detour = path.get(i) ?? [];
      expect(detour).not.toEqual(old);
      expectClear(sim, detour);
      expect(waypoint(detour, detour.length / 3 - 1)).toEqual(waypoint(old, old.length / 3 - 1));

      const delivered = nav.delivered[i];
      for (let k = 0; k < 6000 && nav.delivered[i] === delivered; k++) sim.step();
      expect(nav.delivered[i]).toBe(delivered + 1);
      expect(sim.events.totals[EventType.DRONE_STATIC]).toBe(0);
      expect(sim.events.totals[EventType.DRONE_LOST]).toBe(0);
      tested++;
    }
    expect(tested).toBe(6);
    expect(Math.max(...slowest)).toBeLessThan(50);
  });
});

describe('Proof 3: swarm', () => {
  it('thirty drones make their deliveries in 5000 ticks without coming near each other or anything else', () => {
    const sim = new Simulation({ city: { seed: 1337, blocksX: 14, blocksZ: 14 }, drones: 30, vehicles: 120 });
    const { transform: t, body: b, control, nav } = sim.c;
    expect(sim.drones.refresh().count).toBe(30);
    let closest = Infinity;
    let most = 0;
    const touching = new Set<number>();
    for (let tick = 0; tick < 5000; tick++) {
      sim.step();
      const { indices, count } = sim.drones;
      const air: number[] = [];
      for (let k = 0; k < count; k++) {
        const i = indices[k];
        expect(Number.isFinite(t.px[i] + t.py[i] + t.pz[i] + t.qx[i] + t.qy[i] + t.qz[i] + t.qw[i])).toBe(true);
        if (control.mode[i] === ControlMode.FLY) air.push(i);
        // Contact is for take-off and landing only.
        if ((b.contact[i] & Contact.TOUCHING) !== 0 && nav.state[i] !== NavState.IDLE && nav.state[i] !== NavState.LAND && nav.state[i] !== NavState.CLIMB) touching.add(i);
      }
      most = Math.max(most, air.length);
      for (let m = 0; m < air.length; m++) {
        for (let n = 0; n < m; n++) {
          const [i, j] = [air[m], air[n]];
          closest = Math.min(closest, Math.hypot(t.px[i] - t.px[j], t.py[i] - t.py[j], t.pz[i] - t.pz[j]));
        }
      }
    }
    expect(most).toBe(30);
    expect(closest).toBeGreaterThan(4);
    expect([...touching]).toEqual([]);
    for (const type of [EventType.DRONE_DRONE, EventType.DRONE_STATIC, EventType.DRONE_VEHICLE, EventType.NEAR_MISS, EventType.DRONE_LOST]) {
      expect(sim.events.totals[type]).toBe(0);
    }
    expect(sim.missions.delivered).toBeGreaterThanOrEqual(25);
    expect(sim.missions.delivered).toBe(sim.events.totals[EventType.DELIVERY]);
  });
});
