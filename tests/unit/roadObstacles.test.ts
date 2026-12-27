import { describe, expect, it } from 'vitest';
import { EventType } from '../../src/engine/core/events';
import { OBB, Vec3 } from '../../src/engine/core/math';
import { obbOverlap } from '../../src/engine/physics/collision';
import { VEHICLES } from '../../src/engine/physics/vehiclePhysics';
import type { BuildingSpec } from '../../src/engine/procedural/building';
import { BuildingStyle } from '../../src/engine/procedural/building';
import { PathPoint, SegmentKind } from '../../src/engine/procedural/roadGraph';
import { Simulation } from '../../src/engine/simulation';
import { list, run } from '../helpers/sim';

const make = (vehicles: number): Simulation => new Simulation({ city: { seed: 21, blocksX: 8, blocksZ: 8 }, drones: 0, vehicles });
const point = new PathPoint();

describe('Buildings on streets', () => {
  const sim = make(0);
  const lane = sim.graph.segments.find((s) => s.kind === SegmentKind.LANE && s.length > 48)!;
  /** A block of 6 × 6 m around arc length s of the lane. Houses have nothing on their roofs. */
  const on = (s: number, y = 0, h = 5): BuildingSpec => {
    lane.sample(s, point);
    return { x: point.x, y, z: point.z, yaw: Math.atan2(point.tx, point.tz), w: 6, h, d: 6, style: BuildingStyle.HOUSE, seed: 1, district: 0 };
  };
  const ahead = (s: number): number => sim.graph.obstacleAhead(lane.id, s);

  it('close a lane where they stand, each of them, also at its very beginning', () => {
    const near = sim.addBuilding(on(10));
    const far = sim.addBuilding(on(35));
    expect(sim.graph.closed[lane.id]).toBe(1);
    expect(Math.abs(ahead(0) - 7)).toBeLessThan(0.6);
    expect(Math.abs(ahead(8) - 32)).toBeLessThan(0.6);
    expect(ahead(33)).toBe(Infinity);
    sim.remove(near);
    expect(Math.abs(ahead(0) - 32)).toBeLessThan(0.6);
    sim.remove(far);
    expect(ahead(0)).toBe(Infinity);
    expect(sim.graph.closed[lane.id]).toBe(0);
    const first = sim.addBuilding(on(1));
    expect(ahead(0)).toBeGreaterThan(0);
    expect(ahead(0)).toBeLessThan(0.01);
    sim.remove(first);
  });

  it.each([
    ['a wall as high as a bonnet', -2.2, 3, true],
    ['a building sunk into the ground', -3.05, 3.1, false],
    ['a bridge that a truck fits under', 3.5, 4, false],
    ['a bridge that only cars fit under', 2.5, 4, true],
  ])('%s', (_, y, h, closes) => {
    const e = sim.addBuilding(on(24, y, h));
    expect(sim.graph.closed[lane.id]).toBe(closes ? 1 : 0);
    sim.remove(e);
  });
});

describe('A wall right in front of a vehicle', () => {
  it('stops it dead, and the impact is reported once with the speed that was left', () => {
    const sim = run(make(120), 300);
    const { vehicle: v } = sim.c;
    const found = list(sim.traffic.vehicles).filter((k) => {
      const seg = sim.graph.segments[v.seg[k]];
      return seg.kind === SegmentKind.LANE && v.v[k] > 9 && v.s[k] > 10 && v.s[k] < seg.length - 22;
    });
    expect(found.length).toBeGreaterThan(3);
    const [i] = found;
    const half = VEHICLES[v.kind[i]].length / 2;
    const seg = sim.graph.segments[v.seg[i]];
    // Three metres ahead of the bumper, where it would need five.
    seg.sample(v.s[i] + half + 3 + 3, point);
    const e = sim.addBuilding({ x: point.x, y: 0, z: point.z, yaw: Math.atan2(point.tx, point.tz), w: 6, h: 5, d: 6, style: BuildingStyle.SLAB, seed: 1, district: 0 });
    const hits: number[] = [];
    let seen = sim.events.written;
    const hull = new OBB();
    const box = new OBB();
    const center = new Vec3();
    for (let k = 0; k < 600; k++) {
      sim.step();
      for (; seen < sim.events.written; seen++) if (sim.events.type[seen % 256] === EventType.VEHICLE_STATIC && sim.events.a[seen % 256] === i) hits.push(sim.events.magnitude[seen % 256]);
      const n = list(sim.traffic.vehicles).indexOf(i);
      sim.traffic.load(n, hull, center);
      for (const id of sim.statics.boxesOf(e & 0xfffff)) expect(obbOverlap(hull, sim.statics.getOBB(id, box))).toBe(false);
    }
    expect(hits).toHaveLength(1);
    expect(hits[0]).toBeGreaterThan(2);
    expect(hits[0]).toBeLessThan(9);
    expect(v.v[i]).toBe(0);
    expect(sim.traffic.towed).toBe(0);
    expect(sim.events.totals[EventType.VEHICLE_VEHICLE]).toBe(0);
  });
});
