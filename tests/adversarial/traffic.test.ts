import { describe, expect, it } from 'vitest';
import { indexOf, NULL_ENTITY } from '../../src/engine/core/ecs/world';
import { Rng } from '../../src/engine/core/math/rng';
import { MAX_BRAKE, VEHICLES } from '../../src/engine/physics/vehiclePhysics';
import { SegmentKind } from '../../src/engine/procedural/roadGraph';
import { bytesPerCall } from '../helpers/alloc';
import { streetGrid, TrafficRig } from '../helpers/traffic';

const everySecond = (k: number): boolean => k % 2 === 0;

/** Keeps adding vehicles while traffic runs until the network refuses more. */
function fill(rig: TrafficRig): number {
  for (let k = 0; k < 9000 && rig.traffic.vehicles.refresh().count < rig.traffic.capacity; k++) {
    if (k % 10 === 0) rig.traffic.populate(2, rig.tick);
    rig.step();
  }
  return rig.traffic.vehicles.refresh().count;
}

/** Counts how often each vehicle enters a junction. */
class Passes {
  readonly last = new Map<number, number>();
  total = 0;
  private readonly seg = new Map<number, number>();

  constructor(private readonly rig: TrafficRig) {}

  update(): void {
    const { vehicle: v } = this.rig.c;
    const { indices, count } = this.rig.traffic.vehicles;
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      if (this.seg.get(i) === v.seg[i]) continue;
      this.seg.set(i, v.seg[i]);
      this.last.set(i, this.rig.tick);
      if (this.rig.graph.segments[v.seg[i]].kind === SegmentKind.CONNECTOR) this.total++;
    }
  }
}

describe('Traffic at the limit of the network', () => {
  it('stays free of collisions on two-lane streets filled to capacity, and nobody crosses the centre line', () => {
    const rig = new TrafficRig(streetGrid(4, 4, 70, everySecond), 5);
    const { graph, traffic } = rig;
    const { transform: t, vehicle: v } = rig.c;
    const n = fill(rig);
    expect(n).toBe(traffic.capacity);
    expect(n).toBeGreaterThan(150);
    const { indices } = traffic.vehicles;
    let changing = 0;
    let halfway = 0;
    let margin = Infinity;
    for (let k = 0; k < 6000; k++) {
      rig.step();
      if (k % 6 === 0) expect(rig.overlaps()).toEqual([]);
      expect(rig.overbooked()).toBe(0);
      for (let q = 0; q < n; q++) {
        const i = indices[q];
        const on = graph.segments[v.seg[i]];
        if (v.acc[i] < -MAX_BRAKE - 1e-9) throw new Error(`tick ${rig.tick}: vehicle ${i} brakes with ${-v.acc[i]} m/s²`);
        if (v.lcFrom[i] < 0) continue;
        changing++;
        if (v.v[i] < 0.1) halfway++;
        const road = graph.roads[on.road];
        const from = graph.junctions[road.from];
        const spec = VEHICLES[v.kind[i]];
        const sin = Math.sin(v.yaw[i]);
        const cos = Math.cos(v.yaw[i]);
        const ahead = (road.dir * Math.PI) / 2;
        for (const l of [spec.length / 2, -spec.length / 2]) {
          for (const w of [spec.width / 2, -spec.width / 2]) {
            const x = t.px[i] + sin * l + cos * w - from.x;
            const z = t.pz[i] + cos * l - sin * w - from.z;
            // Distance to the right of the centre line; right of travel is (−fz, fx).
            margin = Math.min(margin, -x * Math.cos(ahead) + z * Math.sin(ahead));
          }
        }
      }
    }
    expect(rig.events.written).toBe(0);
    expect(changing).toBeGreaterThan(5000);
    // Whoever stops halfway through a lane change blocks two lanes.
    expect(halfway / changing).toBeLessThan(0.05);
    expect(margin).toBeGreaterThan(0.1);
  });

  it('does not lock up or starve anyone in a long run at capacity', () => {
    const rig = new TrafficRig(streetGrid(3, 3), 3);
    const n = fill(rig);
    expect(n).toBe(rig.traffic.capacity);
    const passes = new Passes(rig);
    const third: number[] = [];
    for (let part = 0; part < 3; part++) {
      const before = passes.total;
      for (let k = 0; k < 10_000; k++) {
        rig.step();
        passes.update();
        for (const tick of passes.last.values()) if (rig.tick - tick > 300 * 60) throw new Error(`a vehicle has not moved on for 300 s at tick ${rig.tick}`);
      }
      third.push(passes.total - before);
    }
    expect(rig.events.written).toBe(0);
    expect(third[0]).toBeGreaterThan(n * 2);
    expect(third[2]).toBeGreaterThan(third[0] * 0.7);
  });

  it('takes in and loses vehicles at any moment without a conflict', () => {
    const rig = new TrafficRig(streetGrid(4, 3, 70, everySecond), 8);
    const { world, traffic } = rig;
    const rng = new Rng(77);
    let removed = 0;
    for (let k = 0; k < 5000; k++) {
      traffic.populate(1, rig.tick);
      if (rng.next() < 0.3) {
        const { indices, count } = traffic.vehicles.refresh();
        if (count > 40) {
          // In the middle of a junction, of a lane change, holding a reservation: it must not matter.
          world.destroy(world.entityAt(indices[rng.int(0, count - 1)]));
          removed++;
        }
      }
      rig.step();
      if (k % 4 === 0) expect(rig.overlaps()).toEqual([]);
    }
    expect(removed).toBeGreaterThan(500);
    expect(rig.events.written).toBe(0);
  });
});

describe('Obstacles on the road', () => {
  it('stops traffic in front of them, leads the rest around and lets it flow again afterwards', () => {
    const rig = new TrafficRig(streetGrid(4, 4, 80, everySecond), 21);
    const { graph, traffic } = rig;
    const { vehicle: v } = rig.c;
    traffic.populate(90, 0);
    for (let k = 0; k < 600; k++) rig.step();
    const rng = new Rng(5);
    const lanes = graph.segments.filter((s) => s.kind === SegmentKind.LANE);
    const wall = new Map<number, number>();
    for (let n = 0; n < 6; n++) {
      const lane = lanes[rng.int(0, lanes.length - 1)];
      wall.set(lane.id, 25);
      graph.setObstacles(lane.id, [25]);
    }
    // Vehicles standing where the obstacle appears are the editor's problem: it removes them.
    const removeInside = (): void => {
      const { indices, count } = traffic.vehicles.refresh();
      for (const i of Array.from(indices.subarray(0, count))) {
        const half = VEHICLES[v.kind[i]].length / 2;
        for (const lane of [v.seg[i], v.lcFrom[i]]) {
          const at = wall.get(lane);
          if (at !== undefined && Math.abs(v.s[i] - at) < half) {
            rig.world.destroy(rig.world.entityAt(i));
            break;
          }
        }
      }
      traffic.vehicles.refresh();
    };
    removeInside();
    const passes = new Passes(rig);
    const behind = new Set<number>();
    for (let k = 0; k < 6000; k++) {
      const { indices, count } = traffic.vehicles.refresh();
      const before = new Map(Array.from(indices.subarray(0, count), (i) => [i, { seg: v.seg[i], s: v.s[i] }]));
      rig.step();
      passes.update();
      for (const [i, was] of before) {
        const at = wall.get(v.seg[i]);
        if (at === undefined) continue;
        const front = v.s[i] + VEHICLES[v.kind[i]].length / 2;
        if (was.seg === v.seg[i] && was.s < at) {
          expect(front).toBeLessThan(at + 0.01);
          behind.add(i);
        }
      }
      if (k % 10 === 0) expect(rig.overlaps()).toEqual([]);
    }
    expect(rig.events.written).toBe(0);
    // Everyone who is not trapped behind a wall keeps going.
    const { indices, count } = traffic.vehicles;
    for (let q = 0; q < count; q++) {
      const i = indices[q];
      if (wall.has(v.seg[i])) continue;
      expect(rig.tick - (passes.last.get(i) ?? 0)).toBeLessThan(240 * 60);
    }
    for (const lane of wall.keys()) graph.setObstacles(lane, []);
    for (let k = 0; k < 3000; k++) rig.step();
    const { indices: later, count: left } = traffic.vehicles;
    for (let q = 0; q < left; q++) expect(v.stopT[later[q]]).toBeLessThan(120);
    expect(rig.events.written).toBe(0);
  });
});

describe('Alarm and cost', () => {
  it('reports an overlap that was forced on it exactly once', () => {
    const rig = new TrafficRig(streetGrid(3, 3), 2);
    const lane = rig.graph.segments.find((s) => s.kind === SegmentKind.LANE);
    if (!lane) throw new Error('no lane');
    const a = rig.traffic.spawn(0, lane.id, 20, 0, 0);
    const b = rig.traffic.spawn(0, lane.id, 30, 0, 0);
    expect(a).not.toBe(NULL_ENTITY);
    expect(b).not.toBe(NULL_ENTITY);
    const { transform: t } = rig.c;
    const i = indexOf(a);
    const j = indexOf(b);
    t.px[j] = t.px[i] + 0.3;
    t.pz[j] = t.pz[i] + 0.3;
    for (let k = 0; k < 10; k++) rig.step();
    expect(rig.events.written).toBe(1);
  });

  it('allocates next to nothing per tick', () => {
    const rig = new TrafficRig(streetGrid(5, 5, 70, everySecond), 1);
    rig.traffic.populate(120, 0);
    // Only new routes allocate: a short array of road ids every time a vehicle arrives somewhere.
    expect(bytesPerCall(() => rig.step(), 3000, 200, 15)).toBeLessThan(600);
  });
});
