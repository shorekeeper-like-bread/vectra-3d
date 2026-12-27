import { describe, expect, it } from 'vitest';
import { FIXED_DT } from '../../src/engine/core/loop';
import { OBB, Rng, Vec3 } from '../../src/engine/core/math';
import { GroundRouter } from '../../src/engine/ai/groundRouter';
import {
  DESIGN_VEHICLE, driveBicycle, idmFollow, idmFree, MAX_BRAKE, MIN_GAP, safeSpeed, VehiclePose, VEHICLES,
} from '../../src/engine/physics/vehiclePhysics';
import type { Segment } from '../../src/engine/procedural/roadGraph';
import { LANE_WIDTH, PathPoint, RoadGraph, SegmentKind, Turn } from '../../src/engine/procedural/roadGraph';
import { CYCLE_TICKS, Light, TrafficLightSystem } from '../../src/engine/procedural/trafficLightSystem';
import { streetGrid, TrafficRig } from '../helpers/traffic';

const point = (): PathPoint => new PathPoint();
const everySecond = (k: number): boolean => k % 2 === 1;

/** Corner points of a vehicle whose centre follows `c` and whose rear axle trails behind, every `step` metres. */
function track(c: Segment, halfLength: number, halfWidth: number, step: number): { s: number; corners: [number, number][] }[] {
  const out: { s: number; corners: [number, number][] }[] = [];
  const p = point();
  c.sample(-halfLength, p);
  let yaw = Math.atan2(p.tx, p.tz);
  for (let s = -halfLength; s <= c.length + halfLength; s += step) {
    c.sample(s, p);
    const sin = Math.sin(yaw);
    const cos = Math.cos(yaw);
    out.push({
      s,
      corners: [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(([l, w]) => [
        p.x + sin * l * halfLength + cos * w * halfWidth,
        p.z + cos * l * halfLength - sin * w * halfWidth,
      ]),
    });
    yaw += (Math.sin(Math.atan2(p.tx, p.tz) - yaw) / DESIGN_VEHICLE.rear) * step;
  }
  return out;
}

function polygonsTouch(a: readonly [number, number][], b: readonly [number, number][]): boolean {
  for (const poly of [a, b]) {
    for (let k = 0; k < 2; k++) {
      const nx = poly[k + 1][1] - poly[k][1];
      const nz = poly[k][0] - poly[k + 1][0];
      const pa = a.map(([x, z]) => x * nx + z * nz);
      const pb = b.map(([x, z]) => x * nx + z * nz);
      if (Math.max(...pa) < Math.min(...pb) || Math.max(...pb) < Math.min(...pa)) return false;
    }
  }
  return true;
}

describe('RoadGraph', () => {
  const grid = streetGrid(4, 4, 80, everySecond);
  const graph = new RoadGraph({ ...grid, closed: (ix, iz, dir) => ix === 1 && iz === 1 && dir === 1 });

  it('joins lanes and connectors smoothly and keeps traffic on the right', () => {
    const a = point();
    const b = point();
    for (const c of graph.segments) {
      if (c.kind !== SegmentKind.CONNECTOR) continue;
      const from = graph.segments[c.prev[0]];
      const to = graph.segments[c.next[0]];
      for (const [x, sx, y, sy] of [[from, from.length, c, 0], [c, c.length, to, 0]] as const) {
        x.sample(sx, a);
        y.sample(sy, b);
        expect(Math.hypot(a.x - b.x, a.z - b.z)).toBeLessThan(1e-9);
        expect(a.tx * b.tx + a.tz * b.tz).toBeGreaterThan(1 - 1e-9);
      }
      const turned = Math.round(((graph.roads[to.road].dir - graph.roads[from.road].dir + 4) % 4));
      expect(c.turn).toBe(turned);
    }
    for (const r of graph.roads) {
      const j = graph.junctions[r.from];
      r.lanes.forEach((l, k) => {
        graph.segments[l].sample(0, a);
        // Right of travel is forward × up = (−fz, fx).
        expect((a.x - j.x) * -a.tz + (a.z - j.z) * a.tx).toBeCloseTo((k + 0.5) * LANE_WIDTH, 9);
      });
    }
  });

  it('is parametrised by arc length', () => {
    const a = point();
    const b = point();
    for (const c of graph.segments) {
      for (let s = 0; s + 0.5 <= c.length; s += 0.5) {
        c.sample(s, a);
        c.sample(s + 0.5, b);
        const chord = Math.hypot(a.x - b.x, a.z - b.z);
        expect(chord).toBeGreaterThan(0.4995);
        expect(chord).toBeLessThan(0.5005);
      }
    }
  });

  it('has no dead ends and does not use closed streets', () => {
    for (const s of graph.segments) {
      expect(s.next.length).toBeGreaterThan(0);
      // Behind a corner from one lane into two, the second lane is reached by changing lanes.
      const entries = [s.id, s.left, s.right].filter((n) => n >= 0 && graph.segments[n].prev.length > 0);
      expect(entries.length).toBeGreaterThan(0);
    }
    const j = graph.junctions.find((q) => q.ix === 1 && q.iz === 1);
    expect(j?.out[1]).toBe(-1);
    expect(j?.in[3]).toBe(-1);
    expect(j?.signalled).toBe(true);
  });

  // Independent geometry (polygons, finer steps) must agree with the precomputed table in both directions.
  it('lists every pair of paths on which two vehicles could touch', () => {
    const seen = new Set<string>();
    for (const j of graph.junctions) {
      const key = `${j.arms}/${j.lanesX}/${j.lanesZ}`;
      if (seen.has(key)) continue;
      seen.add(key);
      const paths = j.connectors.map((c) => track(graph.segments[c], 3.5, 1.15, 0.45));
      for (let p = 0; p < paths.length; p++) {
        const one = graph.segments[j.connectors[p]];
        for (let q = 0; q < paths.length; q++) {
          if (p === q) continue;
          const two = graph.segments[j.connectors[q]];
          const same = one.prev[0] === two.prev[0];
          const n = same ? one.siblings.indexOf(two.id) : one.conflicts.indexOf(two.id);
          const clear = n < 0 ? -Infinity : same ? one.siblingClearAt[n] : one.clearAt[n];
          for (const a of paths[p]) {
            for (const b of paths[q]) {
              if (b.s < clear || (a.s <= 0 && b.s <= 0)) continue;
              if (Math.hypot(a.corners[0][0] - b.corners[0][0], a.corners[0][1] - b.corners[0][1]) > 16) continue;
              if (polygonsTouch(a.corners, b.corners)) throw new Error(`junction ${key}: ${one.id} at ${a.s} hits ${two.id} at ${b.s}`);
            }
          }
        }
      }
    }
    expect(seen.size).toBeGreaterThan(8);
  });

  it('leaves room for vehicles waiting at the stop lines', () => {
    const p = point();
    for (const j of graph.junctions) {
      const waiting = j.in.flatMap((r) => (r < 0 ? [] : graph.roads[r].lanes)).map((l) => {
        const lane = graph.segments[l];
        lane.sample(lane.length - 1 - 3.5, p);
        const corners = [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(([a, b]): [number, number] => [
          p.x + p.tx * a * 3.5 + p.tz * b * 1.15, p.z + p.tz * a * 3.5 - p.tx * b * 1.15,
        ]);
        return { l, corners };
      });
      for (const c of j.connectors) {
        const seg = graph.segments[c];
        for (const at of track(seg, 3.5, 1.15, 0.45)) {
          for (const w of waiting) {
            if (w.l !== seg.prev[0] && polygonsTouch(at.corners, w.corners)) throw new Error(`path ${c} sweeps over the head of lane ${w.l}`);
          }
        }
      }
    }
  });
});

describe('TrafficLightSystem', () => {
  it('runs green, yellow, all-red and never lets both streets go', () => {
    const graph = new RoadGraph(streetGrid(3, 3));
    const lights = new TrafficLightSystem(graph);
    for (const j of graph.junctions) {
      const seen = [new Set<number>(), new Set<number>()];
      let last = [lights.light(j.id, 0, 0), lights.light(j.id, 1, 0)];
      let allRed = 0;
      for (let t = 1; t <= CYCLE_TICKS; t++) {
        const now = [lights.light(j.id, 0, t), lights.light(j.id, 1, t)];
        if (j.signalled) expect(now.includes(Light.RED)).toBe(true);
        if (now[0] === Light.RED && now[1] === Light.RED) allRed++;
        now.forEach((l, axis) => {
          seen[axis].add(l);
          if (l !== last[axis]) expect(l).toBe((last[axis] + 1) % 3);
        });
        last = now;
      }
      expect(seen[0].size).toBe(j.signalled ? 3 : 1);
      if (j.signalled) expect(allRed * FIXED_DT).toBeCloseTo(3, 1);
      expect(lights.light(j.id, 0, 5)).toBe(lights.light(j.id, 0, 5 + CYCLE_TICKS));
    }
  });
});

describe('Vehicle dynamics', () => {
  it('cannot turn tighter than its steering allows', () => {
    for (const spec of VEHICLES) {
      const pose = new VehiclePose();
      pose.v = 3;
      let x0 = Infinity;
      let x1 = -Infinity;
      for (let k = 0; k < 3000; k++) {
        pose.heading = -3;
        driveBicycle(pose, spec, FIXED_DT);
        if (k > 600) {
          x0 = Math.min(x0, pose.x);
          x1 = Math.max(x1, pose.x);
        }
      }
      const rearRadius = spec.wheelbase / Math.tan(pose.steer);
      expect(pose.steer).toBeLessThanOrEqual(spec.maxSteer);
      expect((x1 - x0) / 2).toBeCloseTo(Math.hypot(rearRadius, spec.wheelbase / 2), 1);
    }
  });

  it('settles at the IDM equilibrium gap and never hits a leader that brakes with all it has', () => {
    for (const spec of VEHICLES) {
      expect(idmFollow(0, 0, MIN_GAP, spec)).toBeCloseTo(0, 12);
      expect(idmFree(10, 10, spec)).toBeCloseTo(0, 12);
      expect(idmFree(15, 10, spec)).toBeLessThan(0);
      for (const start of [6, 12, 25]) {
        let x = 0;
        let v = 13.9;
        let lead = 13.9;
        let front = start;
        for (let k = 0; k < 900; k++) {
          if (k > 60) lead = Math.max(0, lead - MAX_BRAKE * FIXED_DT);
          const gap = front - x;
          v = Math.max(0, Math.min(v + Math.min(idmFree(v, 13.9, spec), idmFollow(v, lead, gap, spec)) * FIXED_DT, safeSpeed(lead, gap - 0.6, FIXED_DT)));
          x += v * FIXED_DT;
          front += lead * FIXED_DT;
          expect(front - x).toBeGreaterThan(0.3);
        }
        expect(v).toBeLessThan(0.05);
      }
    }
  });
});

describe('GroundRouter', () => {
  it('finds cheapest routes (checked against Bellman–Ford) and respects closures', () => {
    const rng = new Rng(4);
    const graph = new RoadGraph(streetGrid(5, 4, 75, everySecond));
    const router = new GroundRouter(graph);
    const step = (from: number, c: Segment): number => {
      const to = graph.roads[c.road];
      const crowd = router.occupancy[to.id];
      return (c.length + to.length * (1 + 4 * crowd * crowd)) / to.speed + (graph.junctions[graph.roads[from].to].signalled ? 7 : 0) +
        (c.turn === Turn.LEFT ? 5 : c.turn === Turn.RIGHT ? 1.5 : 0);
    };
    for (let trial = 0; trial < 60; trial++) {
      for (let r = 0; r < graph.roads.length; r++) router.occupancy[r] = rng.next() ** 3;
      for (const s of graph.segments) graph.setObstacles(s.id, []);
      for (let k = 0; k < trial / 4; k++) graph.setObstacles(rng.int(0, graph.segments.length - 1), [5]);
      const from = rng.int(0, graph.roads.length - 1);
      const goal = rng.int(0, graph.roads.length - 1);
      if (from === goal) continue;
      const cost = new Float64Array(graph.roads.length).fill(Infinity);
      cost[from] = 0;
      const turns = graph.segments.filter((c) =>
        c.kind === SegmentKind.CONNECTOR && !graph.closed[c.id] && !graph.closed[c.next[0]] &&
        (!graph.closed[c.prev[0]] || graph.segments[c.prev[0]].road === from));
      for (let pass = 0; pass < graph.roads.length; pass++) {
        for (const c of turns) {
          const a = graph.segments[c.prev[0]].road;
          cost[c.road] = Math.min(cost[c.road], cost[a] + step(a, c));
        }
      }
      const route = router.route(from, goal);
      if (route === null) {
        expect(cost[goal]).toBe(Infinity);
        continue;
      }
      let sum = 0;
      for (let k = 1; k < route.length; k++) {
        const options = turns.filter((c) => c.road === route[k] && graph.segments[c.prev[0]].road === route[k - 1]);
        expect(options.length).toBeGreaterThan(0);
        sum += Math.min(...options.map((c) => step(route[k - 1], c)));
      }
      expect(sum).toBeCloseTo(cost[goal], 6);
    }
  });
});

describe('Traffic', () => {
  // Mandatory proof of phase 2.
  it('50 vehicles, 5 000 ticks: no overlap, no gridlock, nobody runs a red light', () => {
    const rig = new TrafficRig(streetGrid(3, 3), 11);
    const { graph, traffic } = rig;
    const { vehicle: v } = rig.c;
    expect(traffic.populate(50, 0)).toBe(50);
    const { indices } = traffic.vehicles.refresh();
    const crossed = new Map<number, number>();
    const front = new Map<number, { lane: number; s: number }>();
    let lateCrossings = 0;
    for (let k = 0; k < 5000; k++) {
      rig.step();
      expect(rig.overlaps()).toEqual([]);
      for (let q = 0; q < 50; q++) {
        const i = indices[q];
        const on = graph.segments[v.seg[i]];
        expect(v.v[i]).toBeGreaterThanOrEqual(0);
        expect(v.v[i]).toBeLessThan(on.speed * 1.35 + 0.1);
        expect(v.stopT[i]).toBeLessThan((2 * CYCLE_TICKS) / 60);
        if (on.kind !== SegmentKind.LANE) continue;
        const s = v.s[i] + VEHICLES[v.kind[i]].length / 2;
        const before = front.get(i);
        if (before && before.lane === on.id && before.s < on.length && s >= on.length) {
          crossed.set(i, (crossed.get(i) ?? 0) + 1);
          if (k > 2500) lateCrossings++;
          expect(traffic.lights.light(on.junction, graph.roads[on.road].dir, k)).not.toBe(Light.RED);
        }
        front.set(i, { lane: on.id, s });
      }
    }
    expect(rig.events.written).toBe(0);
    expect(crossed.size).toBe(50);
    // Still flowing at the end: a jam that builds up slowly would show here.
    expect(lateCrossings).toBeGreaterThan(50);
  });

  it('follows the lanes within centimetres while steering through real bicycle kinematics', () => {
    const rig = new TrafficRig(streetGrid(4, 4, 80, everySecond), 5);
    const { vehicle: v, transform: t } = rig.c;
    rig.traffic.populate(60, 0);
    const p = point();
    let changes = 0;
    for (let k = 0; k < 2500; k++) {
      const { indices, count } = rig.traffic.vehicles.refresh();
      const before = Array.from(indices.subarray(0, count), (i) => [t.px[i], t.pz[i], v.yaw[i]]);
      rig.step();
      for (let q = 0; q < count; q++) {
        const i = indices[q];
        // No teleporting: displacement equals speed, and the heading changes no faster than the wheels allow.
        expect(Math.hypot(t.px[i] - before[q][0], t.pz[i] - before[q][1])).toBeCloseTo(v.v[i] * FIXED_DT, 9);
        const spec = VEHICLES[v.kind[i]];
        const limit = (2 * v.v[i] * Math.sin(Math.atan(0.5 * Math.tan(spec.maxSteer)))) / spec.wheelbase;
        expect(Math.abs(v.yaw[i] - before[q][2])).toBeLessThanOrEqual(limit * FIXED_DT + 1e-12);
        if (v.lcFrom[i] >= 0) {
          changes++;
          continue;
        }
        rig.graph.segments[v.seg[i]].sample(v.s[i], p);
        expect(Math.abs((t.px[i] - p.x) * p.tz - (t.pz[i] - p.z) * p.tx)).toBeLessThan(0.06);
      }
    }
    expect(changes).toBeGreaterThan(500);
    expect(rig.events.written).toBe(0);
  });

  it('shows drones the vehicles where they are and as fast as they are', () => {
    const rig = new TrafficRig(streetGrid(3, 3), 4);
    const { traffic } = rig;
    for (let k = 0; k < 300; k++) {
      traffic.populate(1, rig.tick);
      rig.step();
    }
    const { transform: t, vehicle: v } = rig.c;
    const box = new OBB();
    const center = new Vec3();
    const speed = new Vec3();
    const corner = new Vec3();
    expect(traffic.count).toBeGreaterThan(30);
    const before = Array.from({ length: traffic.count }, (_, k) => {
      const i = traffic.entity(k);
      traffic.load(k, box, speed);
      return { i, x: t.px[i], z: t.pz[i], vx: speed.x, vz: speed.z };
    });
    rig.step();
    for (const { i, x, z, vx, vz } of before) {
      // In a bend the centre also moves sideways, by at most the yaw rate times its distance from the rear axle.
      expect(Math.hypot(t.px[i] - x - vx / 60, t.pz[i] - z - vz / 60)).toBeLessThan(0.02);
    }
    for (let k = 0; k < traffic.count; k++) {
      const spec = VEHICLES[v.kind[traffic.entity(k)]];
      traffic.position(k, center);
      traffic.load(k, box, speed);
      expect([box.half.x * 2, box.half.y * 2, box.half.z * 2]).toEqual([spec.width, spec.height, spec.length]);
      expect(box.center.y - box.half.y).toBeCloseTo(0, 9);
      for (let c = 0; c < 8; c++) {
        corner.set(c & 1 ? box.half.x : -box.half.x, c & 2 ? box.half.y : -box.half.y, c & 4 ? box.half.z : -box.half.z);
        // The broad phase only looks at vehicles whose sphere is near.
        expect(corner.length() + box.center.distanceTo(center)).toBeLessThanOrEqual(traffic.radius(k));
      }
    }
  });

  it('is deterministic and continues identically from a saved world', () => {
    const make = (): TrafficRig => new TrafficRig(streetGrid(3, 4, 75, everySecond), 9);
    const a = make();
    const b = make();
    a.traffic.populate(40, 0);
    b.traffic.populate(40, 0);
    for (let k = 0; k < 900; k++) {
      a.step();
      b.step();
    }
    expect(a.world.hash()).toBe(b.world.hash());
    const c = make();
    c.world.deserialize(JSON.parse(JSON.stringify(a.world.serialize())) as ReturnType<typeof a.world.serialize>);
    c.tick = a.tick;
    expect(c.world.hash()).toBe(a.world.hash());
    expect(c.traffic.populate(3, c.tick)).toBe(a.traffic.populate(3, a.tick));
    for (let k = 0; k < 900; k++) {
      a.step();
      c.step();
    }
    expect(c.world.hash()).toBe(a.world.hash());
  });
});
