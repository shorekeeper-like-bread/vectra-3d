import type { Components } from '../../src/engine/components';
import { defineComponents } from '../../src/engine/components';
import { indexOf, NULL_ENTITY, World } from '../../src/engine/core/ecs/world';
import { EventRing } from '../../src/engine/core/events';
import { TrafficSystem } from '../../src/engine/ai/trafficSystem';
import { VEHICLES } from '../../src/engine/physics/vehiclePhysics';
import type { StreetGrid } from '../../src/engine/procedural/roadGraph';
import { RoadGraph, SegmentKind } from '../../src/engine/procedural/roadGraph';

/** Streets every `pitch` metres; `arterial(k)` says which have two lanes per direction. */
export function streetGrid(nx: number, nz: number, pitch = 70, arterial: (k: number) => boolean = () => false): StreetGrid {
  const line = (n: number): number[] => Array.from({ length: n }, (_, k) => k * pitch);
  const lanes = (n: number): number[] => Array.from({ length: n }, (_, k) => (arterial(k) ? 2 : 1));
  return { xs: line(nx), zs: line(nz), lanesAtX: lanes(nx), lanesAtZ: lanes(nz) };
}

/** Roads and vehicles without a city, plus brute-force measurements that do not trust the traffic system's own lists. */
export class TrafficRig {
  readonly world = new World(256);
  readonly c: Components = defineComponents(this.world);
  readonly events = new EventRing();
  readonly graph: RoadGraph;
  readonly traffic: TrafficSystem;
  tick = 0;

  constructor(grid: StreetGrid, seed = 1) {
    this.graph = new RoadGraph(grid);
    this.traffic = new TrafficSystem(this.world, this.c, this.graph, this.events, seed);
  }

  step(): void {
    this.traffic.step(this.tick++);
  }

  /** Adds a vehicle that will follow `roads`, the first of which it is on. Returns its entity index. */
  place(kind: number, lane: number, at: number, speed: number, roads: readonly number[]): number {
    const e = this.traffic.spawn(kind, lane, at, speed, this.tick);
    if (e === NULL_ENTITY) throw new Error(`No room for a vehicle at ${at} m of lane ${lane}`);
    const i = indexOf(e);
    this.c.route.set(i, roads);
    const turn = this.graph.connectorTo(lane, roads[1]);
    this.c.vehicle.next[i] = turn >= 0 ? turn : this.graph.segments[lane].next[0];
    return i;
  }

  /** Arc length at which a vehicle stands at the stop line of a lane. */
  atLine(kind: number, lane: number): number {
    return this.graph.segments[lane].length - VEHICLES[kind].length / 2 - 1;
  }

  /**
   * Metres by which the vehicles on a lane, or on their way to it, need more room than it has when they all queue up.
   * Anything above 0 means that somebody could get stuck inside a junction.
   */
  overbooked(): number {
    const { segments } = this.graph;
    const { vehicle: v } = this.c;
    const { indices, count } = this.traffic.vehicles;
    const used = new Map<number, number>();
    for (let q = 0; q < count; q++) {
      const i = indices[q];
      const on = segments[v.seg[i]];
      const lanes = on.kind === SegmentKind.CONNECTOR ? [on.next[0]] : [on.id, v.lcFrom[i]];
      if (v.resv[i] === v.next[i]) lanes.push(segments[v.next[i]].next[0]);
      for (const lane of lanes) used.set(lane, (used.get(lane) ?? 0) + VEHICLES[v.kind[i]].length + 2.5);
    }
    let worst = 0;
    for (const [lane, metres] of used) if (lane >= 0) worst = Math.max(worst, metres - (segments[lane].length - 3));
    return worst;
  }

  /** Pairs of vehicles whose ground rectangles overlap, by brute force with corner projection on all four axes. */
  overlaps(): [number, number][] {
    const { transform: t, vehicle: a } = this.c;
    const { indices, count } = this.traffic.vehicles.refresh();
    const corners = Array.from(indices.subarray(0, count), (i) => {
      const { length, width } = VEHICLES[a.kind[i]];
      const sin = Math.sin(a.yaw[i]);
      const cos = Math.cos(a.yaw[i]);
      return [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(([l, w]) => [
        t.px[i] + (sin * l * length + cos * w * width) / 2,
        t.pz[i] + (cos * l * length - sin * w * width) / 2,
      ]);
    });
    const out: [number, number][] = [];
    for (let p = 0; p < count; p++) {
      for (let q = p + 1; q < count; q++) {
        if (Math.hypot(t.px[indices[p]] - t.px[indices[q]], t.pz[indices[p]] - t.pz[indices[q]]) > 9) continue;
        const separated = [a.yaw[indices[p]], a.yaw[indices[q]]].some((yaw) =>
          [[Math.sin(yaw), Math.cos(yaw)], [Math.cos(yaw), -Math.sin(yaw)]].some(([ax, az]) => {
            const on = (set: number[][]): number[] => set.map(([x, z]) => x * ax + z * az);
            const A = on(corners[p]);
            const B = on(corners[q]);
            return Math.max(...A) < Math.min(...B) || Math.max(...B) < Math.min(...A);
          }),
        );
        if (!separated) out.push([indices[p], indices[q]]);
      }
    }
    return out;
  }
}
