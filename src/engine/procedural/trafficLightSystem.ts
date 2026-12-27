import { FIXED_DT } from '../core/loop';
import type { RoadGraph } from './roadGraph';
import { Turn } from './roadGraph';

export const Light = { GREEN: 0, YELLOW: 1, RED: 2 } as const;
export type Light = (typeof Light)[keyof typeof Light];

/** Phase durations in seconds: green → yellow → all-red, then the crossing direction. */
export const SIGNAL_TIMING = { green: 11, yellow: 3, allRed: 1.5 } as const;

export const GREEN_TICKS = Math.round(SIGNAL_TIMING.green / FIXED_DT);
export const YELLOW_TICKS = Math.round(SIGNAL_TIMING.yellow / FIXED_DT);
export const HALF_CYCLE = GREEN_TICKS + YELLOW_TICKS + Math.round(SIGNAL_TIMING.allRed / FIXED_DT);
export const CYCLE_TICKS = 2 * HALF_CYCLE;
/** Speed for which the green waves along +X and +Z are timed. */
const WAVE_SPEED = 10;

/** Fixed-time signals. The state is a pure function of the tick, so there is nothing to save, restore or desynchronise. */
export class TrafficLightSystem {
  /** Tick within the cycle at which each junction turns green for the Z axis. */
  readonly offset: Int32Array;

  constructor(private readonly graph: RoadGraph) {
    const { junctions } = graph;
    this.offset = new Int32Array(junctions.length);
    const x0 = junctions.length > 0 ? junctions[0].x : 0;
    const z0 = junctions.length > 0 ? junctions[0].z : 0;
    for (const j of junctions) {
      this.offset[j.id] = Math.round((j.x - x0 + j.z - z0) / WAVE_SPEED / FIXED_DT) % CYCLE_TICKS;
    }
  }

  /** Light for traffic along Z (`axis` 0) or along X (`axis` 1). Junctions without signals are always green. */
  light(junction: number, axis: number, tick: number): Light {
    if (!this.graph.junctions[junction].signalled) return Light.GREEN;
    const t = this.phase(junction, axis, tick);
    return t < GREEN_TICKS ? Light.GREEN : t < GREEN_TICKS + YELLOW_TICKS ? Light.YELLOW : Light.RED;
  }

  /** Seconds until the light of that axis changes. */
  remaining(junction: number, axis: number, tick: number): number {
    if (!this.graph.junctions[junction].signalled) return Infinity;
    const t = this.phase(junction, axis, tick);
    const end = t < GREEN_TICKS ? GREEN_TICKS : t < GREEN_TICKS + YELLOW_TICKS ? GREEN_TICKS + YELLOW_TICKS : CYCLE_TICKS;
    return (end - t) * FIXED_DT;
  }

  /** Ticks since that axis last turned green; +∞ at junctions without signals. */
  sinceGreen(junction: number, axis: number, tick: number): number {
    return this.graph.junctions[junction].signalled ? this.phase(junction, axis, tick) : Infinity;
  }

  private phase(junction: number, axis: number, tick: number): number {
    return (tick - this.offset[junction] + CYCLE_TICKS + (axis % 2) * HALF_CYCLE) % CYCLE_TICKS;
  }
}

/** Lane length that must stay empty behind the last waiting vehicle so that its tail is out of the junction. */
const STORAGE_MARGIN = 3;
/**
 * Seconds by which a left turn queues behind the traffic it has to yield to. It also may leave on yellow, when nobody else
 * is let in any more, so at least one left turn per approach gets through in every cycle.
 */
const LEFT_TURN_HANDICAP = 4;

/**
 * Arbitrates junctions. Each tick the traffic system reports which connectors are occupied and which are requested;
 * a request is granted only if nothing on a conflicting connector can touch it and no older conflicting request is ready
 * to go. Vehicles may only ask if the lane behind the junction has room, so whoever is inside can always leave.
 */
export class IntersectionControl {
  /** Room taken per lane in metres: vehicles on it and vehicles heading for it. Filled by the caller every tick. */
  readonly load: Float64Array;
  /** Room per lane in metres. */
  readonly storage: Float64Array;
  /** Arc length of the rearmost vehicle holding each connector, +∞ when free. */
  private readonly rearmost: Float64Array;
  private readonly held: Int32Array;
  private heldCount = 0;
  /** Bit set per junction of connectors claimed by older requests that are still waiting for a gap. */
  private readonly claims: Int32Array;

  private count = 0;
  private vehicle = new Int32Array(64);
  private connector = new Int32Array(64);
  private priority = new Float64Array(64);
  private order = new Int32Array(64);

  constructor(private readonly graph: RoadGraph) {
    this.load = new Float64Array(graph.segments.length);
    this.storage = Float64Array.from(graph.segments, (s) => s.length - STORAGE_MARGIN);
    this.rearmost = new Float64Array(graph.segments.length).fill(Infinity);
    this.held = new Int32Array(graph.segments.length);
    this.claims = new Int32Array(graph.junctions.length);
  }

  begin(): void {
    for (let i = 0; i < this.heldCount; i++) this.rearmost[this.held[i]] = Infinity;
    this.heldCount = 0;
    this.count = 0;
    this.load.fill(0);
  }

  /** A vehicle owns `connector`; its centre is at arc length `s` there (negative before the stop line). */
  hold(connector: number, s: number): void {
    if (this.rearmost[connector] === Infinity) this.held[this.heldCount++] = connector;
    if (s < this.rearmost[connector]) this.rearmost[connector] = s;
  }

  /**
   * A vehicle at the head of its lane, facing a light that lets it go and an exit lane with room, wants to enter
   * `connector`. It could have gone since tick `since` if the junction had been empty.
   */
  request(vehicle: number, connector: number, since: number): void {
    if (this.count === this.vehicle.length) this.grow();
    const i = this.count++;
    this.vehicle[i] = vehicle;
    this.connector[i] = connector;
    const left = this.graph.segments[connector].turn === Turn.LEFT;
    this.priority[i] = since + (left ? LEFT_TURN_HANDICAP / FIXED_DT : 0);
  }

  /** Decides every request, oldest first. `granted(vehicle)` is called for those that may go. */
  resolve(granted: (vehicle: number) => void): void {
    const { order, priority, vehicle, count, claims, rearmost } = this;
    const { segments } = this.graph;
    for (let i = 0; i < count; i++) {
      let j = i - 1;
      while (j >= 0 && before(priority[i], vehicle[i], priority[order[j]], vehicle[order[j]])) {
        order[j + 1] = order[j];
        j--;
      }
      order[j + 1] = i;
    }
    claims.fill(0);
    for (let k = 0; k < count; k++) {
      const i = order[k];
      const c = this.connector[i];
      const seg = segments[c];
      let free = (claims[seg.junction] & seg.conflictMask) === 0;
      for (let n = 0; free && n < seg.conflicts.length; n++) {
        if (rearmost[seg.conflicts[n]] < seg.clearAt[n]) free = false;
      }
      if (!free) {
        claims[seg.junction] |= 1 << seg.index;
        continue;
      }
      this.hold(c, -1e9);
      granted(vehicle[i]);
    }
  }

  private grow(): void {
    const n = this.vehicle.length * 2;
    const i32 = (a: Int32Array): Int32Array<ArrayBuffer> => {
      const b = new Int32Array(n);
      b.set(a);
      return b;
    };
    const { priority } = this;
    this.vehicle = i32(this.vehicle);
    this.connector = i32(this.connector);
    this.order = i32(this.order);
    this.priority = new Float64Array(n);
    this.priority.set(priority);
  }
}

function before(pa: number, a: number, pb: number, b: number): boolean {
  return pa < pb || (pa === pb && a < b);
}
