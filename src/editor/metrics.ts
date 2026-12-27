import type { Engine } from '../engine/engine';
import { EventType } from '../engine/core/events';
import { Vec3 } from '../engine/core/math';
import { setPoint } from './entities';

/** Frames that the charts show. */
export const SAMPLES = 480;
/** Frames over which hits and near misses are added up. */
const WINDOW = 60;
/** Frames without a frame time after a load or a hidden tab: their gap to the frame before says nothing about the speed. */
const SETTLE = 3;

export const SERIES = ['frame', 'tick', 'calls', 'triangles', 'hits', 'misses', 'error', 'altitude', 'target'] as const;
export type SeriesName = (typeof SERIES)[number];

export interface Summary {
  readonly now: number;
  readonly min: number;
  readonly mean: number;
  readonly max: number;
}

/** Measurements of the last frames in rings. NaN marks a frame without a value. */
export class Metrics {
  readonly series: Readonly<Record<SeriesName, Float32Array>>;
  /** Frames recorded so far; the newest is in slot `(written − 1) % SAMPLES`. */
  written = 0;
  private drone = -1;
  private skipped = SETTLE;
  private readonly contacts = new Int32Array(SAMPLES);
  private readonly passes = new Int32Array(SAMPLES);

  constructor() {
    this.series = Object.fromEntries(SERIES.map((k) => [k, new Float32Array(SAMPLES).fill(NaN)])) as Record<SeriesName, Float32Array>;
  }

  record(engine: Engine): void {
    const { sim, timing, view } = engine;
    const { series: s } = this;
    const k = this.written++ % SAMPLES;
    s.frame[k] = this.skipped > 0 ? NaN : timing.frame;
    if (this.skipped > 0) this.skipped--;
    s.tick[k] = timing.ticks > 0 ? timing.simulation / timing.ticks : NaN;
    s.calls[k] = view.stats.calls;
    s.triangles[k] = view.stats.triangles;

    const { totals } = sim.events;
    this.contacts[k] = totals[EventType.DRONE_STATIC] + totals[EventType.DRONE_DRONE] + totals[EventType.DRONE_VEHICLE] + totals[EventType.VEHICLE_VEHICLE] + totals[EventType.VEHICLE_STATIC];
    this.passes[k] = totals[EventType.NEAR_MISS];
    const before = this.written > WINDOW ? (k - WINDOW + SAMPLES) % SAMPLES : 0;
    s.hits[k] = this.contacts[k] - this.contacts[before];
    s.misses[k] = this.passes[k] - this.passes[before];

    const i = engine.selectedDrone;
    if (i !== this.drone) {
      this.drone = i;
      s.error.fill(NaN);
      s.altitude.fill(NaN);
      s.target.fill(NaN);
    }
    if (i < 0) return;
    const { transform: t } = sim.c;
    setPoint(sim, i, P);
    s.error[k] = Math.hypot(P.x - t.px[i], P.y - t.py[i], P.z - t.pz[i]);
    s.altitude[k] = t.py[i];
    s.target[k] = P.y;
  }

  /** Value `age` frames ago. */
  at(name: SeriesName, age: number): number {
    return age >= Math.min(this.written, SAMPLES) ? NaN : this.series[name][(this.written - 1 - age) % SAMPLES];
  }

  summary(name: SeriesName): Summary {
    let [min, max, sum, n] = [Infinity, -Infinity, 0, 0];
    for (const v of this.series[name]) {
      if (Number.isNaN(v)) continue;
      min = Math.min(min, v);
      max = Math.max(max, v);
      sum += v;
      n++;
    }
    return n === 0 ? { now: NaN, min: NaN, mean: NaN, max: NaN } : { now: this.at(name, 0), min, mean: sum / n, max };
  }

  /** The next frames follow a break. */
  resume(): void {
    this.skipped = SETTLE;
  }

  clear(): void {
    this.resume();
    this.written = 0;
    this.drone = -1;
    for (const s of Object.values(this.series)) s.fill(NaN);
  }
}

const P = new Vec3();
