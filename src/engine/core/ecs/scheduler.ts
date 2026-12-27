/** Execution order inside one tick. It is the only ordering mechanism, so it is also the determinism contract. */
export const STAGES = ['INPUT_AI', 'CONTROL', 'PHYSICS', 'NAVIGATION', 'RENDER_SYNC', 'TELEMETRY'] as const;
export type Stage = (typeof STAGES)[number];

export interface System {
  readonly name: string;
  readonly stage: Stage;
  run(dt: number, tick: number): void;
}

/** Runs systems stage by stage, in insertion order inside a stage. */
export class Scheduler {
  private readonly systems: System[] = [];
  /** Smoothed milliseconds per system, parallel to `names`. Stays zero without a clock. */
  readonly timings: number[] = [];
  readonly names: string[] = [];

  /** @param clock optional monotonic milliseconds; measurements never feed back into the simulation */
  constructor(private readonly clock: (() => number) | null = null) {}

  add(system: System): this {
    const rank = STAGES.indexOf(system.stage);
    let at = this.systems.length;
    while (at > 0 && STAGES.indexOf((this.systems[at - 1]).stage) > rank) at--;
    this.systems.splice(at, 0, system);
    this.names.splice(at, 0, system.name);
    this.timings.splice(at, 0, 0);
    return this;
  }

  run(dt: number, tick: number): void {
    const { systems, timings, clock } = this;
    if (clock === null) {
      for (let i = 0; i < systems.length; i++) (systems[i]).run(dt, tick);
      return;
    }
    let t = clock();
    for (let i = 0; i < systems.length; i++) {
      (systems[i]).run(dt, tick);
      const now = clock();
      timings[i] = (timings[i]) * 0.95 + (now - t) * 0.05;
      t = now;
    }
  }
}
