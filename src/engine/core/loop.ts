import { clamp } from './math/scalar';

export const FIXED_DT = 1 / 60;
export const MAX_FRAME_DELTA = 0.1;
export const TIME_SCALES = [0.25, 0.5, 1, 2, 4] as const;

/**
 * Accumulator loop. Wall time only decides how many ticks run, never what a tick does, so results depend on the tick
 * count alone. Ticks that do not fit into the frame are dropped and accounted for: the simulation runs slower than
 * real time instead of spiralling.
 */
export class FixedTimestepLoop {
  timeScale = 1;
  paused = false;
  /** Blend factor between the previous and the current tick, in [0, 1]. */
  alpha = 1;
  /** Simulated seconds discarded because a frame could not afford them. */
  droppedTime = 0;
  private accumulator = 0;

  /**
   * @param step     runs exactly one tick
   * @param clock    monotonic milliseconds, used only to respect `budgetMs`
   * @param budgetMs wall time one frame may spend on ticks (at least one due tick always runs)
   */
  constructor(
    private readonly step: () => void,
    private readonly clock: (() => number) | null = null,
    private readonly budgetMs = 14,
  ) {}

  /** Feeds the elapsed wall time of a frame and returns the number of ticks that ran. */
  advance(realDelta: number): number {
    if (this.paused || this.timeScale <= 0) return 0;
    const dt = realDelta > 0 ? Math.min(realDelta, MAX_FRAME_DELTA) : 0;
    this.accumulator += dt * this.timeScale;
    const start = this.clock ? this.clock() : 0;
    let steps = 0;
    // The epsilon keeps 1/60 + 1/60 + … from missing a tick through rounding.
    while (this.accumulator >= FIXED_DT - 1e-9) {
      if (steps > 0 && this.clock && this.clock() - start > this.budgetMs) {
        const surplus = Math.floor((this.accumulator + 1e-9) / FIXED_DT) * FIXED_DT;
        this.accumulator -= surplus;
        this.droppedTime += surplus;
        break;
      }
      this.step();
      this.accumulator -= FIXED_DT;
      steps++;
    }
    this.accumulator = Math.max(0, this.accumulator);
    this.alpha = clamp(this.accumulator / FIXED_DT, 0, 1);
    return steps;
  }

  /** Runs one tick while paused and shows its result. Resuming afterwards continues without a visual jump. */
  stepOnce(): void {
    this.step();
    this.accumulator = FIXED_DT * (1 - 1e-6);
    this.alpha = 1;
  }

  reset(): void {
    this.accumulator = 0;
    this.alpha = 1;
    this.droppedTime = 0;
  }
}
