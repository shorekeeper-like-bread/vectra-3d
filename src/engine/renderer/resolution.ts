/** Shares of the full resolution that are tried one after another while the graphics card cannot keep up. */
const LEVELS = [1, 0.8, 0.65, 0.5] as const;
/** Pictures over which the time is averaged. */
const WINDOW = 45;
/** Mean milliseconds per picture from which on a smaller picture is worth it: below 42 FPS. */
const SLOW = 24;
/** Pauses longer than this come from the browser (hidden tab, dialog, new city), not from the graphics card. */
const PAUSE = 240;

/** Lowers the resolution where the graphics card is the bottleneck. Never raises it on its own, so it cannot swing. */
export class ResolutionGovernor {
  private level = 0;
  private frames = 0;
  private total = 0;
  private busy = 0;

  get scale(): number {
    return LEVELS[this.level];
  }

  /**
   * @param frame milliseconds since the last picture
   * @param cpu   milliseconds of them that the main thread was at work
   * @returns true if the resolution has to change
   */
  sample(frame: number, cpu: number): boolean {
    if (frame > PAUSE) {
      this.frames = this.total = this.busy = 0;
      return false;
    }
    this.total += frame;
    this.busy += cpu;
    if (++this.frames < WINDOW) return false;
    const mean = this.total / WINDOW;
    const load = this.busy / WINDOW;
    this.frames = this.total = this.busy = 0;
    // Fewer pixels do not help if it is the simulation that takes the time.
    if (mean < SLOW || load > mean * 0.6 || this.level === LEVELS.length - 1) return false;
    this.level++;
    return true;
  }

  /** Starts again at full resolution, for example because the window has changed. */
  reset(): void {
    this.level = this.frames = this.total = this.busy = 0;
  }
}
