import { FixedTimestepLoop, FIXED_DT } from './core/loop';
import type { CameraMode } from './renderer/cameraRigs';
import { CameraInput, CameraRigs } from './renderer/cameraRigs';
import { CityRenderer } from './renderer/cityRenderer';
import { ResolutionGovernor } from './renderer/resolution';
import type { SimulationOptions } from './simulation';
import { Simulation } from './simulation';

/** Most pixels in a picture; beyond that the extra ones cost more than they show. */
const MAX_PIXELS = 2560 * 1440;

/** Runs a simulation in front of a canvas: ticks at a fixed rate, pictures at the rate of the display. */
export class Engine {
  sim: Simulation;
  readonly view: CityRenderer;
  readonly rigs = new CameraRigs();
  readonly input = new CameraInput();
  readonly loop = new FixedTimestepLoop(() => this.sim.step(), () => performance.now());
  /** Milliseconds of the last frame: between two pictures, ticks, and issuing the drawing. */
  readonly timing = { frame: 0, simulation: 0, render: 0, ticks: 0 };
  /** Called when the camera of the next picture is known, and after every picture. */
  onDraw: (() => void) | null = null;
  onFrame: (() => void) | null = null;

  /** Entity index of the drone that the editor has selected, or -1. */
  selectedDrone = -1;

  readonly resolution = new ResolutionGovernor();
  private request = 0;
  private last = 0;
  private shownTick = 0;
  private readonly observer: ResizeObserver;

  constructor(private readonly canvas: HTMLCanvasElement, options: SimulationOptions = {}) {
    this.sim = new Simulation({ ...options, clock: () => performance.now() });
    this.view = new CityRenderer(canvas);
    this.view.show(this.sim);
    this.observer = new ResizeObserver(() => {
      this.resolution.reset();
      this.resize();
    });
    canvas.addEventListener('webglcontextrestored', this.restored);
    this.observer.observe(canvas);
    this.resize();
  }

  start(): void {
    if (this.request !== 0) return;
    this.last = performance.now();
    this.request = requestAnimationFrame(this.frame);
  }

  stop(): void {
    cancelAnimationFrame(this.request);
    this.request = 0;
  }

  /** Exchanges the simulation. The camera stays as it is, unless it would look at the sea around a smaller city. */
  load(sim: Simulation): void {
    this.view.show(null);
    this.sim = sim;
    this.view.show(sim);
    this.loop.reset();
    this.shownTick = sim.tick;
    this.rigs.subject = this.selectedDrone = -1;
    const { target } = this.rigs;
    if (Math.abs(target.x) < sim.city.halfX && Math.abs(target.z) < sim.city.halfZ) return;
    this.rigs.lookAt(0, 20, 0, 420);
    this.rigs.snap();
  }

  setCamera(mode: CameraMode): void {
    this.rigs.setMode(mode, this.sim);
  }

  private readonly frame = (now: number): void => {
    this.request = requestAnimationFrame(this.frame);
    const delta = Math.min(0.25, Math.max(0, (now - this.last) / 1000));
    const real = now - this.last;
    this.last = now;
    this.timing.frame = real;
    this.advance(delta);
    if (this.resolution.sample(real, this.timing.simulation + this.timing.render)) this.resize();
  };

  private readonly restored = (): void => this.view.restore();

  /** One picture, `delta` real seconds after the last one. */
  advance(delta: number): void {
    const { timing, loop } = this;
    const t0 = performance.now();
    timing.ticks = loop.advance(delta);
    const t1 = performance.now();
    this.draw(delta);
    const t2 = performance.now();
    timing.simulation = t1 - t0;
    timing.render = t2 - t1;
    this.onFrame?.();
  }

  private draw(delta: number): void {
    const { sim, loop, view, rigs } = this;
    const focus = rigs.update(delta, this.input, sim, loop.alpha);
    if (view.fleet) view.fleet.hidden = rigs.mode === 'fpv' ? rigs.subject : -1;
    rigs.focus(view.focus);
    view.subject = this.selectedDrone >= 0 ? this.selectedDrone : rigs.subject;
    this.onDraw?.();
    const elapsed = Math.max(0, sim.tick - this.shownTick) * FIXED_DT;
    this.shownTick = sim.tick;
    view.render(rigs.camera, loop.alpha, elapsed, delta, focus);
  }

  private resize(): void {
    const { canvas, view, rigs } = this;
    const w = Math.max(1, canvas.clientWidth);
    const h = Math.max(1, canvas.clientHeight);
    const ratio = Math.min(window.devicePixelRatio, 2, Math.sqrt(MAX_PIXELS / (w * h))) * this.resolution.scale;
    view.resize(w, h, ratio);
    rigs.camera.aspect = w / h;
  }

  dispose(): void {
    this.stop();
    this.observer.disconnect();
    this.canvas.removeEventListener('webglcontextrestored', this.restored);
    this.view.dispose();
  }
}
