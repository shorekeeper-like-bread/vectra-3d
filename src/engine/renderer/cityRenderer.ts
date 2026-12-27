import type { PerspectiveCamera } from 'three';
import { WebGLRenderer } from 'three';
import { FIXED_DT } from '../core/loop';
import { Vec3 } from '../core/math';
import { clamp, lerp } from '../core/math/scalar';
import { SOLID } from '../physics/staticWorld';
import type { Simulation } from '../simulation';
import { Atmosphere } from './atmosphere';
import { CityLayers } from './cityLayers';
import { CityMaps } from './cityMaps';
import { Daylight } from './daylight';
import type { DebugLayer } from './debugVisualizer';
import { DEBUG_LAYERS, DebugVisualizer } from './debugVisualizer';
import { FleetLayer } from './fleetLayer';
import { FullscreenPass } from './fullscreen';
import { Materials } from './materials';
import { RenderPipeline } from './renderPipeline';
import { ShadowCascades } from './shadowCascades';
import { SharedUniforms } from './shared';
import { Sky } from './skyShader';
import { Order, Stage } from './stage';

/** What the last frame cost on the graphics card. */
export interface RenderStats {
  calls: number;
  triangles: number;
  geometries: number;
  textures: number;
  programs: number;
}

/** Points of the view at which the distance to the nearest building is measured. */
const PROBES = [[0, 0], [-0.7, -0.6], [0.7, -0.6], [-0.7, 0.5], [0.7, 0.5], [0, -0.9]] as const;
/** Seconds in which the weather changes. */
const WEATHER_TIME = 2.5;
const FAR = 30000;

/** Draws a simulation. One of these lives as long as its canvas; the city in it can be exchanged. */
export class CityRenderer {
  readonly renderer: WebGLRenderer;
  readonly shared = new SharedUniforms();
  readonly stage = new Stage();
  readonly materials = new Materials(this.shared);
  readonly pipeline: RenderPipeline;
  readonly daylight: Daylight;
  readonly sky: Sky;
  readonly stats: RenderStats = { calls: 0, triangles: 0, geometries: 0, textures: 0, programs: 0 };
  /** Which debug views are switched on. */
  readonly debug = Object.fromEntries(DEBUG_LAYERS.map((l) => [l, false])) as Record<DebugLayer, boolean>;
  /** Point around which the dense debug views are drawn, and the drone that they are about. */
  readonly focus = new Vec3();
  subject = -1;
  fleet: FleetLayer | null = null;
  private overlay: DebugVisualizer | null = null;
  private city: CityLayers | null = null;
  private sim: Simulation | null = null;
  private readonly pass = new FullscreenPass();
  private readonly shadows = new ShadowCascades(this.shared);
  private readonly maps = new CityMaps(this.shared, this.pass);
  /** 0 clear, 1 raining. */
  private weather = 0;
  private wet = 0;

  constructor(canvas: HTMLCanvasElement, samples = 4) {
    this.renderer = new WebGLRenderer({ canvas, antialias: false, alpha: false, stencil: false, depth: false, powerPreference: 'high-performance' });
    const r = this.renderer;
    r.autoClear = false;
    r.info.autoReset = false;
    r.shadowMap.enabled = false;
    const air = new Atmosphere();
    this.daylight = new Daylight(air);
    this.sky = new Sky(this.shared, air, this.pass);
    this.pipeline = new RenderPipeline(this.shared, this.pass, samples);
    this.stage.main.add(this.sky.dome);
    const mirrored = this.sky.dome.clone();
    mirrored.renderOrder = Order.SKY;
    this.stage.mirror.add(mirrored);
  }

  /** Shows another simulation, or none. Everything that belonged to the previous one is freed. */
  show(sim: Simulation | null): void {
    this.fleet?.dispose();
    this.city?.dispose();
    this.overlay?.dispose();
    this.fleet = this.city = this.overlay = null;
    this.sim = sim;
    if (!sim) return;
    this.city = new CityLayers(sim, this.stage, this.materials, this.maps, this.renderer);
    this.fleet = new FleetLayer(sim, this.stage, this.materials);
    this.overlay = new DebugVisualizer(sim, this.stage, this.materials, this.debug);
    this.pipeline.cut();
    this.weather = this.wet = sim.environment.rain ? 1 : 0;
  }

  /** Draws again what is kept between frames, after the browser has taken the graphics context away and given it back. */
  restore(): void {
    this.sky.invalidate();
    this.show(this.sim);
  }

  resize(width: number, height: number, pixelRatio: number): void {
    this.renderer.setPixelRatio(pixelRatio);
    this.renderer.setSize(width, height, false);
    this.pipeline.resize(Math.floor(width * pixelRatio), Math.floor(height * pixelRatio));
  }

  /**
   * @param alpha   blend factor between the last two ticks
   * @param elapsed simulated seconds since the last frame
   * @param delta   real seconds since the last frame
   * @param focus   distance to what the camera follows, or Infinity
   */
  render(camera: PerspectiveCamera, alpha: number, elapsed: number, delta: number, focus = Infinity): void {
    const { sim, shared: s, renderer, daylight, city, fleet } = this;
    if (!sim || !city || !fleet) return;
    renderer.info.reset();
    const raining = sim.environment.rain;
    const step = delta / WEATHER_TIME;
    this.weather = clamp(this.weather + (raining ? step : -step), 0, 1);
    // Streets get wet quickly and dry slowly.
    this.wet = clamp(this.wet + (raining ? step : -step / 4), 0, 1);

    daylight.update(sim.environment.time, this.weather);
    this.sky.update(renderer, daylight);
    s.uTick.value = Math.max(0, sim.tick - 1);
    s.uTime.value = ((sim.tick + alpha) * FIXED_DT) % 3600;
    s.uWet.value = this.wet;
    s.uRain.value = this.weather;
    s.uOccupancy.value = occupancy(sim.environment.time);
    s.uHaze.value.set(lerp(1.3e-4, 9e-4, this.weather), 260);
    this.materials.wind.value.set(sim.wind.speed * Math.sin(sim.wind.heading), 0, sim.wind.speed * Math.cos(sim.wind.heading));

    const eye = EYE.set(camera.position.x, camera.position.y, camera.position.z);
    const nearest = Math.min(focus, this.nearestSurface(camera));
    camera.near = clamp(nearest * 0.35, 0.12, 4);
    camera.far = FAR;
    camera.updateProjectionMatrix();
    camera.updateMatrixWorld();
    const height = renderer.domElement.height;
    this.materials.pixel.value = (2 * Math.tan((camera.fov * Math.PI) / 360)) / camera.zoom / height;

    city.update(renderer, eye, daylight.night, this.weather > 0.01);
    fleet.update(alpha, elapsed, eye, daylight.night);
    this.overlay?.update(this.focus, this.subject, alpha);
    this.pipeline.render(renderer, this.stage, camera, this.shadows, nearest, delta);

    const { stats } = this;
    const { info } = renderer;
    stats.calls = info.render.calls;
    stats.triangles = info.render.triangles;
    stats.geometries = info.memory.geometries;
    stats.textures = info.memory.textures;
    stats.programs = info.programs?.length ?? 0;
  }

  /** Distance to the nearest building or ground along a few rays through the view. */
  private nearestSurface(camera: PerspectiveCamera): number {
    const { sim } = this;
    if (!sim) return 1;
    const m = camera.matrixWorld.elements;
    const tan = Math.tan((camera.fov * Math.PI) / 360) / camera.zoom;
    let nearest = 400;
    for (let k = 0; k < PROBES.length; k++) {
      const x = PROBES[k][0] * tan * camera.aspect;
      const y = PROBES[k][1] * tan;
      DIRECTION.set(m[0] * x + m[4] * y - m[8], m[1] * x + m[5] * y - m[9], m[2] * x + m[6] * y - m[10]).normalize();
      if (sim.statics.raycast(EYE, DIRECTION, nearest, SOLID)) nearest = sim.statics.hit.t;
    }
    return Math.max(0.3, nearest);
  }

  dispose(): void {
    this.show(null);
    for (const d of [this.sky, this.maps, this.shadows, this.pipeline, this.materials, this.pass]) d.dispose();
    this.renderer.dispose();
  }
}

/** Share of the rooms whose light would be on: most in the evening, few before dawn. */
export function occupancy(hour: number): number {
  const h = (hour + 24) % 24;
  if (h < 5) return lerp(0.24, 0.13, h / 5);
  if (h < 8) return lerp(0.13, 0.5, (h - 5) / 3);
  if (h < 17) return 0.5;
  if (h < 20) return lerp(0.5, 0.66, (h - 17) / 3);
  return lerp(0.66, 0.24, (h - 20) / 4);
}

const EYE = new Vec3();
const DIRECTION = new Vec3();
