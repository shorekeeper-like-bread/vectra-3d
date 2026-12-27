import { clamp, DEG2RAD, smoothstep, TAU } from '../core/math/scalar';
import type { ReadonlyVec3 } from '../core/math/vec3';
import { Vec3 } from '../core/math/vec3';
import type { Atmosphere } from './atmosphere';
import { AIR } from './atmosphere';

const LATITUDE = 40 * DEG2RAD;
const DECLINATION = 9 * DEG2RAD;
/** Turns the compass against the streets, so that the sun never rises exactly along one of them. */
const NORTH = 0.42;

/** Irradiance of the sun and the full moon above the atmosphere in display units: sunlit concrete ends up near 0.5. */
const SUNLIGHT = 6;
const MOONLIGHT = new Vec3(0.3, 0.4, 0.6);
/** Glow of the city's own light in the night sky near the horizon. */
const CITY_GLOW = new Vec3(0.05, 0.038, 0.034);
const GROUND_ALBEDO = 0.17;
/** Share of the sun that reaches the ground between the buildings and comes back from there. */
const GROUND_SUN = 0.45;

/** Radiance that sunlit walls and pavements add from all sides, as a share of the key light. */
const WALLS = 0.018;
/** How far the eye takes the blue of the skylight for white. */
const WHITE_BALANCE = 0.4;

/** Directions of the upper half of the sky for which the ambient light is integrated. */
const DIRECTIONS = 64;
const STEPS = 12;
const SKY = new Float64Array(DIRECTIONS * 3);
const DIRECTION = Array.from({ length: DIRECTIONS }, (_, i) => {
  const y = (i + 0.5) / DIRECTIONS;
  const r = Math.sqrt(1 - y * y);
  const phi = i * Math.PI * (3 - Math.sqrt(5));
  return new Vec3(r * Math.cos(phi), y, r * Math.sin(phi));
});

/** Number of spherical harmonics: bands 0 to 2. */
export const HARMONICS = 9;
/** Squared normalisation of each harmonic times the cosine lobe of its band divided by π. */
const HARMONIC_WEIGHT = [
  0.282095 ** 2,
  (2 / 3) * 0.488603 ** 2, (2 / 3) * 0.488603 ** 2, (2 / 3) * 0.488603 ** 2,
  (1 / 4) * 1.092548 ** 2, (1 / 4) * 1.092548 ** 2, (1 / 4) * 1.092548 ** 2,
  (1 / 4) * 0.315392 ** 2, (1 / 4) * 0.546274 ** 2,
];

/** The harmonics without their normalisation, in the order in which the shader evaluates them. */
export function harmonic(k: number, x: number, y: number, z: number): number {
  switch (k) {
    case 0: return 1;
    case 1: return x;
    case 2: return y;
    case 3: return z;
    case 4: return x * y;
    case 5: return y * z;
    case 6: return x * z;
    case 7: return 3 * y * y - 1;
    default: return x * x - z * z;
  }
}

/** Direction towards the sun at an hour of the day. */
export function sunDirection(time: number, out: Vec3): Vec3 {
  const hour = ((time - 12) / 24) * TAU;
  const west = Math.cos(DECLINATION) * Math.sin(hour);
  const up = Math.sin(LATITUDE) * Math.sin(DECLINATION) + Math.cos(LATITUDE) * Math.cos(DECLINATION) * Math.cos(hour);
  const south = Math.sin(LATITUDE) * Math.cos(DECLINATION) * Math.cos(hour) - Math.cos(LATITUDE) * Math.sin(DECLINATION);
  const c = Math.cos(NORTH);
  const s = Math.sin(NORTH);
  return out.set(-west * c + south * s, up, west * s + south * c);
}

/** How far the eye opens as the sun sinks: 1 in daylight, almost 100 in deep twilight. */
export function adaptation(sunY: number): number {
  const elevation = Math.asin(clamp(sunY, -1, 1)) / DEG2RAD;
  return Math.pow(2, elevation > 0 ? 1.85 * Math.exp(-elevation / 7) : Math.min(1.85 - 0.65 * elevation, 6.5));
}

/** All natural light at one moment, as the shaders need it. */
export class Daylight {
  /** Towards the sun; the full moon is on the opposite side. */
  readonly sun = new Vec3(0, 1, 0);
  /** Irradiance of sun and moon above the atmosphere, adaptation of the eye included. */
  readonly sunlight = new Vec3();
  readonly moonlight = new Vec3();
  /** Towards the light that casts the shadows, and its irradiance down here. */
  readonly key = new Vec3(0, 1, 0);
  readonly keyLight = new Vec3();
  /** Radiance of an overcast sky in the zenith, and how overcast it is. */
  readonly overcast = new Vec3();
  cloud = 0;
  /** Radiance added near the horizon at night. */
  readonly glow = new Vec3();
  /** 0 in daylight, 1 at night. Drives windows, lamps and stars. */
  night = 0;
  /** Reflected light of a white surface by direction of its normal, as spherical harmonics (RGB each). */
  readonly ambient = new Float32Array(HARMONICS * 3);
  /** Changes whenever the sky has to be drawn again. */
  version = 0;

  private time = NaN;
  private clouds = NaN;

  constructor(readonly air: Atmosphere) {}

  /** Returns false if nothing has changed enough to be seen. */
  update(time: number, cloud: number): boolean {
    if (Math.abs(time - this.time) < 0.0013 && Math.abs(cloud - this.clouds) < 0.002) return false;
    this.time = time;
    this.clouds = cloud;
    this.version++;
    const { sun, sunlight, moonlight, key, keyLight, air } = this;
    sunDirection(time, sun);
    this.cloud = cloud;
    this.night = 1 - smoothstep(-0.1, 0.13, sun.y);
    const gain = adaptation(sun.y);
    sunlight.set(SUNLIGHT, SUNLIGHT, SUNLIGHT).scale(gain);
    moonlight.copy(MOONLIGHT).scale(smoothstep(0.0, 0.2, -sun.y));
    this.glow.copy(CITY_GLOW).scale(this.night * (1 + 0.8 * cloud));

    const direct = air.light(AIR.ground + AIR.observer, sun.y, LIGHT);
    if (direct.x > 1e-6) {
      key.copy(sun);
      keyLight.set(direct.x * sunlight.x, direct.y * sunlight.y, direct.z * sunlight.z);
    } else {
      key.copy(sun).negate();
      air.light(AIR.ground + AIR.observer, -sun.y, LIGHT);
      keyLight.set(LIGHT.x * moonlight.x, LIGHT.y * moonlight.y, LIGHT.z * moonlight.z);
    }
    this.integrate();
    keyLight.scale(1 - 0.95 * cloud);
    return true;
  }

  /** Radiance of the sky in a direction above the horizon, clouds and city glow included. */
  sky(view: ReadonlyVec3, out: Vec3): Vec3 {
    this.air.radiance(view, this.sun, this.sunlight, this.moonlight, STEPS, out);
    return this.cover(view.y, out);
  }

  private cover(y: number, clear: Vec3): Vec3 {
    const { cloud, overcast, glow } = this;
    clear.scale(1 - cloud).addScaled(overcast, (cloud * (1 + y)) / 2);
    return clear.addScaled(glow, 0.12 + 0.88 * Math.exp(-4 * y));
  }

  /** Integrates the clear sky, derives the overcast one from it, and projects both onto the harmonics. */
  private integrate(): void {
    const { keyLight, key, ambient } = this;
    UP.set(0, 0, 0);
    for (let i = 0; i < DIRECTIONS; i++) {
      const v = DIRECTION[i];
      this.air.radiance(v, this.sun, this.sunlight, this.moonlight, STEPS, LIGHT);
      SKY[i * 3] = LIGHT.x;
      SKY[i * 3 + 1] = LIGHT.y;
      SKY[i * 3 + 2] = LIGHT.z;
      UP.addScaled(LIGHT, (v.y * TAU) / DIRECTIONS);
    }
    // Clouds let a third of the light through, all of the same grey, and are half as bright near the horizon as in the
    // zenith: E = 5π/6 of the zenith radiance.
    UP.addScaled(keyLight, Math.max(0, key.y));
    const grey = (0.3 * UP.x + 0.5 * UP.y + 0.2 * UP.z) * 0.33 * (6 / (5 * Math.PI));
    this.overcast.set(grey * 0.94, grey * 0.98, grey * 1.05);
    UP.addScaled(keyLight, -Math.max(0, key.y) * (1 - GROUND_SUN * (1 - this.cloud)));

    ambient.fill(0);
    const weight = TAU / DIRECTIONS;
    GROUND.set(0, 0, 0);
    for (let i = 0; i < DIRECTIONS; i++) {
      const v = DIRECTION[i];
      this.cover(v.y, LIGHT.set(SKY[i * 3], SKY[i * 3 + 1], SKY[i * 3 + 2]));
      GROUND.addScaled(LIGHT, v.y * weight);
      this.project(v.x, v.y, v.z, LIGHT, weight);
    }
    GROUND.addScaled(keyLight, Math.max(0, key.y) * GROUND_SUN * (1 - this.cloud)).scale(GROUND_ALBEDO / Math.PI);
    for (let i = 0; i < DIRECTIONS; i++) {
      const v = DIRECTION[i];
      this.project(v.x, -v.y, v.z, GROUND, weight);
    }
    const bounce = WALLS * smoothstep(-0.02, 0.3, key.y) * (1 - this.cloud);
    ambient[0] += keyLight.x * bounce;
    ambient[1] += keyLight.y * bounce;
    ambient[2] += keyLight.z * bounce;
    for (let k = 0; k < ambient.length; k += 3) {
      const grey = 0.2126 * ambient[k] + 0.7152 * ambient[k + 1] + 0.0722 * ambient[k + 2];
      for (let c = k; c < k + 3; c++) ambient[c] += (grey - ambient[c]) * WHITE_BALANCE;
    }
  }

  private project(x: number, y: number, z: number, light: Vec3, weight: number): void {
    const { ambient } = this;
    for (let k = 0; k < HARMONICS; k++) {
      const f = harmonic(k, x, y, z) * HARMONIC_WEIGHT[k] * weight;
      ambient[k * 3] += light.x * f;
      ambient[k * 3 + 1] += light.y * f;
      ambient[k * 3 + 2] += light.z * f;
    }
  }
}

const LIGHT = new Vec3();
const UP = new Vec3();
const GROUND = new Vec3();
