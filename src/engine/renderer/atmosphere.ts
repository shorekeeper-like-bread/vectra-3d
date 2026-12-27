import { clamp } from '../core/math/scalar';
import type { ReadonlyVec3 } from '../core/math/vec3';
import { Vec3 } from '../core/math/vec3';

/**
 * The air of the earth after S. Hillaire, "A Scalable and Production Ready Sky and Atmosphere Rendering Technique"
 * (2020). Lengths in kilometres, coefficients per kilometre for red, green and blue. The sky shader is generated from the
 * same constants and reads the same two tables, so what the CPU says about the sky is what is on the screen.
 */
export const AIR = {
  ground: 6360,
  top: 6460,
  /** Height of the observer above the ground. */
  observer: 0.2,
  rayleigh: [5.802e-3, 13.558e-3, 33.1e-3],
  rayleighHeight: 8,
  mieScattering: 3.996e-3,
  mieExtinction: 4.44e-3,
  mieHeight: 1.2,
  mieG: 0.8,
  ozone: [0.65e-3, 1.881e-3, 0.085e-3],
  albedo: 0.3,
  /** Half the angle over which the sun sinks behind the horizon, as its sine. */
  sunRadius: 0.0047,
} as const;

/** Sizes of the tables: direction of the light × height. */
export const TRANSMITTANCE_SIZE = [128, 32] as const;
export const MULTIPLE_SIZE = [32, 16] as const;

const { ground: RG, top: RT } = AIR;
const HORIZON = Math.sqrt(RT * RT - RG * RG);
const TRANSMITTANCE_STEPS = 40;
const MULTIPLE_DIRECTIONS = 8;
const MULTIPLE_STEPS = 20;

/**
 * Two tables over the height of a point and the cosine `mu` between the vertical and the direction of a light: how much of
 * that light gets through to the point, and how much reaches it after being scattered more than once.
 */
export class Atmosphere {
  /** RGBA per texel. */
  readonly transmittance = new Float32Array(TRANSMITTANCE_SIZE[0] * TRANSMITTANCE_SIZE[1] * 4);
  readonly multiple = new Float32Array(MULTIPLE_SIZE[0] * MULTIPLE_SIZE[1] * 4);

  constructor() {
    this.fillTransmittance();
    this.fillMultiple();
  }

  /** Share of a light above the atmosphere that arrives at radius `r` from a direction with cosine `mu`. */
  light(r: number, mu: number, out: Vec3): Vec3 {
    const sinHorizon = RG / r;
    const cosHorizon = -Math.sqrt(Math.max(0, 1 - sinHorizon * sinHorizon));
    const seen = clamp((mu - cosHorizon) / (2 * AIR.sunRadius) + 0.5, 0, 1);
    if (seen === 0) return out.set(0, 0, 0);
    const rho = Math.sqrt(Math.max(0, r * r - RG * RG));
    const d = Math.max(0, -r * mu + Math.sqrt(Math.max(0, r * r * (mu * mu - 1) + RT * RT)));
    const near = RT - r;
    lookup(this.transmittance, TRANSMITTANCE_SIZE, (d - near) / (rho + HORIZON - near), rho / HORIZON, out);
    return out.scale(seen * seen * (3 - 2 * seen));
  }

  /**
   * Radiance of the sky in direction `view` for the observer, with a sun of irradiance `sunlight` in direction `sun` and a
   * moon of irradiance `moonlight` in the opposite direction.
   */
  radiance(view: ReadonlyVec3, sun: ReadonlyVec3, sunlight: ReadonlyVec3, moonlight: ReadonlyVec3, steps: number, out: Vec3): Vec3 {
    const r0 = RG + AIR.observer;
    const length = pathLength(r0, view.y);
    const cos = view.x * sun.x + view.y * sun.y + view.z * sun.z;
    const phaseR = rayleighPhase(cos);
    const phaseSun = miePhase(cos);
    const phaseMoon = miePhase(-cos);
    let tr = 1;
    let tg = 1;
    let tb = 1;
    out.set(0, 0, 0);
    let t0 = 0;
    for (let i = 0; i < steps; i++) {
      const u = (i + 1) / steps;
      const t1 = length * u * u;
      const dt = t1 - t0;
      const t = t0 + 0.4 * dt;
      t0 = t1;
      // Position relative to the centre of the planet; the observer stands on the Y axis.
      const y = r0 + view.y * t;
      const r = Math.sqrt(r0 * r0 + t * t + 2 * r0 * view.y * t);
      const muSun = (view.x * t * sun.x + y * sun.y + view.z * t * sun.z) / r;
      const h = r - RG;
      const rayleigh = Math.exp(-h / AIR.rayleighHeight);
      const mie = Math.exp(-h / AIR.mieHeight);
      const ozone = Math.max(0, 1 - Math.abs(h - 25) / 15);
      this.light(r, muSun, SUN);
      this.light(r, -muSun, MOON);
      scattered(this.multiple, h, muSun, SUN_MULTIPLE);
      scattered(this.multiple, h, -muSun, MOON_MULTIPLE);
      const m = AIR.mieScattering * mie;
      for (let c = 0; c < 3; c++) {
        const ray = AIR.rayleigh[c] * rayleigh;
        const extinction = ray + AIR.mieExtinction * mie + AIR.ozone[c] * ozone;
        const source = component(sunlight, c) * (component(SUN, c) * (ray * phaseR + m * phaseSun) + component(SUN_MULTIPLE, c) * (ray + m))
          + component(moonlight, c) * (component(MOON, c) * (ray * phaseR + m * phaseMoon) + component(MOON_MULTIPLE, c) * (ray + m));
        const through = Math.exp(-extinction * dt);
        const gained = (source * (1 - through)) / extinction;
        if (c === 0) {
          out.x += tr * gained;
          tr *= through;
        } else if (c === 1) {
          out.y += tg * gained;
          tg *= through;
        } else {
          out.z += tb * gained;
          tb *= through;
        }
      }
    }
    return out;
  }

  private fillTransmittance(): void {
    const [w, h] = TRANSMITTANCE_SIZE;
    for (let j = 0; j < h; j++) {
      const rho = (j / (h - 1)) * HORIZON;
      const r = Math.sqrt(rho * rho + RG * RG);
      const near = RT - r;
      for (let i = 0; i < w; i++) {
        const d = near + (i / (w - 1)) * (rho + HORIZON - near);
        const mu = d < 1e-9 ? 1 : clamp((HORIZON * HORIZON - rho * rho - d * d) / (2 * r * d), -1, 1);
        const dt = d / TRANSMITTANCE_STEPS;
        let rayleigh = 0;
        let mie = 0;
        let ozone = 0;
        for (let k = 0; k < TRANSMITTANCE_STEPS; k++) {
          const t = (k + 0.5) * dt;
          const y = Math.sqrt(r * r + t * t + 2 * r * mu * t) - RG;
          rayleigh += Math.exp(-y / AIR.rayleighHeight);
          mie += Math.exp(-y / AIR.mieHeight);
          ozone += Math.max(0, 1 - Math.abs(y - 25) / 15);
        }
        const o = (j * w + i) * 4;
        for (let c = 0; c < 3; c++) {
          this.transmittance[o + c] = Math.exp(-dt * (AIR.rayleigh[c] * rayleigh + AIR.mieExtinction * mie + AIR.ozone[c] * ozone));
        }
        this.transmittance[o + 3] = 1;
      }
    }
  }

  /** Light of the second scattering order in all directions, and the share that every further order keeps. */
  private fillMultiple(): void {
    const [w, h] = MULTIPLE_SIZE;
    const n = MULTIPLE_DIRECTIONS;
    for (let j = 0; j < h; j++) {
      const r0 = RG + clamp((j / (h - 1)) * (RT - RG), 0.01, RT - RG - 0.01);
      for (let i = 0; i < w; i++) {
        const sunY = (i / (w - 1)) * 2 - 1;
        const sunX = Math.sqrt(Math.max(0, 1 - sunY * sunY));
        const second = [0, 0, 0];
        const kept = [0, 0, 0];
        for (let a = 0; a < n; a++) {
          const vy = 1 - (2 * (a + 0.5)) / n;
          const side = Math.sqrt(1 - vy * vy);
          for (let b = 0; b < n; b++) {
            const vx = side * Math.cos(((b + 0.5) / n) * 2 * Math.PI);
            const length = pathLength(r0, vy);
            const dt = length / MULTIPLE_STEPS;
            const through = [1, 1, 1];
            for (let k = 0; k <= MULTIPLE_STEPS; k++) {
              const atEnd = k === MULTIPLE_STEPS;
              const t = atEnd ? length : (k + 0.5) * dt;
              const r = Math.sqrt(r0 * r0 + t * t + 2 * r0 * vy * t);
              const muSun = (vx * t * sunX + (r0 + vy * t) * sunY) / r;
              this.light(Math.max(r, RG + 1e-3), muSun, SUN);
              if (atEnd) {
                if (r < RG + 0.5) for (let c = 0; c < 3; c++) second[c] += (through[c] * component(SUN, c) * Math.max(0, muSun) * AIR.albedo) / Math.PI;
                break;
              }
              const y = r - RG;
              const rayleigh = Math.exp(-y / AIR.rayleighHeight);
              const mie = Math.exp(-y / AIR.mieHeight);
              const ozone = Math.max(0, 1 - Math.abs(y - 25) / 15);
              for (let c = 0; c < 3; c++) {
                const scattering = AIR.rayleigh[c] * rayleigh + AIR.mieScattering * mie;
                const extinction = AIR.rayleigh[c] * rayleigh + AIR.mieExtinction * mie + AIR.ozone[c] * ozone;
                const step = Math.exp(-extinction * dt);
                const share = (through[c] * scattering * (1 - step)) / extinction;
                kept[c] += share;
                second[c] += (share * component(SUN, c)) / (4 * Math.PI);
                through[c] *= step;
              }
            }
          }
        }
        const o = (j * w + i) * 4;
        const directions = n * n;
        for (let c = 0; c < 3; c++) this.multiple[o + c] = second[c] / directions / (1 - kept[c] / directions);
        this.multiple[o + 3] = 1;
      }
    }
  }
}

/** Distance from radius `r` along a direction with cosine `mu` to the ground, or else to the top of the atmosphere. */
function pathLength(r: number, mu: number): number {
  const toGround = r * r * (mu * mu - 1) + RG * RG;
  if (mu < 0 && toGround >= 0) return Math.max(0, -r * mu - Math.sqrt(toGround));
  return Math.max(0, -r * mu + Math.sqrt(Math.max(0, r * r * (mu * mu - 1) + RT * RT)));
}

function rayleighPhase(cos: number): number {
  return (3 / (16 * Math.PI)) * (1 + cos * cos);
}

/** Cornette-Shanks. */
function miePhase(cos: number): number {
  const g = AIR.mieG;
  const d = 1 + g * g - 2 * g * cos;
  return ((3 / (8 * Math.PI)) * (1 - g * g) * (1 + cos * cos)) / ((2 + g * g) * d * Math.sqrt(d));
}

function scattered(table: Float32Array, h: number, mu: number, out: Vec3): Vec3 {
  return lookup(table, MULTIPLE_SIZE, mu * 0.5 + 0.5, h / (RT - RG), out);
}

/** Bilinear lookup; 0 and 1 are the centres of the first and the last texel, as in the shader. */
function lookup(table: Float32Array, size: readonly [number, number], u: number, v: number, out: Vec3): Vec3 {
  const [w, h] = size;
  const x = clamp(u, 0, 1) * (w - 1);
  const y = clamp(v, 0, 1) * (h - 1);
  const i = Math.min(Math.floor(x), w - 2);
  const j = Math.min(Math.floor(y), h - 2);
  const fx = x - i;
  const fy = y - j;
  const a = (j * w + i) * 4;
  const b = a + w * 4;
  const wa = (1 - fx) * (1 - fy);
  const wb = fx * (1 - fy);
  const wc = (1 - fx) * fy;
  const wd = fx * fy;
  return out.set(
    table[a] * wa + table[a + 4] * wb + table[b] * wc + table[b + 4] * wd,
    table[a + 1] * wa + table[a + 5] * wb + table[b + 1] * wc + table[b + 5] * wd,
    table[a + 2] * wa + table[a + 6] * wb + table[b + 2] * wc + table[b + 6] * wd,
  );
}

function component(v: ReadonlyVec3, c: number): number {
  return c === 0 ? v.x : c === 1 ? v.y : v.z;
}

const SUN = new Vec3();
const MOON = new Vec3();
const SUN_MULTIPLE = new Vec3();
const MOON_MULTIPLE = new Vec3();
