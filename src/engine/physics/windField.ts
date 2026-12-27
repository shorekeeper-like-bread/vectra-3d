import { smoothstep } from '../core/math/scalar';
import { Simplex3 } from '../core/math/simplex';
import type { ReadonlyVec3 } from '../core/math/vec3';
import { Vec3 } from '../core/math/vec3';
import type { StaticWorld } from './staticWorld';
import { SOLID } from './staticWorld';

/** Wind profile exponent of a dense city. */
const SHEAR = 0.28;
const WAKE_RANGE = 140;
const WAKE_LENGTH = 40;
const EDDY_LARGE = 1 / 70;
const EDDY_SMALL = 1 / 18;
/** Scales the curl of the potential to unit standard deviation per component (measured over 4·10⁵ points). */
const CURL_SCALE = 0.403;
const WEIGHT_LARGE = 0.86;
const WEIGHT_SMALL = 0.51;

/**
 * Urban wind: a power-law boundary layer, a wake behind every building found by looking upwind through the BVH, and
 * divergence-free turbulence that drifts with the mean wind.
 */
export class WindField {
  /** Mean speed in m/s at 10 m above ground. */
  speed = 5;
  /** Heading the air moves towards, in radians. */
  heading = 0.6;
  /** Standard deviation of the turbulence relative to `speed`. */
  turbulence = 0.25;
  /** How far the eddies have been carried so far. Integrated, so changing the wind never makes the field jump. */
  readonly drift = new Vec3();
  private readonly psi: readonly [Simplex3, Simplex3, Simplex3];

  constructor(seed: number) {
    this.psi = [new Simplex3(seed ^ 0x51ed), new Simplex3(seed ^ 0x9a17), new Simplex3(seed ^ 0x3c4b)];
  }

  advance(dt: number): void {
    const u = this.speed * 1.6;
    this.drift.x += Math.sin(this.heading) * u * dt;
    this.drift.y += 0.4 * dt;
    this.drift.z += Math.cos(this.heading) * u * dt;
  }

  /** Mean wind speed at height `y`. */
  profile(y: number): number {
    return this.speed * Math.pow(Math.min(Math.max(y, 2), 400) / 10, SHEAR);
  }

  /** 0 in free air, up to 1 directly behind a building. */
  wakeAt(world: StaticWorld, p: ReadonlyVec3): number {
    if (this.speed <= 0) return 0;
    D.set(-Math.sin(this.heading), 0, -Math.cos(this.heading));
    if (!world.raycast(p, D, WAKE_RANGE, SOLID)) return 0;
    const d = world.hit.t;
    // Fading to exactly zero at the end of the ray keeps the wake continuous along the wind.
    return Math.exp(-d / WAKE_LENGTH) * (1 - smoothstep(WAKE_RANGE * 0.6, WAKE_RANGE, d));
  }

  /** Air velocity at `p`, given the wake factor there. */
  sample(p: ReadonlyVec3, wake: number, out: Vec3): Vec3 {
    const mean = this.profile(p.y) * (1 - 0.65 * wake);
    out.x = Math.sin(this.heading) * mean;
    out.y = 0;
    out.z = Math.cos(this.heading) * mean;
    const sigma = this.speed * this.turbulence * (1 + 1.5 * wake);
    if (sigma > 0) {
      this.curl(p, EDDY_LARGE, sigma * WEIGHT_LARGE, out);
      this.curl(p, EDDY_SMALL, sigma * WEIGHT_SMALL, out);
    }
    return out;
  }

  /** Adds `amount · curl ψ` of a three-component noise potential. */
  private curl(p: ReadonlyVec3, frequency: number, amount: number, out: Vec3): void {
    const { drift, psi } = this;
    Q.x = (p.x - drift.x) * frequency;
    Q.y = (p.y - drift.y) * frequency;
    Q.z = (p.z - drift.z) * frequency;
    const k = amount * CURL_SCALE;
    psi[0].sample(Q, G);
    out.y += G.z * k;
    out.z -= G.y * k;
    psi[1].sample(Q, G);
    out.x -= G.z * k;
    out.z += G.x * k;
    psi[2].sample(Q, G);
    out.x += G.y * k;
    out.y -= G.x * k;
  }
}

const D = new Vec3();
const Q = new Vec3();
const G = new Vec3();
