import { Rng } from './rng';
import type { ReadonlyVec3, Vec3 } from './vec3';

const GRAD = new Int8Array([
  1, 1, 0, -1, 1, 0, 1, -1, 0, -1, -1, 0,
  1, 0, 1, -1, 0, 1, 1, 0, -1, -1, 0, -1,
  0, 1, 1, 0, -1, 1, 0, 1, -1, 0, -1, -1,
]);

const F3 = 1 / 3;
const G3 = 1 / 6;
/** Makes the peak amplitude 1 for the r² = 0.5 kernel (peak of the raw sum measured numerically). */
const SCALE = 76.88;

/**
 * Seeded 3D simplex noise with an analytic gradient. The kernel radius² is 0.5, not the common 0.6: 0.6 leaks over
 * the simplex boundary and makes the field discontinuous, which a physics wind field cannot tolerate.
 */
export class Simplex3 {
  private readonly perm = new Uint8Array(512);
  private readonly gradIndex = new Uint8Array(512);
  /** Noise value of the last `sample`, in [-1, 1]. */
  value = 0;

  constructor(seed: number) {
    const rng = new Rng(seed);
    const p = Uint8Array.from({ length: 256 }, (_, i) => i);
    for (let i = 255; i > 0; i--) {
      const j = rng.int(0, i);
      const t = p[i];
      p[i] = p[j];
      p[j] = t;
    }
    for (let i = 0; i < 512; i++) {
      this.perm[i] = p[i & 255];
      this.gradIndex[i] = (this.perm[i] % 12) * 3;
    }
  }

  /** Evaluates the noise at `p`: `grad` receives the analytic gradient, `value` the noise itself. */
  sample(p: ReadonlyVec3, grad: Vec3): this {
    const { x, y, z } = p;
    const s = (x + y + z) * F3;
    const i = Math.floor(x + s);
    const j = Math.floor(y + s);
    const k = Math.floor(z + s);
    const t = (i + j + k) * G3;
    const x0 = x - i + t;
    const y0 = y - j + t;
    const z0 = z - k + t;

    let i1 = 0, j1 = 0, k1 = 0, i2 = 0, j2 = 0, k2 = 0;
    if (x0 >= y0) {
      if (y0 >= z0) { i1 = 1; i2 = 1; j2 = 1; }
      else if (x0 >= z0) { i1 = 1; i2 = 1; k2 = 1; }
      else { k1 = 1; i2 = 1; k2 = 1; }
    } else if (y0 < z0) { k1 = 1; j2 = 1; k2 = 1; }
    else if (x0 < z0) { j1 = 1; j2 = 1; k2 = 1; }
    else { j1 = 1; i2 = 1; j2 = 1; }

    const ii = i & 255;
    const jj = j & 255;
    const kk = k & 255;
    const { perm, gradIndex } = this;
    let value = 0;
    let gx = 0;
    let gy = 0;
    let gz = 0;
    for (let c = 0; c < 4; c++) {
      const oi = c === 0 ? 0 : c === 1 ? i1 : c === 2 ? i2 : 1;
      const oj = c === 0 ? 0 : c === 1 ? j1 : c === 2 ? j2 : 1;
      const ok = c === 0 ? 0 : c === 1 ? k1 : c === 2 ? k2 : 1;
      const cx = x0 - oi + c * G3;
      const cy = y0 - oj + c * G3;
      const cz = z0 - ok + c * G3;
      const f = 0.5 - cx * cx - cy * cy - cz * cz;
      if (f <= 0) continue;
      const g = gradIndex[ii + oi + perm[jj + oj + perm[kk + ok]]];
      const ax = GRAD[g];
      const ay = GRAD[g + 1];
      const az = GRAD[g + 2];
      const dot = ax * cx + ay * cy + az * cz;
      const f2 = f * f;
      const f4 = f2 * f2;
      const d = -8 * f2 * f * dot;
      value += f4 * dot;
      gx += f4 * ax + d * cx;
      gy += f4 * ay + d * cy;
      gz += f4 * az + d * cz;
    }
    grad.x = gx * SCALE;
    grad.y = gy * SCALE;
    grad.z = gz * SCALE;
    this.value = value * SCALE;
    return this;
  }
}
