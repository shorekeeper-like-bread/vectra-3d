import type { Quat } from './quat';
import type { ReadonlyVec3, Vec3 } from './vec3';

/** Writes a column-major TRS matrix straight into an instance buffer. */
export function composeInto(
  out: Float32Array | Float64Array,
  o: number,
  px: number, py: number, pz: number,
  qx: number, qy: number, qz: number, qw: number,
  sx: number, sy: number, sz: number,
): void {
  const x2 = qx + qx;
  const y2 = qy + qy;
  const z2 = qz + qz;
  const xx = qx * x2;
  const xy = qx * y2;
  const xz = qx * z2;
  const yy = qy * y2;
  const yz = qy * z2;
  const zz = qz * z2;
  const wx = qw * x2;
  const wy = qw * y2;
  const wz = qw * z2;
  out[o] = (1 - yy - zz) * sx;
  out[o + 1] = (xy + wz) * sx;
  out[o + 2] = (xz - wy) * sx;
  out[o + 3] = 0;
  out[o + 4] = (xy - wz) * sy;
  out[o + 5] = (1 - xx - zz) * sy;
  out[o + 6] = (yz + wx) * sy;
  out[o + 7] = 0;
  out[o + 8] = (xz + wy) * sz;
  out[o + 9] = (yz - wx) * sz;
  out[o + 10] = (1 - xx - yy) * sz;
  out[o + 11] = 0;
  out[o + 12] = px;
  out[o + 13] = py;
  out[o + 14] = pz;
  out[o + 15] = 1;
}

/** Column-major 4×4 matrix. */
export class Mat4 {
  readonly m = new Float64Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);

  copy(b: Mat4): this {
    this.m.set(b.m);
    return this;
  }

  compose(p: ReadonlyVec3, q: Quat, s: ReadonlyVec3): this {
    composeInto(this.m, 0, p.x, p.y, p.z, q.x, q.y, q.z, q.w, s.x, s.y, s.z);
    return this;
  }

  /** this = a · b. Aliasing with either operand is allowed. */
  multiplyMatrices(a: Mat4, b: Mat4): this {
    const x = a.m;
    const y = b.m;
    const a0 = x[0], a1 = x[1], a2 = x[2], a3 = x[3], a4 = x[4], a5 = x[5], a6 = x[6], a7 = x[7];
    const a8 = x[8], a9 = x[9], a10 = x[10], a11 = x[11], a12 = x[12], a13 = x[13], a14 = x[14], a15 = x[15];
    for (let c = 0; c < 16; c += 4) {
      const b0 = y[c];
      const b1 = y[c + 1];
      const b2 = y[c + 2];
      const b3 = y[c + 3];
      TMP[c] = a0 * b0 + a4 * b1 + a8 * b2 + a12 * b3;
      TMP[c + 1] = a1 * b0 + a5 * b1 + a9 * b2 + a13 * b3;
      TMP[c + 2] = a2 * b0 + a6 * b1 + a10 * b2 + a14 * b3;
      TMP[c + 3] = a3 * b0 + a7 * b1 + a11 * b2 + a15 * b3;
    }
    this.m.set(TMP);
    return this;
  }

  determinant(): number {
    const [a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, p] = this.m as unknown as Sixteen;
    const kplo = k * p - l * o;
    const jpln = j * p - l * n;
    const jokn = j * o - k * n;
    const iplm = i * p - l * m;
    const iokm = i * o - k * m;
    const injm = i * n - j * m;
    return (
      a * (f * kplo - g * jpln + h * jokn) -
      b * (e * kplo - g * iplm + h * iokm) +
      c * (e * jpln - f * iplm + h * injm) -
      d * (e * jokn - f * iokm + g * injm)
    );
  }

  /** Inverts an affine matrix (last row 0 0 0 1). Returns false and leaves `this` untouched when singular. */
  invertAffine(src: Mat4): boolean {
    const s = src.m;
    const a = s[0], b = s[1], c = s[2], d = s[4], e = s[5], f = s[6], g = s[8], h = s[9], i = s[10];
    const A = e * i - f * h;
    const B = f * g - d * i;
    const C = d * h - e * g;
    const det = a * A + b * B + c * C;
    if (!(Math.abs(det) > 1e-300)) return false;
    const k = 1 / det;
    const tx = s[12], ty = s[13], tz = s[14];
    const m = this.m;
    m[0] = A * k;
    m[1] = (c * h - b * i) * k;
    m[2] = (b * f - c * e) * k;
    m[3] = 0;
    m[4] = B * k;
    m[5] = (a * i - c * g) * k;
    m[6] = (c * d - a * f) * k;
    m[7] = 0;
    m[8] = C * k;
    m[9] = (b * g - a * h) * k;
    m[10] = (a * e - b * d) * k;
    m[11] = 0;
    m[12] = -(m[0] * tx + m[4] * ty + m[8] * tz);
    m[13] = -(m[1] * tx + m[5] * ty + m[9] * tz);
    m[14] = -(m[2] * tx + m[6] * ty + m[10] * tz);
    m[15] = 1;
    return true;
  }

  transformPoint<T extends Vec3>(p: ReadonlyVec3, out: T): T {
    const m = this.m;
    const { x, y, z } = p;
    out.x = m[0] * x + m[4] * y + m[8] * z + m[12];
    out.y = m[1] * x + m[5] * y + m[9] * z + m[13];
    out.z = m[2] * x + m[6] * y + m[10] * z + m[14];
    return out;
  }
}

type Sixteen = [
  number, number, number, number, number, number, number, number,
  number, number, number, number, number, number, number, number,
];

const TMP = new Float64Array(16);
