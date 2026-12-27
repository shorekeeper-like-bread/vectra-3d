import type { Quat } from '../core/math/quat';
import type { ReadonlyVec3 } from '../core/math/vec3';
import { Vec3 } from '../core/math/vec3';
import type { Manifold } from './collision';

/** Sweeps stop as soon as the largest velocity change falls below the tolerance. */
const MAX_ITERATIONS = 40;
const TOLERANCE = 1e-5;
const POSITION_ITERATIONS = 4;
const RESTITUTION_THRESHOLD = 0.5;
const SLOP = 0.005;
const BAUMGARTE = 0.4;

/** Body id of the immovable world. Its velocity and inverse mass are zero, so it needs no special cases. */
export const STATIC_BODY = 0;

/**
 * One constraint row: Jacobian (linear and angular part of A, then of B), the same scaled by the inverse masses, the
 * effective mass and the accumulated impulse.
 */
const enum Row { J = 0, MJ = 12, K = 24, IMPULSE = 25, STRIDE = 26 }
/** A contact is its normal row, two tangent rows and three scalars. */
const enum Contact { T1 = 26, T2 = 52, DEPTH = 78, FRICTION = 79, TARGET = 80, STRIDE = 81 }

/**
 * Sequential-impulse solver over a scratch copy of the touching bodies. Callers register bodies, add manifolds,
 * solve, then read the velocities and position corrections back. Penetration is removed on positions only, so it
 * never feeds energy into the velocities.
 */
export class ContactSolver {
  /** Number of registered bodies including the static one. */
  bodyCount = 1;
  contactCount = 0;
  /** vx vy vz wx wy wz per body, world frame */
  private v = new Float64Array(64 * 6);
  /** 1/m and the symmetric world inverse inertia (00 01 02 11 12 22) per body */
  private inv = new Float64Array(64 * 7);
  /** Accumulated position correction per body */
  private shift = new Float64Array(64 * 3);
  private c = new Float64Array(64 * Contact.STRIDE);
  private pair = new Int32Array(64 * 2);

  begin(): void {
    this.bodyCount = 1;
    this.contactCount = 0;
  }

  /**
   * @param invI  body-frame inverse inertia diagonal
   * @param w     body-frame angular velocity
   */
  addBody(invMass: number, invI: ReadonlyVec3, q: Quat, vel: ReadonlyVec3, w: ReadonlyVec3): number {
    const id = this.bodyCount++;
    if (this.bodyCount * 7 > this.inv.length) {
      this.v = doubled(this.v);
      this.inv = doubled(this.inv);
      this.shift = doubled(this.shift);
    }
    const { v, inv, shift } = this;
    const o = id * 6;
    v[o] = vel.x;
    v[o + 1] = vel.y;
    v[o + 2] = vel.z;
    q.rotate(w, T0);
    v[o + 3] = T0.x;
    v[o + 4] = T0.y;
    v[o + 5] = T0.z;
    shift.fill(0, id * 3, id * 3 + 3);
    // R diag(invI) Rᵀ
    q.rotate(X, T0);
    q.rotate(Y, T1);
    q.rotate(Z, T2);
    const p = id * 7;
    inv[p] = invMass;
    inv[p + 1] = invI.x * T0.x * T0.x + invI.y * T1.x * T1.x + invI.z * T2.x * T2.x;
    inv[p + 2] = invI.x * T0.x * T0.y + invI.y * T1.x * T1.y + invI.z * T2.x * T2.y;
    inv[p + 3] = invI.x * T0.x * T0.z + invI.y * T1.x * T1.z + invI.z * T2.x * T2.z;
    inv[p + 4] = invI.x * T0.y * T0.y + invI.y * T1.y * T1.y + invI.z * T2.y * T2.y;
    inv[p + 5] = invI.x * T0.y * T0.z + invI.y * T1.y * T1.z + invI.z * T2.y * T2.z;
    inv[p + 6] = invI.x * T0.z * T0.z + invI.y * T1.z * T1.z + invI.z * T2.z * T2.z;
    return id;
  }

  /** Adds every point of a manifold between bodies `a` and `b`; `b` may be `STATIC_BODY` (any `posB` will do). */
  addManifold(
    a: number, posA: ReadonlyVec3, b: number, posB: ReadonlyVec3,
    m: Manifold, friction: number, restitution: number,
  ): void {
    const n = m.normal;
    // Any two tangents perpendicular to the normal; the friction cone below treats them isotropically.
    if (Math.abs(n.x) < 0.6) T1.set(0, n.z, -n.y).normalize();
    else T1.set(-n.z, 0, n.x).normalize();
    T2.crossVectors(n, T1);
    for (let i = 0; i < m.count; i++) {
      const id = this.contactCount++;
      if (this.contactCount * Contact.STRIDE > this.c.length) {
        this.c = doubled(this.c);
        const pair = new Int32Array(this.pair.length * 2);
        pair.set(this.pair);
        this.pair = pair;
      }
      this.pair[id * 2] = a;
      this.pair[id * 2 + 1] = b;
      const x = m.points[i * 3];
      const y = m.points[i * 3 + 1];
      const z = m.points[i * 3 + 2];
      RA.set(x - posA.x, y - posA.y, z - posA.z);
      RB.set(x - posB.x, y - posB.y, z - posB.z);
      const o = id * Contact.STRIDE;
      this.buildRow(o, a, b, n);
      this.buildRow(o + Contact.T1, a, b, T1);
      this.buildRow(o + Contact.T2, a, b, T2);
      const { c, v } = this;
      let vn = 0;
      for (let k = 0; k < 6; k++) vn += c[o + k] * v[a * 6 + k] + c[o + 6 + k] * v[b * 6 + k];
      c[o + Contact.DEPTH] = m.depths[i];
      c[o + Contact.FRICTION] = friction;
      c[o + Contact.TARGET] = vn < -RESTITUTION_THRESHOLD ? -restitution * vn : 0;
    }
  }

  solve(): void {
    const { c, v, pair, contactCount } = this;
    let change = Infinity;
    for (let it = 0; it < MAX_ITERATIONS && change > TOLERANCE; it++) {
      change = 0;
      for (let id = 0; id < contactCount; id++) {
        const n = id * Contact.STRIDE;
        const p = n + Contact.T1;
        const q = n + Contact.T2;
        const a = pair[id * 2] * 6;
        const b = pair[id * 2 + 1] * 6;

        // Friction first, limited by the normal impulse of the previous sweep; the normal constraint has the last word.
        let vp = 0;
        let vq = 0;
        for (let k = 0; k < 6; k++) {
          vp += c[p + k] * v[a + k] + c[p + 6 + k] * v[b + k];
          vq += c[q + k] * v[a + k] + c[q + 6 + k] * v[b + k];
        }
        let jp = c[p + Row.IMPULSE] - vp * c[p + Row.K];
        let jq = c[q + Row.IMPULSE] - vq * c[q + Row.K];
        const limit = c[n + Contact.FRICTION] * c[n + Row.IMPULSE];
        const len = Math.sqrt(jp * jp + jq * jq);
        if (len > limit) {
          jp *= limit / len;
          jq *= limit / len;
        }
        const dp = jp - c[p + Row.IMPULSE];
        const dq = jq - c[q + Row.IMPULSE];
        c[p + Row.IMPULSE] = jp;
        c[q + Row.IMPULSE] = jq;

        let vn = 0;
        for (let k = 0; k < 6; k++) {
          v[a + k] += c[p + Row.MJ + k] * dp + c[q + Row.MJ + k] * dq;
          v[b + k] += c[p + Row.MJ + 6 + k] * dp + c[q + Row.MJ + 6 + k] * dq;
          vn += c[n + k] * v[a + k] + c[n + 6 + k] * v[b + k];
        }
        const jn = Math.max(0, c[n + Row.IMPULSE] + (c[n + Contact.TARGET] - vn) * c[n + Row.K]);
        const dn = jn - c[n + Row.IMPULSE];
        c[n + Row.IMPULSE] = jn;
        for (let k = 0; k < 6; k++) {
          v[a + k] += c[n + Row.MJ + k] * dn;
          v[b + k] += c[n + Row.MJ + 6 + k] * dn;
        }
        if (c[n + Row.K] > 0) {
          change = Math.max(change, (Math.abs(dn) + Math.abs(dp) + Math.abs(dq)) / c[n + Row.K]);
        }
      }
    }
    this.solvePositions();
  }

  velocity(body: number, out: Vec3): Vec3 {
    const o = body * 6;
    return out.set(this.v[o], this.v[o + 1], this.v[o + 2]);
  }

  /** Angular velocity in the world frame. */
  angularVelocity(body: number, out: Vec3): Vec3 {
    const o = body * 6;
    return out.set(this.v[o + 3], this.v[o + 4], this.v[o + 5]);
  }

  /** Displacement that resolves the penetration of a body. */
  correction(body: number, out: Vec3): Vec3 {
    const o = body * 3;
    return out.set(this.shift[o], this.shift[o + 1], this.shift[o + 2]);
  }

  /** Normal impulse accumulated by contact `id`, in N s. */
  normalImpulse(id: number): number {
    return this.c[id * Contact.STRIDE + Row.IMPULSE];
  }

  private solvePositions(): void {
    const { shift, inv, c, pair } = this;
    for (let it = 0; it < POSITION_ITERATIONS; it++) {
      for (let id = 0; id < this.contactCount; id++) {
        const n = id * Contact.STRIDE;
        const a = pair[id * 2];
        const b = pair[id * 2 + 1];
        const ma = inv[a * 7];
        const mb = inv[b * 7];
        let error = c[n + Contact.DEPTH] - SLOP;
        for (let k = 0; k < 3; k++) error -= c[n + k] * (shift[a * 3 + k] - shift[b * 3 + k]);
        if (!(error > 0) || ma + mb <= 0) continue;
        const push = (BAUMGARTE * error) / (ma + mb);
        for (let k = 0; k < 3; k++) {
          shift[a * 3 + k] += c[n + k] * push * ma;
          shift[b * 3 + k] -= c[n + k] * push * mb;
        }
      }
    }
  }

  /** Fills the row at `o` for direction `n` with the lever arms in `RA` and `RB`. */
  private buildRow(o: number, a: number, b: number, n: ReadonlyVec3): void {
    const { c, inv } = this;
    let k = 0;
    for (let side = 0; side < 2; side++) {
      const r = side === 0 ? RA : RB;
      const s = side === 0 ? 1 : -1;
      const p = (side === 0 ? a : b) * 7;
      const nx = n.x * s;
      const ny = n.y * s;
      const nz = n.z * s;
      const tx = r.y * nz - r.z * ny;
      const ty = r.z * nx - r.x * nz;
      const tz = r.x * ny - r.y * nx;
      const j = o + side * 6;
      c[j] = nx;
      c[j + 1] = ny;
      c[j + 2] = nz;
      c[j + 3] = tx;
      c[j + 4] = ty;
      c[j + 5] = tz;
      const m = j + Row.MJ;
      c[m] = nx * inv[p];
      c[m + 1] = ny * inv[p];
      c[m + 2] = nz * inv[p];
      c[m + 3] = inv[p + 1] * tx + inv[p + 2] * ty + inv[p + 3] * tz;
      c[m + 4] = inv[p + 2] * tx + inv[p + 4] * ty + inv[p + 5] * tz;
      c[m + 5] = inv[p + 3] * tx + inv[p + 5] * ty + inv[p + 6] * tz;
      for (let i = 0; i < 6; i++) k += c[j + i] * c[m + i];
    }
    c[o + Row.K] = k > 0 ? 1 / k : 0;
    c[o + Row.IMPULSE] = 0;
  }
}

function doubled(a: Float64Array): Float64Array<ArrayBuffer> {
  const b = new Float64Array(a.length * 2);
  b.set(a);
  return b;
}

const X: ReadonlyVec3 = new Vec3(1, 0, 0);
const Y: ReadonlyVec3 = new Vec3(0, 1, 0);
const Z: ReadonlyVec3 = new Vec3(0, 0, 1);
const T0 = new Vec3();
const T1 = new Vec3();
const T2 = new Vec3();
const RA = new Vec3();
const RB = new Vec3();

/**
 * Gyroscopic term `ω × Iω` in the body frame for principal inertia `I`: one implicit Newton step, then a rescale that
 * removes the tiny energy gain left by its linearisation error. Explicit integration blows up for fast asymmetric
 * tumbling; here the kinetic energy can never grow.
 */
export function integrateGyroscopic(w: Vec3, I: ReadonlyVec3, h: number): void {
  const { x, y, z } = w;
  const { x: ix, y: iy, z: iz } = I;
  // f = h · ω × Iω
  const fx = h * (y * iz * z - z * iy * y);
  const fy = h * (z * ix * x - x * iz * z);
  const fz = h * (x * iy * y - y * ix * x);
  // J = I + h([ω]× I − [Iω]×)
  const a00 = ix;
  const a01 = h * (-z * iy + iz * z);
  const a02 = h * (y * iz - iy * y);
  const a10 = h * (z * ix - iz * z);
  const a11 = iy;
  const a12 = h * (-x * iz + ix * x);
  const a20 = h * (-y * ix + iy * y);
  const a21 = h * (x * iy - ix * x);
  const a22 = iz;
  const c00 = a11 * a22 - a12 * a21;
  const c01 = a12 * a20 - a10 * a22;
  const c02 = a10 * a21 - a11 * a20;
  const det = a00 * c00 + a01 * c01 + a02 * c02;
  if (Math.abs(det) < 1e-300) return;
  const k = 1 / det;
  const before = ix * x * x + iy * y * y + iz * z * z;
  w.x = x - k * (c00 * fx + (a02 * a21 - a01 * a22) * fy + (a01 * a12 - a02 * a11) * fz);
  w.y = y - k * (c01 * fx + (a00 * a22 - a02 * a20) * fy + (a02 * a10 - a00 * a12) * fz);
  w.z = z - k * (c02 * fx + (a01 * a20 - a00 * a21) * fy + (a00 * a11 - a01 * a10) * fz);
  const after = ix * w.x * w.x + iy * w.y * w.y + iz * w.z * w.z;
  if (after > before) w.scale(Math.sqrt(before / after));
}
