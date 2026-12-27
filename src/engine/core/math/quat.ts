import type { ReadonlyVec3, Vec3 } from './vec3';

/** Unit quaternion mapping body to world coordinates. */
export class Quat {
  x: number;
  y: number;
  z: number;
  w: number;

  constructor(x = 0, y = 0, z = 0, w = 1) {
    this.x = x;
    this.y = y;
    this.z = z;
    this.w = w;
  }

  set(x: number, y: number, z: number, w: number): this {
    this.x = x;
    this.y = y;
    this.z = z;
    this.w = w;
    return this;
  }

  identity(): this {
    return this.set(0, 0, 0, 1);
  }

  copy(q: Quat): this {
    return this.set(q.x, q.y, q.z, q.w);
  }

  clone(): Quat {
    return new Quat(this.x, this.y, this.z, this.w);
  }

  lengthSq(): number {
    return this.x * this.x + this.y * this.y + this.z * this.z + this.w * this.w;
  }

  normalize(): this {
    const l = Math.sqrt(this.lengthSq());
    if (!(l > 1e-300)) return this.identity();
    const s = 1 / l;
    return this.set(this.x * s, this.y * s, this.z * s, this.w * s);
  }

  conjugate(): this {
    return this.set(-this.x, -this.y, -this.z, this.w);
  }

  /** this = a ⊗ b (apply b first, then a). Aliasing with either operand is allowed. */
  multiplyQuats(a: Quat, b: Quat): this {
    const { x: ax, y: ay, z: az, w: aw } = a;
    const { x: bx, y: by, z: bz, w: bw } = b;
    return this.set(
      aw * bx + ax * bw + ay * bz - az * by,
      aw * by - ax * bz + ay * bw + az * bx,
      aw * bz + ax * by - ay * bx + az * bw,
      aw * bw - ax * bx - ay * by - az * bz,
    );
  }

  setAxisAngle(ax: number, ay: number, az: number, angle: number): this {
    const l = Math.hypot(ax, ay, az);
    if (!(l > 1e-300)) return this.identity();
    const s = Math.sin(angle / 2) / l;
    return this.set(ax * s, ay * s, az * s, Math.cos(angle / 2));
  }

  setYaw(yaw: number): this {
    return this.set(0, Math.sin(yaw / 2), 0, Math.cos(yaw / 2));
  }

  /** Shortest rotation taking unit vector `u` onto unit vector `v`. */
  setFromTo(u: ReadonlyVec3, v: ReadonlyVec3): this {
    const d = u.x * v.x + u.y * v.y + u.z * v.z;
    if (d < -1 + 1e-12) {
      // Opposite vectors: any perpendicular axis gives a half turn. Pick one that is not parallel to u.
      return Math.abs(u.x) < 0.9
        ? this.setAxisAngle(0, u.z, -u.y, Math.PI)
        : this.setAxisAngle(-u.z, 0, u.x, Math.PI);
    }
    return this.set(u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x, 1 + d).normalize();
  }

  /** out = R(this) · v. `out` may alias `v`. */
  rotate<T extends Vec3>(v: ReadonlyVec3, out: T): T {
    const { x: qx, y: qy, z: qz, w: qw } = this;
    const { x: vx, y: vy, z: vz } = v;
    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);
    out.x = vx + qw * tx + qy * tz - qz * ty;
    out.y = vy + qw * ty + qz * tx - qx * tz;
    out.z = vz + qw * tz + qx * ty - qy * tx;
    return out;
  }

  /** out = R(this)ᵀ · v, i.e. world to body. `out` may alias `v`. */
  rotateInverse<T extends Vec3>(v: ReadonlyVec3, out: T): T {
    const qx = -this.x;
    const qy = -this.y;
    const qz = -this.z;
    const qw = this.w;
    const { x: vx, y: vy, z: vz } = v;
    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);
    out.x = vx + qw * tx + qy * tz - qz * ty;
    out.y = vy + qw * ty + qz * tx - qx * tz;
    out.z = vz + qw * tz + qx * ty - qy * tx;
    return out;
  }

  /** Integrates the constant body-frame angular velocity `omega` over `h` with the exponential map. */
  integrateBody(omega: ReadonlyVec3, h: number): this {
    const { x: wx, y: wy, z: wz } = omega;
    const w = Math.sqrt(wx * wx + wy * wy + wz * wz);
    const half = 0.5 * w * h;
    const k = half < 1e-4 ? 0.5 * h * (1 - (half * half) / 6) : Math.sin(half) / w;
    const ex = wx * k;
    const ey = wy * k;
    const ez = wz * k;
    const ew = Math.cos(half);
    const { x, y, z, w: s } = this;
    return this.set(
      s * ex + x * ew + y * ez - z * ey,
      s * ey - x * ez + y * ew + z * ex,
      s * ez + x * ey - y * ex + z * ew,
      s * ew - x * ex - y * ey - z * ez,
    ).normalize();
  }

  /** Rotation vector (axis · angle, body frame) that takes this attitude to `ref` the short way round. */
  errorTo<T extends Vec3>(ref: Quat, out: T): T {
    const { x: ax, y: ay, z: az, w: aw } = this;
    let ex = aw * ref.x - ax * ref.w - ay * ref.z + az * ref.y;
    let ey = aw * ref.y + ax * ref.z - ay * ref.w - az * ref.x;
    let ez = aw * ref.z - ax * ref.y + ay * ref.x - az * ref.w;
    let ew = aw * ref.w + ax * ref.x + ay * ref.y + az * ref.z;
    if (ew < 0) {
      ex = -ex;
      ey = -ey;
      ez = -ez;
      ew = -ew;
    }
    const n = Math.sqrt(ex * ex + ey * ey + ez * ez);
    const k = n < 1e-9 ? 2 : (2 * Math.atan2(n, ew)) / n;
    out.x = ex * k;
    out.y = ey * k;
    out.z = ez * k;
    return out;
  }

  /** Shortest-arc spherical interpolation, falling back to nlerp when the angle is tiny. */
  slerpQuats(a: Quat, b: Quat, t: number): this {
    let d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    const s = d < 0 ? -1 : 1;
    d = Math.abs(d);
    let ka = 1 - t;
    let kb = t;
    if (d < 0.9995) {
      const th = Math.acos(d);
      const inv = 1 / Math.sin(th);
      ka = Math.sin((1 - t) * th) * inv;
      kb = Math.sin(t * th) * inv;
    }
    kb *= s;
    return this.set(a.x * ka + b.x * kb, a.y * ka + b.y * kb, a.z * ka + b.z * kb, a.w * ka + b.w * kb).normalize();
  }

  /** Display only: x = roll (right side down +), y = pitch (nose up +), z = heading. */
  toRollPitchYaw<T extends Vec3>(out: T): T {
    const { x, y, z, w } = this;
    const fx = 2 * (x * z + w * y);
    const fy = 2 * (y * z - w * x);
    const fz = 1 - 2 * (x * x + y * y);
    const leftY = 2 * (x * y + w * z);
    const upY = 1 - 2 * (x * x + z * z);
    out.x = Math.atan2(leftY, upY);
    out.y = Math.asin(Math.max(-1, Math.min(1, fy)));
    out.z = Math.atan2(fx, fz);
    return out;
  }

  isFinite(): boolean {
    return Number.isFinite(this.x) && Number.isFinite(this.y) && Number.isFinite(this.z) && Number.isFinite(this.w);
  }
}
