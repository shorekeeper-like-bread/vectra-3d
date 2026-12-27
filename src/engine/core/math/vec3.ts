import type { Quat } from './quat';

export interface ReadonlyVec3 {
  readonly x: number;
  readonly y: number;
  readonly z: number;
}

/** Mutable 3-vector. Every operation writes into `this` and returns it, so hot loops can reuse instances. */
export class Vec3 implements ReadonlyVec3 {
  x: number;
  y: number;
  z: number;

  constructor(x = 0, y = 0, z = 0) {
    this.x = x;
    this.y = y;
    this.z = z;
  }

  set(x: number, y: number, z: number): this {
    this.x = x;
    this.y = y;
    this.z = z;
    return this;
  }

  copy(v: ReadonlyVec3): this {
    this.x = v.x;
    this.y = v.y;
    this.z = v.z;
    return this;
  }

  clone(): Vec3 {
    return new Vec3(this.x, this.y, this.z);
  }

  add(v: ReadonlyVec3): this {
    this.x += v.x;
    this.y += v.y;
    this.z += v.z;
    return this;
  }

  sub(v: ReadonlyVec3): this {
    this.x -= v.x;
    this.y -= v.y;
    this.z -= v.z;
    return this;
  }

  subVectors(a: ReadonlyVec3, b: ReadonlyVec3): this {
    this.x = a.x - b.x;
    this.y = a.y - b.y;
    this.z = a.z - b.z;
    return this;
  }

  addScaled(v: ReadonlyVec3, s: number): this {
    this.x += v.x * s;
    this.y += v.y * s;
    this.z += v.z * s;
    return this;
  }

  scale(s: number): this {
    this.x *= s;
    this.y *= s;
    this.z *= s;
    return this;
  }

  negate(): this {
    return this.set(-this.x, -this.y, -this.z);
  }

  crossVectors(a: ReadonlyVec3, b: ReadonlyVec3): this {
    return this.set(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
  }

  dot(v: ReadonlyVec3): number {
    return this.x * v.x + this.y * v.y + this.z * v.z;
  }

  lengthSq(): number {
    return this.x * this.x + this.y * this.y + this.z * this.z;
  }

  length(): number {
    return Math.sqrt(this.lengthSq());
  }

  distanceTo(v: ReadonlyVec3): number {
    return Math.hypot(this.x - v.x, this.y - v.y, this.z - v.z);
  }

  /** Normalises in place. A vector too short to have a direction becomes zero instead of NaN. */
  normalize(): this {
    const l = this.length();
    return l > 1e-300 ? this.scale(1 / l) : this.set(0, 0, 0);
  }

  clampLength(max: number): this {
    const l2 = this.lengthSq();
    return l2 > max * max ? this.scale(max / Math.sqrt(l2)) : this;
  }

  lerpVectors(a: ReadonlyVec3, b: ReadonlyVec3, t: number): this {
    return this.set(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t);
  }

  applyQuat(q: Quat): this {
    return q.rotate(this, this);
  }

  isFinite(): boolean {
    return Number.isFinite(this.x) && Number.isFinite(this.y) && Number.isFinite(this.z);
  }
}
