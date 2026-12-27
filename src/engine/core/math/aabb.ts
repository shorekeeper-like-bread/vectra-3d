import type { ReadonlyVec3 } from './vec3';

/** Axis-aligned box stored as six scalars; an empty box has min = +∞, max = −∞. */
export class AABB {
  minX = Infinity;
  minY = Infinity;
  minZ = Infinity;
  maxX = -Infinity;
  maxY = -Infinity;
  maxZ = -Infinity;

  set(minX: number, minY: number, minZ: number, maxX: number, maxY: number, maxZ: number): this {
    this.minX = minX;
    this.minY = minY;
    this.minZ = minZ;
    this.maxX = maxX;
    this.maxY = maxY;
    this.maxZ = maxZ;
    return this;
  }

  makeEmpty(): this {
    return this.set(Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity);
  }

  copy(b: AABB): this {
    return this.set(b.minX, b.minY, b.minZ, b.maxX, b.maxY, b.maxZ);
  }

  clone(): AABB {
    return new AABB().copy(this);
  }

  setCenterHalf(c: ReadonlyVec3, h: ReadonlyVec3): this {
    return this.set(c.x - h.x, c.y - h.y, c.z - h.z, c.x + h.x, c.y + h.y, c.z + h.z);
  }

  isEmpty(): boolean {
    return this.minX > this.maxX || this.minY > this.maxY || this.minZ > this.maxZ;
  }

  expandPoint(x: number, y: number, z: number): this {
    return this.set(
      Math.min(this.minX, x), Math.min(this.minY, y), Math.min(this.minZ, z),
      Math.max(this.maxX, x), Math.max(this.maxY, y), Math.max(this.maxZ, z),
    );
  }

  union(b: AABB): this {
    return this.set(
      Math.min(this.minX, b.minX), Math.min(this.minY, b.minY), Math.min(this.minZ, b.minZ),
      Math.max(this.maxX, b.maxX), Math.max(this.maxY, b.maxY), Math.max(this.maxZ, b.maxZ),
    );
  }

  inflate(r: number): this {
    return this.set(this.minX - r, this.minY - r, this.minZ - r, this.maxX + r, this.maxY + r, this.maxZ + r);
  }

  /** Touching boxes count as overlapping. */
  intersects(b: AABB): boolean {
    return (
      this.minX <= b.maxX && this.maxX >= b.minX &&
      this.minY <= b.maxY && this.maxY >= b.minY &&
      this.minZ <= b.maxZ && this.maxZ >= b.minZ
    );
  }

  containsPoint(p: ReadonlyVec3): boolean {
    return (
      p.x >= this.minX && p.x <= this.maxX &&
      p.y >= this.minY && p.y <= this.maxY &&
      p.z >= this.minZ && p.z <= this.maxZ
    );
  }

  surfaceArea(): number {
    if (this.isEmpty()) return 0;
    const dx = this.maxX - this.minX;
    const dy = this.maxY - this.minY;
    const dz = this.maxZ - this.minZ;
    return 2 * (dx * dy + dy * dz + dz * dx);
  }

  /** Does the segment a→b touch the box? */
  intersectsSegment(a: ReadonlyVec3, b: ReadonlyVec3): boolean {
    let t0 = 0;
    let t1 = 1;
    const d0 = b.x - a.x;
    if (d0 === 0) {
      if (a.x < this.minX || a.x > this.maxX) return false;
    } else {
      const i = 1 / d0;
      const u = (this.minX - a.x) * i;
      const v = (this.maxX - a.x) * i;
      t0 = Math.max(t0, Math.min(u, v));
      t1 = Math.min(t1, Math.max(u, v));
      if (t0 > t1) return false;
    }
    const d1 = b.y - a.y;
    if (d1 === 0) {
      if (a.y < this.minY || a.y > this.maxY) return false;
    } else {
      const i = 1 / d1;
      const u = (this.minY - a.y) * i;
      const v = (this.maxY - a.y) * i;
      t0 = Math.max(t0, Math.min(u, v));
      t1 = Math.min(t1, Math.max(u, v));
      if (t0 > t1) return false;
    }
    const d2 = b.z - a.z;
    if (d2 === 0) return a.z >= this.minZ && a.z <= this.maxZ;
    const i = 1 / d2;
    const u = (this.minZ - a.z) * i;
    const v = (this.maxZ - a.z) * i;
    return Math.max(t0, Math.min(u, v)) <= Math.min(t1, Math.max(u, v));
  }
}
