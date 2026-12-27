import type { AABB } from './aabb';
import type { OBB } from './obb';
import type { ReadonlyVec3 } from './vec3';
import { Vec3 } from './vec3';

/**
 * State shared by a ray query and its leaf tests. Numbers travel through an object because V8 boxes every double that
 * crosses a call it does not inline, and queries run thousands of times per tick.
 */
export class RayProbe {
  /** Search limit. A finished query leaves the distance of the closest hit here. */
  limit = Infinity;
  /** Distance found by the last successful leaf test. */
  t = 0;
  /** Radius of the swept sphere, 0 for a plain ray. */
  radius = 0;
}

/**
 * Ray against the slab box centred on the origin with half extents `h`. On a hit within `probe.limit` the entry
 * distance (0 when starting inside) is stored in `probe.t`.
 */
export function rayLocalBox(o: ReadonlyVec3, d: ReadonlyVec3, h: ReadonlyVec3, probe: RayProbe): boolean {
  let t0 = 0;
  let t1 = probe.limit;
  if (d.x === 0) {
    if (!(Math.abs(o.x) <= h.x)) return false;
  } else {
    const i = 1 / d.x;
    const u = (-h.x - o.x) * i;
    const v = (h.x - o.x) * i;
    t0 = Math.max(t0, Math.min(u, v));
    t1 = Math.min(t1, Math.max(u, v));
  }
  if (d.y === 0) {
    if (!(Math.abs(o.y) <= h.y)) return false;
  } else {
    const i = 1 / d.y;
    const u = (-h.y - o.y) * i;
    const v = (h.y - o.y) * i;
    t0 = Math.max(t0, Math.min(u, v));
    t1 = Math.min(t1, Math.max(u, v));
  }
  if (d.z === 0) {
    if (!(Math.abs(o.z) <= h.z)) return false;
  } else {
    const i = 1 / d.z;
    const u = (-h.z - o.z) * i;
    const v = (h.z - o.z) * i;
    t0 = Math.max(t0, Math.min(u, v));
    t1 = Math.min(t1, Math.max(u, v));
  }
  if (!(t0 <= t1)) return false;
  probe.t = t0;
  return true;
}

/** Half line with a unit direction. Intersections return the entry distance, 0 when starting inside, -1 on a miss. */
export class Ray {
  readonly origin = new Vec3();
  readonly dir = new Vec3(0, 0, 1);

  set(ox: number, oy: number, oz: number, dx: number, dy: number, dz: number): this {
    this.origin.set(ox, oy, oz);
    this.dir.set(dx, dy, dz).normalize();
    return this;
  }

  at<T extends Vec3>(t: number, out: T): T {
    out.x = this.origin.x + this.dir.x * t;
    out.y = this.origin.y + this.dir.y * t;
    out.z = this.origin.z + this.dir.z * t;
    return out;
  }

  intersectAABB(b: AABB, tMax = Infinity): number {
    const cx = (b.minX + b.maxX) / 2;
    const cy = (b.minY + b.maxY) / 2;
    const cz = (b.minZ + b.maxZ) / 2;
    O.set(this.origin.x - cx, this.origin.y - cy, this.origin.z - cz);
    H.set(b.maxX - cx, b.maxY - cy, b.maxZ - cz);
    PROBE.limit = tMax;
    return rayLocalBox(O, this.dir, H, PROBE) ? PROBE.t : -1;
  }

  intersectOBB(b: OBB, tMax = Infinity): number {
    b.toLocal(this.origin, O);
    D.set(this.dir.dot(b.ax), this.dir.dot(b.ay), this.dir.dot(b.az));
    PROBE.limit = tMax;
    return rayLocalBox(O, D, b.half, PROBE) ? PROBE.t : -1;
  }

  /** Intersection with the horizontal plane at height `y`. */
  intersectPlaneY(y: number): number {
    if (this.dir.y === 0) return -1;
    const t = (y - this.origin.y) / this.dir.y;
    return t >= 0 ? t : -1;
  }
}

const PROBE = new RayProbe();
const O = new Vec3();
const D = new Vec3();
const H = new Vec3();
