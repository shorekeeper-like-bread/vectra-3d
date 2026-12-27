import type { AABB } from './aabb';
import type { Quat } from './quat';
import type { ReadonlyVec3 } from './vec3';
import { Vec3 } from './vec3';

/** Oriented box: centre, half extents and the three world-space unit axes. */
export class OBB {
  readonly center = new Vec3();
  readonly half = new Vec3(0.5, 0.5, 0.5);
  readonly ax = new Vec3(1, 0, 0);
  readonly ay = new Vec3(0, 1, 0);
  readonly az = new Vec3(0, 0, 1);

  set(center: ReadonlyVec3, half: ReadonlyVec3, q: Quat): this {
    this.center.copy(center);
    this.half.copy(half);
    this.ax.set(1, 0, 0).applyQuat(q);
    this.ay.set(0, 1, 0).applyQuat(q);
    this.az.set(0, 0, 1).applyQuat(q);
    return this;
  }

  /** Box rotated about +Y only, from the cosine and sine of its heading. */
  setYaw(cx: number, cy: number, cz: number, hx: number, hy: number, hz: number, cos: number, sin: number): this {
    this.center.set(cx, cy, cz);
    this.half.set(hx, hy, hz);
    this.ax.set(cos, 0, -sin);
    this.ay.set(0, 1, 0);
    this.az.set(sin, 0, cos);
    return this;
  }

  copy(b: OBB): this {
    this.center.copy(b.center);
    this.half.copy(b.half);
    this.ax.copy(b.ax);
    this.ay.copy(b.ay);
    this.az.copy(b.az);
    return this;
  }

  toAABB(out: AABB): AABB {
    const { center: c, half: h, ax, ay, az } = this;
    const ex = Math.abs(ax.x) * h.x + Math.abs(ay.x) * h.y + Math.abs(az.x) * h.z;
    const ey = Math.abs(ax.y) * h.x + Math.abs(ay.y) * h.y + Math.abs(az.y) * h.z;
    const ez = Math.abs(ax.z) * h.x + Math.abs(ay.z) * h.y + Math.abs(az.z) * h.z;
    return out.set(c.x - ex, c.y - ey, c.z - ez, c.x + ex, c.y + ey, c.z + ez);
  }

  /** World → local coordinates. */
  toLocal<T extends Vec3>(p: ReadonlyVec3, out: T): T {
    const dx = p.x - this.center.x;
    const dy = p.y - this.center.y;
    const dz = p.z - this.center.z;
    out.x = dx * this.ax.x + dy * this.ax.y + dz * this.ax.z;
    out.y = dx * this.ay.x + dy * this.ay.y + dz * this.ay.z;
    out.z = dx * this.az.x + dy * this.az.y + dz * this.az.z;
    return out;
  }

  /** Local → world coordinates. */
  toWorld<T extends Vec3>(p: ReadonlyVec3, out: T): T {
    const { x, y, z } = p;
    out.x = this.center.x + this.ax.x * x + this.ay.x * y + this.az.x * z;
    out.y = this.center.y + this.ax.y * x + this.ay.y * y + this.az.y * z;
    out.z = this.center.z + this.ax.z * x + this.ay.z * y + this.az.z * z;
    return out;
  }
}
