import type { IntList } from '../core/intList';
import type { ReadonlyVec3 } from '../core/math/vec3';

/**
 * Uniform hash grid for dynamic objects, rebuilt every tick by counting sort. Each item is stored once, under the cell
 * of its centre, so queries must be widened by the largest item radius (done here through `maxRadius`).
 */
export class SpatialHash3D {
  private readonly inv: number;
  private mask = 0;
  private start = new Int32Array(1);
  private items = new Int32Array(0);
  private cx = new Int32Array(0);
  private cy = new Int32Array(0);
  private cz = new Int32Array(0);
  private px = new Float64Array(0);
  private py = new Float64Array(0);
  private pz = new Float64Array(0);
  private count = 0;
  private maxRadius = 0;

  constructor(cellSize: number) {
    if (!(cellSize > 0)) throw new Error('SpatialHash3D: cell size must be positive');
    this.inv = 1 / cellSize;
  }

  /** Starts a rebuild for up to `capacity` items. */
  begin(capacity: number): void {
    if (this.px.length < capacity) {
      const n = Math.max(capacity, this.px.length * 2, 64);
      this.items = new Int32Array(n);
      this.cx = new Int32Array(n);
      this.cy = new Int32Array(n);
      this.cz = new Int32Array(n);
      this.px = new Float64Array(n);
      this.py = new Float64Array(n);
      this.pz = new Float64Array(n);
      let buckets = 1;
      while (buckets < n * 2) buckets *= 2;
      this.start = new Int32Array(buckets + 1);
      this.mask = buckets - 1;
    }
    this.count = 0;
    this.maxRadius = 0;
  }

  /** Adds an item; its slot number (insertion order) is what queries return. */
  add(p: ReadonlyVec3, radius: number): number {
    const { x, y, z } = p;
    const i = this.count++;
    this.px[i] = x;
    this.py[i] = y;
    this.pz[i] = z;
    this.cx[i] = Math.floor(x * this.inv);
    this.cy[i] = Math.floor(y * this.inv);
    this.cz[i] = Math.floor(z * this.inv);
    if (radius > this.maxRadius) this.maxRadius = radius;
    return i;
  }

  end(): void {
    const { start, items, count, cx, cy, cz } = this;
    start.fill(0);
    for (let i = 0; i < count; i++) start[this.bucket(cx[i], cy[i], cz[i]) + 1]++;
    for (let b = 1; b < start.length; b++) start[b] += start[b - 1];
    // Filling back to front leaves start[b] at the first slot of bucket b and keeps slots ascending inside it.
    for (let i = count - 1; i >= 0; i--) items[--start[this.bucket(cx[i], cy[i], cz[i]) + 1]] = i;
    for (let b = 0; b < start.length - 1; b++) start[b] = start[b + 1];
    start[start.length - 1] = count;
  }

  /** Appends every slot whose centre lies within `radius + maxRadius` of `p`. */
  query(p: ReadonlyVec3, radius: number, out: IntList): void {
    if (this.count === 0) return;
    const { x, y, z } = p;
    const r = radius + this.maxRadius;
    const r2 = r * r;
    const { inv, start, items, cx, cy, cz, px, py, pz } = this;
    const x0 = Math.floor((x - r) * inv);
    const x1 = Math.floor((x + r) * inv);
    const y0 = Math.floor((y - r) * inv);
    const y1 = Math.floor((y + r) * inv);
    const z0 = Math.floor((z - r) * inv);
    const z1 = Math.floor((z + r) * inv);
    // A huge query would visit more cells than there are items; scanning the items is then cheaper and still exact.
    if ((x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1) > this.count) {
      for (let i = 0; i < this.count; i++) {
        const dx = px[i] - x;
        const dy = py[i] - y;
        const dz = pz[i] - z;
        if (dx * dx + dy * dy + dz * dz <= r2) out.push(i);
      }
      return;
    }
    for (let i = x0; i <= x1; i++) {
      for (let j = y0; j <= y1; j++) {
        for (let k = z0; k <= z1; k++) {
          const b = this.bucket(i, j, k);
          for (let s = start[b]; s < start[b + 1]; s++) {
            const it = items[s];
            // Comparing cell coordinates rejects hash collisions and prevents double reports.
            if (cx[it] !== i || cy[it] !== j || cz[it] !== k) continue;
            const dx = px[it] - x;
            const dy = py[it] - y;
            const dz = pz[it] - z;
            if (dx * dx + dy * dy + dz * dz <= r2) out.push(it);
          }
        }
      }
    }
  }

  private bucket(i: number, j: number, k: number): number {
    return (Math.imul(i, 73856093) ^ Math.imul(j, 19349663) ^ Math.imul(k, 83492791)) & this.mask;
  }
}
