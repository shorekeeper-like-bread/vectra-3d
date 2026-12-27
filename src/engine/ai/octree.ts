import { IntList } from '../core/intList';
import { AABB } from '../core/math/aabb';
import type { ReadonlyVec3 } from '../core/math/vec3';
import type { Vec3 } from '../core/math/vec3';
import type { StaticWorld } from '../physics/staticWorld';
import { GROUND, NO_FLY, SOLID } from '../physics/staticWorld';

/** Node states. Anything ≥ 0 is the index of the first of eight children. */
export const FREE = -1;
export const OCCUPIED = -2;

export interface AirspaceOptions {
  /** Half extents of the airspace around the origin, in metres. */
  readonly halfX: number;
  readonly halfZ: number;
  readonly floor: number;
  readonly ceiling: number;
  /** Side of the smallest voxel. */
  readonly leaf: number;
  /** Distance kept from every box. */
  readonly clearance: number;
}

export const DEFAULT_AIRSPACE = { floor: 8, ceiling: 320, leaf: 4, clearance: 4 } as const;

/** Free voxels are not merged beyond this size, so that the planner has something to choose from in open air. */
const MAX_FREE = 32;
const BITS = 10;
const MASK = (1 << BITS) - 1;
/** Overlaps thinner than this many metres are rounding, not contact. */
const SLIVER = 1e-9;

/** Bounds in whole voxels, upper ends excluded. */
interface CellBox {
  x0: number;
  y0: number;
  z0: number;
  x1: number;
  y1: number;
  z1: number;
}

/**
 * Sparse voxel octree of the airspace. A voxel is occupied when it touches a solid box or a no-fly zone inflated by
 * `clearance`, or when it lies outside the airspace; everything else is free. Hence every point of a segment through free
 * voxels is at least `clearance` away from every wall.
 *
 * The tree is canonical: equal children always merge, and nodes are renumbered breadth-first after every change. Its
 * content and its node ids therefore depend on the boxes alone, not on the order in which they were edited.
 */
export class Octree {
  readonly leaf: number;
  readonly clearance: number;
  /** Voxels per side of the root cube, a power of two. */
  readonly cells: number;
  readonly originX: number;
  readonly originY = 0;
  readonly originZ: number;
  readonly air: Readonly<CellBox>;

  /** Per node: state, min corner packed as x | y << 10 | z << 20, and log2 of the side, all in voxels. */
  child: Int32Array;
  cell: Int32Array;
  scale: Uint8Array;
  count = 1;
  version = 0;
  /** Nodes visited by the last update. */
  visited = 0;

  /** Boxes grow by `clearance` along their own axes, so the bounds of a rotated one grow by up to √2 times that. */
  private readonly reach: number;
  private spare: Int32Array;
  private readonly rootScale: number;
  private readonly freeScale: number;
  private top = 1;
  private freeBlock = 0;
  private pool = new Int32Array(1 << 16);
  private readonly dirty: CellBox = { x0: 0, y0: 0, z0: 0, x1: 0, y1: 0, z1: 0 };
  private readonly stack = new IntList(256);

  constructor(private readonly world: StaticWorld, options: AirspaceOptions) {
    const { halfX, halfZ, floor, ceiling, leaf, clearance } = options;
    if (!(leaf > 0 && clearance >= 0 && ceiling > floor && halfX > 0 && halfZ > 0)) throw new Error('Octree: invalid airspace');
    this.leaf = leaf;
    this.clearance = clearance;
    this.reach = clearance * Math.SQRT2;
    const nx = Math.ceil(halfX / leaf);
    const nz = Math.ceil(halfZ / leaf);
    let scale = 1;
    while (1 << scale < Math.max(2 * nx, 2 * nz, Math.ceil(ceiling / leaf))) scale++;
    if (scale > BITS) throw new Error('Octree: airspace too large for this voxel size');
    this.rootScale = scale;
    this.cells = 1 << scale;
    this.freeScale = Math.max(0, Math.floor(Math.log2(MAX_FREE / leaf)));
    this.originX = this.originZ = (-this.cells * leaf) / 2;
    const mid = this.cells / 2;
    this.air = { x0: mid - nx, x1: mid + nx, z0: mid - nz, z1: mid + nz, y0: Math.ceil(floor / leaf), y1: Math.floor(ceiling / leaf) };
    this.child = new Int32Array(1 << 16);
    this.spare = new Int32Array(1 << 16);
    this.cell = new Int32Array(1 << 16);
    this.scale = new Uint8Array(1 << 16);
    this.child[0] = FREE;
    this.rebuild();
  }

  /** Voxelises everything from scratch. */
  rebuild(): void {
    this.child[0] = FREE;
    this.top = 1;
    this.freeBlock = 0;
    const { dirty, cells } = this;
    dirty.x0 = dirty.y0 = dirty.z0 = 0;
    dirty.x1 = dirty.y1 = dirty.z1 = cells;
    this.voxelise();
  }

  /** Voxelises only what boxes inside `region` can influence. Call it with the union of the old and the new bounds. */
  update(region: AABB): void {
    const { dirty, cells, leaf, clearance, reach } = this;
    const lo = (v: number): number => Math.max(0, Math.floor(v / leaf));
    const hi = (v: number): number => Math.min(cells, Math.ceil(v / leaf));
    dirty.x0 = lo(region.minX - reach - this.originX);
    dirty.y0 = lo(region.minY - clearance - this.originY);
    dirty.z0 = lo(region.minZ - reach - this.originZ);
    dirty.x1 = hi(region.maxX + reach - this.originX);
    dirty.y1 = hi(region.maxY + clearance - this.originY);
    dirty.z1 = hi(region.maxZ + reach - this.originZ);
    if (dirty.x0 >= dirty.x1 || dirty.y0 >= dirty.y1 || dirty.z0 >= dirty.z1) return;
    this.voxelise();
  }

  private voxelise(): void {
    const { dirty, leaf, clearance, reach, world } = this;
    REGION.set(
      this.originX + dirty.x0 * leaf - reach, dirty.y0 * leaf - clearance, this.originZ + dirty.z0 * leaf - reach,
      this.originX + dirty.x1 * leaf + reach, dirty.y1 * leaf + clearance, this.originZ + dirty.z1 * leaf + reach,
    );
    world.queryRegion(REGION, SOLID | NO_FLY, FOUND.clear());
    let n = 0;
    if (this.pool.length < FOUND.length * 2) this.pool = new Int32Array(FOUND.length * 4);
    for (let k = 0; k < FOUND.length; k++) {
      if ((world.flags[FOUND.data[k]] & GROUND) === 0) this.pool[n++] = FOUND.data[k];
    }
    this.visited = 0;
    // Not one statement: `refine` may replace the array that the assignment would write to.
    const root = this.refine(this.child[0], 0, 0, 0, this.cells, 0, n);
    this.child[0] = root;
    this.renumber();
    this.version++;
  }

  /**
   * New state of the cube with min corner (x, y, z) and side s. `pool[from..to)` holds every box that can touch the part
   * of the cube inside the dirty region. All arguments are small integers, which keeps the recursion free of garbage.
   */
  private refine(state: number, x: number, y: number, z: number, s: number, from: number, to: number): number {
    const { dirty: d, air: a } = this;
    if (x >= d.x1 || x + s <= d.x0 || y >= d.y1 || y + s <= d.y0 || z >= d.z1 || z + s <= d.z0) return state;
    this.visited++;
    if (x >= a.x1 || x + s <= a.x0 || y >= a.y1 || y + s <= a.y0 || z >= a.z1 || z + s <= a.z0) return this.become(state, OCCUPIED);
    if (this.pool.length < to + (to - from)) {
      const pool = new Int32Array(this.pool.length * 2);
      pool.set(this.pool);
      this.pool = pool;
    }
    let end = to;
    for (let k = from; k < to; k++) {
      const id = this.pool[k];
      const c = this.classify(id, x, y, z, s);
      if (c === 2) return this.become(state, OCCUPIED);
      if (c === 1) this.pool[end++] = id;
    }
    const whole =
      x >= d.x0 && x + s <= d.x1 && y >= d.y0 && y + s <= d.y1 && z >= d.z0 && z + s <= d.z1 &&
      x >= a.x0 && x + s <= a.x1 && y >= a.y0 && y + s <= a.y1 && z >= a.z0 && z + s <= a.z1;
    const mergeable = s <= 1 << this.freeScale;
    if (whole && end === to && mergeable) return this.become(state, FREE);
    if (s === 1) return OCCUPIED;

    const h = s >> 1;
    const block = state >= 0 ? state : this.allocate(state);
    for (let k = 0; k < 8; k++) {
      const next = this.refine(this.child[block + k], x + (k & 1) * h, y + ((k >> 1) & 1) * h, z + (k >> 2) * h, h, to, end);
      this.child[block + k] = next;
    }
    const first = this.child[block];
    if (first >= 0 || (first === FREE && !mergeable)) return block;
    for (let k = 1; k < 8; k++) if (this.child[block + k] !== first) return block;
    this.release(block);
    return first;
  }

  /** 0: the inflated box does not touch the cube, 1: it does, 2: it covers the cube. */
  private classify(id: number, x: number, y: number, z: number, s: number): number {
    const { world: w, leaf, clearance } = this;
    const half = (s * leaf) / 2;
    const dy = Math.abs(y * leaf + half - w.cy[id]);
    const hy = w.hy[id] + clearance;
    if (dy >= hy + half - SLIVER) return 0;
    const dx = this.originX + x * leaf + half - w.cx[id];
    const dz = this.originZ + z * leaf + half - w.cz[id];
    const c = w.cos[id];
    const n = w.sin[id];
    const ac = Math.abs(c);
    const an = Math.abs(n);
    const hx = w.hx[id] + clearance;
    const hz = w.hz[id] + clearance;
    const reach = half * (ac + an);
    const lx = Math.abs(dx * c - dz * n);
    const lz = Math.abs(dx * n + dz * c);
    if (lx >= hx + reach - SLIVER || lz >= hz + reach - SLIVER) return 0;
    if (Math.abs(dx) >= ac * hx + an * hz + half - SLIVER || Math.abs(dz) >= an * hx + ac * hz + half - SLIVER) return 0;
    return dy + half <= hy && lx + reach <= hx && lz + reach <= hz ? 2 : 1;
  }

  private become(state: number, next: number): number {
    if (state >= 0) this.release(state);
    return next;
  }

  /** Eight children that all inherit the state of their parent. */
  private allocate(state: number): number {
    let block = this.freeBlock;
    if (block > 0) this.freeBlock = this.child[block];
    else {
      block = this.top;
      this.top += 8;
      if (this.top > this.child.length) {
        const child = new Int32Array(this.child.length * 2);
        child.set(this.child);
        this.child = child;
      }
    }
    this.child.fill(state, block, block + 8);
    return block;
  }

  private release(block: number): void {
    for (let k = 0; k < 8; k++) if (this.child[block + k] >= 0) this.release(this.child[block + k]);
    this.child[block] = this.freeBlock;
    this.freeBlock = block;
  }

  /** Copies the tree breadth-first: ids become canonical, siblings stay together and holes disappear. */
  private renumber(): void {
    const old = this.child;
    if (this.spare.length < old.length) this.spare = new Int32Array(old.length);
    if (this.cell.length < old.length) {
      this.cell = new Int32Array(old.length);
      this.scale = new Uint8Array(old.length);
    }
    const { spare: child, cell, scale } = this;
    child[0] = old[0];
    cell[0] = 0;
    scale[0] = this.rootScale;
    let n = 1;
    for (let i = 0; i < n; i++) {
      const block = child[i];
      if (block < 0) continue;
      const s = scale[i] - 1;
      const corner = cell[i];
      for (let k = 0; k < 8; k++) {
        child[n + k] = old[block + k];
        cell[n + k] = corner + (((k & 1) | (((k >> 1) & 1) << BITS) | ((k >> 2) << (2 * BITS))) << s);
        scale[n + k] = s;
      }
      child[i] = n;
      n += 8;
    }
    this.count = n;
    this.top = n;
    this.freeBlock = 0;
    this.child = child;
    this.spare = old;
  }

  /** Node of the leaf that contains a point, or -1 outside the root cube. */
  locate(p: ReadonlyVec3): number {
    const { child, cells, leaf } = this;
    const x = Math.floor((p.x - this.originX) / leaf);
    const y = Math.floor((p.y - this.originY) / leaf);
    const z = Math.floor((p.z - this.originZ) / leaf);
    if (!(x >= 0 && x < cells && y >= 0 && y < cells && z >= 0 && z < cells)) return -1;
    let node = 0;
    for (let s = this.rootScale - 1; child[node] >= 0; s--) {
      node = child[node] + (((x >> s) & 1) | (((y >> s) & 1) << 1) | (((z >> s) & 1) << 2));
    }
    return node;
  }

  isFree(p: ReadonlyVec3): boolean {
    const node = this.locate(p);
    return node >= 0 && this.child[node] === FREE;
  }

  center(node: number, out: Vec3): Vec3 {
    const c = this.cell[node];
    const half = (1 << this.scale[node]) / 2;
    out.x = this.originX + ((c & MASK) + half) * this.leaf;
    out.y = this.originY + (((c >> BITS) & MASK) + half) * this.leaf;
    out.z = this.originZ + ((c >> (2 * BITS)) + half) * this.leaf;
    return out;
  }

  /** Bounds of a node in metres. */
  boundsOf(node: number, out: AABB): AABB {
    const c = this.cell[node];
    const side = (1 << this.scale[node]) * this.leaf;
    const x = this.originX + (c & MASK) * this.leaf;
    const y = this.originY + ((c >> BITS) & MASK) * this.leaf;
    const z = this.originZ + (c >> (2 * BITS)) * this.leaf;
    return out.set(x, y, z, x + side, y + side, z + side);
  }

  /**
   * Is the whole segment inside free voxels? Walks from leaf to leaf along integer voxel coordinates, so it can neither
   * skip a voxel nor get stuck on rounding.
   */
  segmentFree(a: ReadonlyVec3, b: ReadonlyVec3): boolean {
    const { child, cells, leaf, originX, originY, originZ } = this;
    const ax = (a.x - originX) / leaf;
    const ay = (a.y - originY) / leaf;
    const az = (a.z - originZ) / leaf;
    const dx = (b.x - originX) / leaf - ax;
    const dy = (b.y - originY) / leaf - ay;
    const dz = (b.z - originZ) / leaf - az;
    if (!(Math.abs(dx) + Math.abs(dy) + Math.abs(dz) < Infinity)) return false;
    let x = Math.floor(ax);
    let y = Math.floor(ay);
    let z = Math.floor(az);
    for (;;) {
      if (!(x >= 0 && x < cells && y >= 0 && y < cells && z >= 0 && z < cells)) return false;
      let state = child[0];
      let s = cells;
      let nx = 0;
      let ny = 0;
      let nz = 0;
      while (state >= 0) {
        s >>= 1;
        if (x >= nx + s) {
          nx += s;
          state += 1;
        }
        if (y >= ny + s) {
          ny += s;
          state += 2;
        }
        if (z >= nz + s) {
          nz += s;
          state += 4;
        }
        state = child[state];
      }
      if (state === OCCUPIED) return false;
      // Where does the segment leave this leaf?
      let t = 1;
      let axis = -1;
      if (dx !== 0) {
        const u = ((dx > 0 ? nx + s : nx) - ax) / dx;
        if (u < t) {
          t = u;
          axis = 0;
        }
      }
      if (dy !== 0) {
        const u = ((dy > 0 ? ny + s : ny) - ay) / dy;
        if (u < t) {
          t = u;
          axis = 1;
        }
      }
      if (dz !== 0) {
        const u = ((dz > 0 ? nz + s : nz) - az) / dz;
        if (u < t) {
          t = u;
          axis = 2;
        }
      }
      if (axis < 0) return true;
      x = axis === 0 ? (dx > 0 ? nx + s : nx - 1) : Math.min(nx + s - 1, Math.max(nx, Math.floor(ax + dx * t)));
      y = axis === 1 ? (dy > 0 ? ny + s : ny - 1) : Math.min(ny + s - 1, Math.max(ny, Math.floor(ay + dy * t)));
      z = axis === 2 ? (dz > 0 ? nz + s : nz - 1) : Math.min(nz + s - 1, Math.max(nz, Math.floor(az + dz * t)));
    }
  }

  /** Appends all free leaves that share a face, or part of one, with a leaf. */
  neighbours(node: number, out: IntList): void {
    const { child, cells, stack, rootScale } = this;
    const c = this.cell[node];
    const scale = this.scale[node];
    const side = 1 << scale;
    for (let dir = 0; dir < 6; dir++) {
      const step = (dir & 1) === 0 ? side : -side;
      const axis = dir >> 1;
      const x = (c & MASK) + (axis === 0 ? step : 0);
      const y = ((c >> BITS) & MASK) + (axis === 1 ? step : 0);
      const z = (c >> (2 * BITS)) + (axis === 2 ? step : 0);
      if (x < 0 || y < 0 || z < 0 || x >= cells || y >= cells || z >= cells) continue;
      let n = 0;
      for (let s = rootScale - 1; s >= scale && child[n] >= 0; s--) {
        n = child[n] + (((x >> s) & 1) | (((y >> s) & 1) << 1) | (((z >> s) & 1) << 2));
      }
      if (child[n] === FREE) out.push(n);
      if (child[n] < 0) continue;
      // Smaller nodes on the other side: walk down the four children at the shared face.
      const bit = 1 << axis;
      const near = (dir & 1) === 0 ? 0 : bit;
      stack.clear();
      stack.push(child[n]);
      while (stack.length > 0) {
        const block = stack.pop();
        for (let k = 0; k < 8; k++) {
          if ((k & bit) !== near) continue;
          const state = child[block + k];
          if (state === FREE) out.push(block + k);
          else if (state >= 0) stack.push(state);
        }
      }
    }
  }

  /**
   * Point nearest to `p` that lies `margin` metres deep inside a free leaf and passes `accept`. Returns false if there is
   * none within `reach`.
   */
  nearestFree(p: ReadonlyVec3, reach: number, margin: number, accept: (q: ReadonlyVec3) => boolean, out: Vec3): boolean {
    const { child } = this;
    let best = reach * reach;
    let found = false;
    const visit = (node: number): void => {
      const state = child[node];
      if (state === OCCUPIED) return;
      this.boundsOf(node, BOX);
      const m = state === FREE ? margin : 0;
      const x = Math.min(BOX.maxX - m, Math.max(BOX.minX + m, p.x));
      const y = Math.min(BOX.maxY - m, Math.max(BOX.minY + m, p.y));
      const z = Math.min(BOX.maxZ - m, Math.max(BOX.minZ + m, p.z));
      const d2 = (x - p.x) ** 2 + (y - p.y) ** 2 + (z - p.z) ** 2;
      if (!(d2 < best)) return;
      if (state === FREE) {
        const { x: ox, y: oy, z: oz } = out;
        if (accept(out.set(x, y, z))) {
          best = d2;
          found = true;
        } else out.set(ox, oy, oz);
        return;
      }
      // Nearest octant first: the others are usually pruned.
      const half = ((1 << this.scale[node]) * this.leaf) / 2;
      const first = (p.x > BOX.minX + half ? 1 : 0) | (p.y > BOX.minY + half ? 2 : 0) | (p.z > BOX.minZ + half ? 4 : 0);
      for (const flip of ORDER) visit(state + (first ^ flip));
    };
    visit(0);
    return found;
  }

  /** Calls `fn` for every leaf whose cube touches the region. */
  forEachLeaf(region: AABB, fn: (node: number, state: number) => void): void {
    const { child, stack } = this;
    stack.clear();
    stack.push(0);
    while (stack.length > 0) {
      const node = stack.pop();
      if (!this.boundsOf(node, BOX).intersects(region)) continue;
      if (child[node] < 0) fn(node, child[node]);
      else for (let k = 7; k >= 0; k--) stack.push(child[node] + k);
    }
  }
}

/** Octants by distance from the nearest one: itself, the face neighbours, the edge neighbours, the opposite corner. */
const ORDER = [0, 1, 2, 4, 3, 5, 6, 7] as const;
const FOUND = new IntList(1024);
const REGION = new AABB();
const BOX = new AABB();
