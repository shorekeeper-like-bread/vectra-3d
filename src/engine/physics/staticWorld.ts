import { AABB } from '../core/math/aabb';
import type { OBB } from '../core/math/obb';
import { rayLocalBox, RayProbe } from '../core/math/ray';
import type { ReadonlyVec3 } from '../core/math/vec3';
import { Vec3 } from '../core/math/vec3';
import { IntList } from '../core/intList';
import { BVH } from './bvh';
import { closestSegmentBox, pointBoxDistance, sweepSphereBox } from './collision';

/** Collider flags. Physics looks at `SOLID`, navigation at `SOLID | NO_FLY`. */
export const SOLID = 1;
export const NO_FLY = 2;
export const GROUND = 4;

/** Most boxes one owner can have. Box ids are `(owner + 1) · BOXES_PER_OWNER + ordinal`. */
export const BOXES_PER_OWNER = 16;

export class StaticHit {
  /** Box id, or -1 */
  box = -1;
  /** Distance along the ray, or fraction of the sweep */
  t = 0;
  readonly normal = new Vec3();
}

/**
 * Every immovable collider: boxes rotated about +Y, indexed by a BVH that is updated in place by edits. Rendering,
 * physics, LiDAR and navigation all read this one list, so they cannot disagree about where a wall is.
 *
 * The id of a box follows from its owner and its position among the owner's boxes, never from the edit history. Contacts
 * are processed in id order, so a loaded scene has to hand out the same ids as the running one it was saved from.
 */
export class StaticWorld {
  readonly bvh = new BVH(4096);
  /** One past the highest box id in use. */
  highWater = 0;
  alive = new Uint8Array(4096);
  flags = new Uint8Array(4096);
  /** Entity index that owns the box, or -1. */
  owner = new Int32Array(4096);
  /** What the box is to its owner. The physics never looks at it. */
  tag = new Uint8Array(4096);
  cx = new Float64Array(4096);
  cy = new Float64Array(4096);
  cz = new Float64Array(4096);
  hx = new Float64Array(4096);
  hy = new Float64Array(4096);
  hz = new Float64Array(4096);
  cos = new Float64Array(4096);
  sin = new Float64Array(4096);
  /** Result of the last raycast or sweep. */
  readonly hit = new StaticHit();

  private bulk = false;

  get version(): number {
    return this.bvh.version;
  }

  /** Adds many boxes with one SAH build at the end instead of one insertion each. */
  bulkLoad(fill: () => void): void {
    this.bulk = true;
    try {
      fill();
    } finally {
      this.bulk = false;
    }
    const ids: number[] = [];
    for (let i = 0; i < this.highWater; i++) if (this.alive[i] === 1) ids.push(i);
    this.bvh.build(ids, BOX, (i, out) => this.boundsOf(i, out));
  }

  clear(): void {
    this.alive.fill(0);
    this.highWater = 0;
    this.bvh.clear();
  }

  addBox(
    cx: number, cy: number, cz: number,
    hx: number, hy: number, hz: number,
    yaw: number, flags: number, owner: number, tag = 0,
  ): number {
    if (!(hx > 0 && hy > 0 && hz > 0) || !Number.isFinite(cx + cy + cz + hx + hy + hz + yaw)) {
      throw new Error(`StaticWorld: invalid box (${cx}, ${cy}, ${cz}) half (${hx}, ${hy}, ${hz}) yaw ${yaw}`);
    }
    const first = (owner + 1) * BOXES_PER_OWNER;
    while (first + BOXES_PER_OWNER > this.alive.length) this.grow();
    let id = first;
    while (id < first + BOXES_PER_OWNER && this.alive[id] === 1) id++;
    if (id === first + BOXES_PER_OWNER) throw new Error(`StaticWorld: owner ${owner} has more than ${BOXES_PER_OWNER} boxes`);
    this.highWater = Math.max(this.highWater, id + 1);
    this.alive[id] = 1;
    this.flags[id] = flags;
    this.owner[id] = owner;
    this.tag[id] = tag;
    this.cx[id] = cx;
    this.cy[id] = cy;
    this.cz[id] = cz;
    this.hx[id] = hx;
    this.hy[id] = hy;
    this.hz[id] = hz;
    this.cos[id] = Math.cos(yaw);
    this.sin[id] = Math.sin(yaw);
    if (!this.bulk) this.bvh.insert(id, this.boundsOf(id, BOX));
    return id;
  }

  /** Ids of the boxes of an entity, in the order they were added. */
  boxesOf(owner: number): number[] {
    const ids: number[] = [];
    const first = (owner + 1) * BOXES_PER_OWNER;
    for (let id = first; id < Math.min(first + BOXES_PER_OWNER, this.highWater); id++) if (this.alive[id] === 1) ids.push(id);
    return ids;
  }

  /** Removes every box of an entity. */
  removeOwner(owner: number): void {
    for (const id of this.boxesOf(owner)) {
      this.bvh.remove(id);
      this.alive[id] = 0;
    }
    while (this.highWater > 0 && this.alive[this.highWater - 1] === 0) this.highWater--;
  }

  boundsOf(id: number, out: AABB): AABB {
    const c = Math.abs(this.cos[id]);
    const s = Math.abs(this.sin[id]);
    const ex = c * this.hx[id] + s * this.hz[id];
    const ez = s * this.hx[id] + c * this.hz[id];
    return out.set(
      this.cx[id] - ex, this.cy[id] - this.hy[id], this.cz[id] - ez,
      this.cx[id] + ex, this.cy[id] + this.hy[id], this.cz[id] + ez,
    );
  }

  getOBB(id: number, out: OBB): OBB {
    return out.setYaw(
      this.cx[id], this.cy[id], this.cz[id],
      this.hx[id], this.hy[id], this.hz[id],
      this.cos[id], this.sin[id],
    );
  }

  /** Boxes whose bounds touch the region and that carry any flag of `mask`, in ascending id order. */
  queryRegion(region: AABB, mask: number, out: IntList): IntList {
    CANDIDATES.clear();
    this.bvh.queryAABB(region, CANDIDATES);
    CANDIDATES.sort();
    for (let i = 0; i < CANDIDATES.length; i++) {
      const id = CANDIDATES.data[i];
      if ((this.flags[id] & mask) !== 0) out.push(id);
    }
    return out;
  }

  /** Closest hit of a ray with unit direction `d` within `tMax`. The result is in `hit`. */
  raycast(o: ReadonlyVec3, d: ReadonlyVec3, tMax: number, mask: number): boolean {
    const probe = this.start(o, d, mask);
    probe.limit = tMax;
    probe.radius = 0;
    const id = this.bvh.raycast(o, d, probe, this.rayLeaf);
    this.hit.box = id;
    this.hit.t = probe.limit;
    if (id < 0) return false;
    LP.copy(o).addScaled(d, probe.limit);
    this.toLocal(id, LP, LP);
    this.loadHalf(id);
    surfaceNormal(LP, HALF, LN);
    this.normalToWorld(id);
    return true;
  }

  /**
   * First contact of a sphere of radius `r` moving from `p` by `d`. `hit.t` is the fraction of `d` travelled,
   * `hit.normal` the surface normal.
   */
  sweepSphere(p: ReadonlyVec3, d: ReadonlyVec3, r: number, mask: number): boolean {
    const probe = this.start(p, d, mask);
    probe.limit = 1;
    probe.radius = r;
    const id = this.bvh.raycast(p, d, probe, this.sweepLeaf);
    this.hit.box = id;
    this.hit.t = probe.limit;
    if (id < 0) return false;
    this.sweepLeaf(id, probe); // the traversal may have tested other boxes since; recover this one's normal
    this.normalToWorld(id);
    return true;
  }

  /** Is any point of the segment a→b closer than `radius` to a matching box? */
  corridorBlocked(a: ReadonlyVec3, b: ReadonlyVec3, radius: number, mask: number): boolean {
    this.d.subVectors(b, a);
    const probe = this.start(a, this.d, mask);
    probe.limit = 1;
    probe.radius = radius;
    return this.bvh.raycast(a, this.d, probe, this.corridorLeaf, true) >= 0;
  }

  /** Signed distance from a point to a box (`hit.t`) and the outward direction there (`hit.normal`). */
  distanceTo(id: number, p: ReadonlyVec3): StaticHit {
    this.toLocal(id, p, LP);
    this.loadHalf(id);
    this.hit.box = id;
    this.hit.t = pointBoxDistance(LP, HALF, LN);
    this.normalToWorld(id);
    return this.hit;
  }

  private mask = 0;
  private readonly probe = new RayProbe();
  private readonly o = new Vec3();
  private readonly d = new Vec3();

  private start(o: ReadonlyVec3, d: ReadonlyVec3, mask: number): RayProbe {
    this.mask = mask;
    this.o.copy(o);
    this.d.copy(d);
    return this.probe;
  }

  private readonly rayLeaf = (id: number, probe: RayProbe): boolean => {
    if ((this.flags[id] & this.mask) === 0) return false;
    this.toLocal(id, this.o, LP);
    this.dirToLocal(id, this.d, LD);
    this.loadHalf(id);
    return rayLocalBox(LP, LD, HALF, probe);
  };

  private readonly sweepLeaf = (id: number, probe: RayProbe): boolean => {
    if ((this.flags[id] & this.mask) === 0) return false;
    this.toLocal(id, this.o, LP);
    this.dirToLocal(id, this.d, LD);
    this.loadHalf(id);
    return sweepSphereBox(LP, LD, HALF, probe, LN);
  };

  private readonly corridorLeaf = (id: number, probe: RayProbe): boolean => {
    if ((this.flags[id] & this.mask) === 0) return false;
    this.toLocal(id, this.o, LP);
    this.dirToLocal(id, this.d, LD);
    LD.add(LP);
    this.loadHalf(id);
    closestSegmentBox(LP, LD, HALF, LP);
    const x = Math.max(0, Math.abs(LP.x) - HALF.x);
    const y = Math.max(0, Math.abs(LP.y) - HALF.y);
    const z = Math.max(0, Math.abs(LP.z) - HALF.z);
    probe.t = 0;
    return x * x + y * y + z * z < probe.radius * probe.radius;
  };

  private loadHalf(id: number): void {
    HALF.x = this.hx[id];
    HALF.y = this.hy[id];
    HALF.z = this.hz[id];
  }

  private toLocal(id: number, p: ReadonlyVec3, out: Vec3): void {
    const dx = p.x - this.cx[id];
    const dz = p.z - this.cz[id];
    const c = this.cos[id];
    const s = this.sin[id];
    out.y = p.y - this.cy[id];
    out.x = dx * c - dz * s;
    out.z = dx * s + dz * c;
  }

  private dirToLocal(id: number, d: ReadonlyVec3, out: Vec3): void {
    const c = this.cos[id];
    const s = this.sin[id];
    out.x = d.x * c - d.z * s;
    out.y = d.y;
    out.z = d.x * s + d.z * c;
  }

  /** Rotates the local normal `LN` into `hit.normal`. */
  private normalToWorld(id: number): void {
    const c = this.cos[id];
    const s = this.sin[id];
    const n = this.hit.normal;
    n.x = LN.x * c + LN.z * s;
    n.y = LN.y;
    n.z = -LN.x * s + LN.z * c;
  }

  private grow(): void {
    const n = this.alive.length * 2;
    const f64 = (a: Float64Array): Float64Array<ArrayBuffer> => {
      const b = new Float64Array(n);
      b.set(a);
      return b;
    };
    const u8 = (a: Uint8Array): Uint8Array<ArrayBuffer> => {
      const b = new Uint8Array(n);
      b.set(a);
      return b;
    };
    this.alive = u8(this.alive);
    this.flags = u8(this.flags);
    this.tag = u8(this.tag);
    const owner = new Int32Array(n);
    owner.set(this.owner);
    this.owner = owner;
    this.cx = f64(this.cx);
    this.cy = f64(this.cy);
    this.cz = f64(this.cz);
    this.hx = f64(this.hx);
    this.hy = f64(this.hy);
    this.hz = f64(this.hz);
    this.cos = f64(this.cos);
    this.sin = f64(this.sin);
  }
}

/** Normal of the box face nearest to a point on (or numerically near) the surface. */
function surfaceNormal(p: ReadonlyVec3, h: ReadonlyVec3, n: Vec3): void {
  const x = Math.abs(p.x) - h.x;
  const y = Math.abs(p.y) - h.y;
  const z = Math.abs(p.z) - h.z;
  if (x >= y && x >= z) n.set(p.x < 0 ? -1 : 1, 0, 0);
  else if (y >= z) n.set(0, p.y < 0 ? -1 : 1, 0);
  else n.set(0, 0, p.z < 0 ? -1 : 1);
}

const BOX = new AABB();
const CANDIDATES = new IntList(256);
const HALF = new Vec3();
const LP = new Vec3();
const LD = new Vec3();
const LN = new Vec3();
