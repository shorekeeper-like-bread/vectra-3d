import type { Components } from '../components';
import { Vec3 } from '../core/math/vec3';
import type { StaticWorld } from '../physics/staticWorld';
import { NO_FLY, SOLID } from '../physics/staticWorld';
import { BoxRole, BuildingStyle } from '../procedural/building';
import type { Octree } from './octree';

/** Height above a pad from which the planner's voxels take over from the pad's own column. */
export const APPROACH_HEIGHT = 12;
/** Radius of the air column above a pad that has to be free. */
export const COLUMN_RADIUS = 2.6;

/**
 * Landing pads of the city: a list derived from the static world. A pad is identified by the id of its box, which depends
 * only on the building and its shape, so the ids stored in drones survive unrelated edits and saving.
 */
export class PadRegistry {
  count = 0;
  /** Box ids in ascending order. */
  id = new Int32Array(256);
  /** Centre of the landing surface. */
  x = new Float64Array(256);
  y = new Float64Array(256);
  z = new Float64Array(256);
  /** Pads of vertiports are home pads, all others are drop-off points. */
  home = new Uint8Array(256);
  /** The column above the pad is free up to the ceiling. */
  usable = new Uint8Array(256);

  constructor(private readonly statics: StaticWorld, private readonly c: Components, private readonly tree: Octree) {}

  rebuild(): void {
    const { statics: w, c } = this;
    this.count = 0;
    for (let id = 0; id < w.highWater; id++) {
      if (w.alive[id] === 0 || w.tag[id] !== BoxRole.HELIPAD || (w.flags[id] & SOLID) === 0) continue;
      const k = this.count++;
      if (k === this.id.length) this.grow();
      this.id[k] = id;
      this.x[k] = w.cx[id];
      this.y[k] = w.cy[id] + w.hy[id];
      this.z[k] = w.cz[id];
      this.home[k] = c.building.style[w.owner[id]] === BuildingStyle.VERTIPORT ? 1 : 0;
      this.usable[k] = this.open(k) ? 1 : 0;
    }
  }

  /** List position of a pad, or -1 if there is no such pad any more. */
  find(id: number): number {
    let lo = 0;
    let hi = this.count - 1;
    while (lo <= hi) {
      const mid = (lo + hi) >> 1;
      if (this.id[mid] === id) return mid;
      if (this.id[mid] < id) lo = mid + 1;
      else hi = mid - 1;
    }
    return -1;
  }

  /** List position of a pad that can be used, or -1. */
  findUsable(id: number): number {
    const k = this.find(id);
    return k >= 0 && this.usable[k] === 1 ? k : -1;
  }

  private open(k: number): boolean {
    const top = this.tree.air.y1 * this.tree.leaf - 1;
    if (this.y[k] + APPROACH_HEIGHT + 2 > top) return false;
    // The sphere starts just above the surface it is going to land on.
    A.set(this.x[k], this.y[k] + COLUMN_RADIUS + 0.2, this.z[k]);
    B.set(this.x[k], top, this.z[k]);
    if (this.statics.corridorBlocked(A, B, COLUMN_RADIUS, SOLID | NO_FLY)) return false;
    A.y = this.y[k] + APPROACH_HEIGHT;
    return this.tree.segmentFree(A, B);
  }

  private grow(): void {
    const n = this.id.length * 2;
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
    const id = new Int32Array(n);
    id.set(this.id);
    this.id = id;
    this.x = f64(this.x);
    this.y = f64(this.y);
    this.z = f64(this.z);
    this.home = u8(this.home);
    this.usable = u8(this.usable);
  }
}

const A = new Vec3();
const B = new Vec3();
