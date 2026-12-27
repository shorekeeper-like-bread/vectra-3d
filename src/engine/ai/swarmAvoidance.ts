import type { Components } from '../components';
import type { EventRing } from '../core/events';
import { EventType } from '../core/events';
import { IntList } from '../core/intList';
import { FIXED_DT } from '../core/loop';
import { Vec3 } from '../core/math/vec3';
import { approachSpeed, ControlMode } from '../physics/droneController';
import type { SpatialHash3D } from '../physics/spatialHash';
import type { StaticWorld } from '../physics/staticWorld';
import { NO_FLY, SOLID } from '../physics/staticWorld';
import { VelocityLp } from './velocityLp';

/** Distance that two drones try to keep between their centres. Their hulls touch at 2.4 m at the latest. */
export const SEPARATION = 5.2;
export const NEAR_MISS_DISTANCE = 4;
/** How far drones look for each other, and for how many seconds ahead they plan. */
const RANGE = 55;
const HORIZON = 4;
/** Time in which a separation that is already lost is restored. */
const RECOVERY = 0.6;
/** More than ever matter at once: where many drones converge, the nearest ones are those that fly alongside. */
const MAX_NEIGHBOURS = 20;
/** Slowest top speed granted for getting out of the way, e.g. to a hovering drone. */
const DODGE_SPEED = 6;
const MAX_UP = 7;
const MAX_DOWN = 6;

const WALL_RADIUS = 1.6;
const WALL_MARGIN = 0.2;
const WALL_GAIN = 1.5;
const WALL_BRAKING = 5;
const WALL_ROUNDS = 4;

/** What a drone does about others; written by the mission manager before `run`. */
export const Avoid = {
  /** Does not react. The others give way. */
  NONE: 0,
  /** Keeps clear of everything. */
  FULL: 1,
  /** Like FULL, but close to its landing pad: only walls beside it count. */
  COLUMN: 2,
  /** Like FULL, but on the way out of a no-fly zone or its margin: only solid walls count. */
  ESCAPE: 3,
  /** Comes down wherever it is: does not react to other drones, but keeps off the walls beside it. */
  SINK: 4,
} as const;

/**
 * Local avoidance. Every tick each reacting drone picks the velocity nearest to the one it wants that keeps clear of the
 * velocity obstacles of its neighbours for the next seconds (ORCA in 3D) and that lets it stop before the next wall. All
 * drones decide on the state at the start of the tick, so the result does not depend on their order.
 */
export class SwarmAvoidance {
  /** `Avoid` per entity index. */
  mode = new Uint8Array(1024);
  /** Drones that had to accept a violated plane in the last run. */
  squeezed = 0;
  /** Smallest distance between two flying drones at the start of the last tick, +∞ if there are fewer than two in range. */
  closest = Infinity;

  private readonly lp = new VelocityLp();
  private readonly found = new IntList(64);
  private readonly near = new Int32Array(MAX_NEIGHBOURS);
  private readonly nearD2 = new Float64Array(MAX_NEIGHBOURS);

  /**
   * @param hash positions of all drones at the start of the tick
   * @param slots entity index per entry of the hash
   */
  constructor(
    private readonly c: Components,
    private readonly hash: SpatialHash3D,
    private readonly slots: IntList,
    private readonly statics: StaticWorld,
    private readonly events: EventRing,
  ) {}

  reserve(capacity: number): void {
    if (this.mode.length < capacity) this.mode = new Uint8Array(capacity);
  }

  /** Replaces the velocity reference of every reacting drone by a safe one. */
  run(tick: number): void {
    this.squeezed = 0;
    this.closest = Infinity;
    for (let s = 0; s < this.slots.length; s++) {
      const i = this.slots.data[s];
      if (this.c.control.mode[i] === ControlMode.FLY) this.steer(i, tick);
    }
  }

  private steer(i: number, tick: number): void {
    const { c, lp } = this;
    const { transform: t, control } = c;
    const mode = this.mode[i];
    const count = this.gather(i, tick);
    if (mode === Avoid.NONE) return;
    const p = lp.planes;
    lp.clear();
    p.goal.x = control.rvx[i];
    p.goal.y = control.rvy[i];
    p.goal.z = control.rvz[i];
    p.radius = Math.max(DODGE_SPEED, p.goal.length() + 1);
    let k = lp.slot(true);
    p.nx[k] = p.nz[k] = 0;
    p.ny[k] = 1;
    p.d[k] = -MAX_DOWN;
    k = lp.slot(true);
    p.nx[k] = p.nz[k] = 0;
    p.ny[k] = -1;
    p.d[k] = -MAX_UP;
    if (mode !== Avoid.SINK) for (let n = 0; n < count; n++) this.addDrone(i, this.near[n]);
    lp.solve();

    // Walls: follow the chosen velocity for the stopping distance. If it hits something too fast, forbid that and choose again.
    P.x = t.px[i];
    P.y = t.py[i];
    P.z = t.pz[i];
    const mask = mode === Avoid.ESCAPE || mode === Avoid.SINK ? SOLID : SOLID | NO_FLY;
    const level = mode === Avoid.COLUMN || mode === Avoid.SINK;
    for (let round = 0; round <= WALL_ROUNDS; round++) {
      const { v } = p;
      D.x = v.x;
      D.y = level ? 0 : v.y;
      D.z = v.z;
      const speed = D.length();
      if (speed < 0.05) break;
      const reach = (speed * speed) / (2 * WALL_BRAKING) + 0.4 * speed + 1;
      D.x *= reach / speed;
      D.y *= reach / speed;
      D.z *= reach / speed;
      if (!this.statics.sweepSphere(P, D, WALL_RADIUS, mask)) break;
      const { hit } = this.statics;
      const n = hit.normal;
      const closing = -(D.x * n.x + D.y * n.y + D.z * n.z) * hit.t;
      const limit = approachSpeed(Math.max(0, closing - WALL_MARGIN), WALL_GAIN, WALL_BRAKING);
      const towards = -(v.x * n.x + v.y * n.y + v.z * n.z);
      if (towards <= limit + 1e-6) break;
      if (round === WALL_ROUNDS) {
        v.scale(limit / towards);
        break;
      }
      k = lp.slot(true);
      p.nx[k] = n.x;
      p.ny[k] = n.y;
      p.nz[k] = n.z;
      p.d[k] = -limit;
      lp.solve();
    }
    if (lp.slack > 0.01) this.squeezed++;
    control.rvx[i] = p.v.x;
    control.rvy[i] = p.v.y;
    control.rvz[i] = p.v.z;
  }

  /** Nearest neighbours of drone i, nearest first; ties by entity index. Reports near misses on the way. */
  private gather(i: number, tick: number): number {
    const { found, near, nearD2, slots, events } = this;
    const { transform: t, body: b, control } = this.c;
    P.x = t.px[i];
    P.y = t.py[i];
    P.z = t.pz[i];
    this.hash.query(P, RANGE, found.clear());
    found.sort();
    let count = 0;
    for (let f = 0; f < found.length; f++) {
      const j = slots.data[found.data[f]];
      if (j === i) continue;
      const x = t.px[j] - P.x;
      const y = t.py[j] - P.y;
      const z = t.pz[j] - P.z;
      const d2 = x * x + y * y + z * z;
      if (d2 < this.closest * this.closest && control.mode[j] === ControlMode.FLY) this.closest = Math.sqrt(d2);
      if (d2 < NEAR_MISS_DISTANCE * NEAR_MISS_DISTANCE && i < j && control.mode[j] === ControlMode.FLY) {
        // Only the tick in which the distance falls below the limit counts.
        const px = x - (b.vx[j] - b.vx[i]) * FIXED_DT;
        const py = y - (b.vy[j] - b.vy[i]) * FIXED_DT;
        const pz = z - (b.vz[j] - b.vz[i]) * FIXED_DT;
        if (px * px + py * py + pz * pz >= NEAR_MISS_DISTANCE * NEAR_MISS_DISTANCE) {
          events.push(EventType.NEAR_MISS, tick, i, j, P.x + x / 2, P.y + y / 2, P.z + z / 2, Math.sqrt(d2));
        }
      }
      if (d2 > RANGE * RANGE || (count === MAX_NEIGHBOURS && d2 >= nearD2[count - 1])) continue;
      let k = count < MAX_NEIGHBOURS ? count++ : count - 1;
      while (k > 0 && nearD2[k - 1] > d2) {
        nearD2[k] = nearD2[k - 1];
        near[k] = near[k - 1];
        k--;
      }
      nearD2[k] = d2;
      near[k] = j;
    }
    return count;
  }

  /** Plane of the velocities that keep drone i clear of drone j for the next HORIZON seconds. */
  private addDrone(i: number, j: number): void {
    const { transform: t, body: b } = this.c;
    const x = t.px[j] - t.px[i];
    const y = t.py[j] - t.py[i];
    const z = t.pz[j] - t.pz[i];
    const vx = b.vx[i] - b.vx[j];
    const vy = b.vy[i] - b.vy[j];
    const vz = b.vz[i] - b.vz[j];
    const d2 = x * x + y * y + z * z;
    const xv = x * vx + y * vy + z * vz;
    // w: from the centre of the relevant circle of the obstacle to the relative velocity. r: radius of that circle.
    let wx: number;
    let wy: number;
    let wz: number;
    let r: number;
    if (d2 > SEPARATION * SEPARATION) {
      wx = vx - x / HORIZON;
      wy = vy - y / HORIZON;
      wz = vz - z / HORIZON;
      r = SEPARATION / HORIZON;
      const wd = wx * x + wy * y + wz * z;
      if (wd >= 0 || wd * wd <= SEPARATION * SEPARATION * (wx * wx + wy * wy + wz * wz)) {
        // Beside the cut-off sphere: nearest circle of the cone, whose centre is s·x and whose radius is s·R.
        const cx = y * vz - z * vy;
        const cy = z * vx - x * vz;
        const cz = x * vy - y * vx;
        const cone = d2 - SEPARATION * SEPARATION;
        const s = (xv + SEPARATION * Math.sqrt((cx * cx + cy * cy + cz * cz) / cone)) / d2;
        wx = vx - s * x;
        wy = vy - s * y;
        wz = vz - s * z;
        r = SEPARATION * s;
      }
    } else {
      wx = vx - x / RECOVERY;
      wy = vy - y / RECOVERY;
      wz = vz - z / RECOVERY;
      r = SEPARATION / RECOVERY;
    }
    let w = Math.sqrt(wx * wx + wy * wy + wz * wz);
    const depth = r - w;
    if (w < 1e-6 * Math.max(1, r)) {
      // Dead centre: no side is nearer. Everybody passes on the right, which is the opposite side for the other one.
      wx = -z;
      wy = 0;
      wz = x;
      w = Math.sqrt(wx * wx + wz * wz);
      if (w < 1e-6) {
        wx = y > 0 || (y === 0 && i < j) ? 1 : -1;
        wz = 0;
        w = 1;
      }
    }
    // What is left of the margin is shared, but both resolve a conflict in full: the other one may not react at all, and
    // drones take a while to follow.
    const share = depth > 0 ? 1 : 0.5;
    const p = this.lp.planes;
    const k = this.lp.slot(false);
    p.nx[k] = wx / w;
    p.ny[k] = wy / w;
    p.nz[k] = wz / w;
    p.d[k] = (wx * b.vx[i] + wy * b.vy[i] + wz * b.vz[i]) / w + share * depth;
  }
}

const P = new Vec3();
const D = new Vec3();
