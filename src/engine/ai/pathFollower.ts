import type { Components } from '../components';
import { approachSpeed, DEFAULT_GAINS } from '../physics/droneController';

export const CRUISE_SPEED = 14;
export const CLIMB_SPEED = 6;
export const DESCENT_SPEED = 4.5;
/** Distance to the end of the path at which a drone counts as arrived. */
const ARRIVAL = 1.2;
const ARRIVAL_SPEED = 1.5;
/** Deceleration planned for corners and for the end of the path. */
const BRAKING = 3.5;
/** Seconds by which the actual speed trails the reference while braking. */
const LAG = 0.45;
const LATERAL = 4;
/** How far a corner may be cut. */
const CUT = 1.5;
const LOOKAHEAD = 45;
/** The reference runs at most this far ahead of the actual speed, which limits the acceleration to about 6.5 m/s². */
const PUSH = 2.5;

/**
 * Turns a path into a velocity reference: aim at a point that runs ahead on the path, at the highest speed that still
 * allows for every corner within reach. Drones are never placed on the path, they only steer by it.
 */
export class PathFollower {
  /** Distance to the path and to its end after the last `follow`. */
  deviation = 0;
  remaining = 0;

  constructor(private readonly c: Components) {}

  /** Writes the velocity reference of drone i. Returns true once it has arrived. */
  follow(i: number): boolean {
    const { transform: t, body: b, control: c, nav, path } = this.c;
    const p = path.get(i);
    if (p === undefined || p.length < 6) {
      c.rvx[i] = c.rvy[i] = c.rvz[i] = 0;
      this.deviation = 0;
      this.remaining = Infinity;
      return false;
    }
    const last = p.length / 3 - 2;
    const x = t.px[i];
    const y = t.py[i];
    const z = t.pz[i];

    // Move on to the next leg when this one is behind, or when a cut corner has brought the next one closer.
    let leg = Math.min(nav.leg[i], last);
    let along = 0;
    let off2 = 0;
    for (let first = true; ; first = false) {
      const o = leg * 3;
      const dx = p[o + 3] - p[o];
      const dy = p[o + 4] - p[o + 1];
      const dz = p[o + 5] - p[o + 2];
      const l2 = dx * dx + dy * dy + dz * dz;
      const u = l2 > 0 ? ((x - p[o]) * dx + (y - p[o + 1]) * dy + (z - p[o + 2]) * dz) / l2 : 1;
      const w = Math.min(1, Math.max(0, u));
      const d2 = (x - p[o] - w * dx) ** 2 + (y - p[o + 1] - w * dy) ** 2 + (z - p[o + 2] - w * dz) ** 2;
      if (!first && d2 > off2 && along >= 0) {
        leg--;
        break;
      }
      off2 = d2;
      along = u >= 1 ? -1 : w * Math.sqrt(l2);
      if (leg === last) {
        if (along < 0) along = Math.sqrt(l2);
        break;
      }
      leg++;
    }
    nav.leg[i] = leg;
    this.deviation = Math.sqrt(off2);

    // Walk ahead: carrot position, distance to the end, speed limits of the corners on the way.
    const speed = Math.sqrt(b.vx[i] * b.vx[i] + b.vy[i] * b.vy[i] + b.vz[i] * b.vz[i]);
    const ahead = 3 + 0.35 * speed;
    let limit = CRUISE_SPEED;
    let cx = 0;
    let cy = 0;
    let cz = 0;
    let carrot = false;
    let s = -along;
    let ex = 0;
    let ey = 0;
    let ez = 0;
    for (let k = leg; k <= last; k++) {
      const o = k * 3;
      let dx = p[o + 3] - p[o];
      let dy = p[o + 4] - p[o + 1];
      let dz = p[o + 5] - p[o + 2];
      const l = Math.sqrt(dx * dx + dy * dy + dz * dz);
      if (l < 1e-9) continue;
      dx /= l;
      dy /= l;
      dz /= l;
      if (k > leg && s > 0 && s < LOOKAHEAD) {
        // cos(θ/2) of the turn; a circle that cuts the corner by CUT has radius CUT / (1/cos(θ/2) − 1).
        const half = Math.sqrt(Math.max(0, (1 + ex * dx + ey * dy + ez * dz) / 2));
        const radius = half > 0.999999 ? Infinity : (CUT * half) / (1 - half);
        const corner = Math.max(1.5, Math.sqrt(LATERAL * radius));
        limit = Math.min(limit, Math.sqrt(corner * corner + 2 * BRAKING * Math.max(0, s - LAG * speed)));
      }
      if (!carrot && s + l >= ahead) {
        const u = ahead - s;
        cx = p[o] + u * dx;
        cy = p[o + 1] + u * dy;
        cz = p[o + 2] + u * dz;
        carrot = true;
      }
      s += l;
      ex = dx;
      ey = dy;
      ez = dz;
    }
    this.remaining = s;
    const e = p.length - 3;
    if (!carrot) {
      cx = p[e];
      cy = p[e + 1];
      cz = p[e + 2];
    }
    let dx = cx - x;
    let dy = cy - y;
    let dz = cz - z;
    const l = Math.sqrt(dx * dx + dy * dy + dz * dz);
    // `l` takes over at the very end, where a drone beside or beyond the last point has no path left but is not there yet.
    limit = Math.min(limit, approachSpeed(Math.max(s, l), Math.min(c.posP[i], DEFAULT_GAINS.posP), BRAKING));
    if (l > 1e-9) {
      dx /= l;
      dy /= l;
      dz /= l;
      limit = Math.min(limit, Math.max(0, dx * b.vx[i] + dy * b.vy[i] + dz * b.vz[i]) + PUSH);
      if (dy * limit > CLIMB_SPEED) limit = CLIMB_SPEED / dy;
      else if (-dy * limit > DESCENT_SPEED) limit = DESCENT_SPEED / -dy;
    }
    c.rvx[i] = dx * limit;
    c.rvy[i] = dy * limit;
    c.rvz[i] = dz * limit;
    return s < ARRIVAL && this.deviation < ARRIVAL && speed < ARRIVAL_SPEED;
  }
}
