import { Vec3 } from '../core/math/vec3';

const CAPACITY = 32;
const EPS = 1e-9;

/**
 * Small convex programme in velocity space: the point of the ball |v| ≤ `radius` that satisfies n·v ≥ d for every plane
 * and is nearest to `goal`, or furthest along the unit vector `goal`. Incremental (Seidel): as long as the optimum so far
 * meets the next plane it stays; otherwise the new optimum lies on that plane, which is the same problem one dimension
 * lower. No call passes a fractional number, so solving allocates nothing.
 */
export class HalfSpaces {
  count = 0;
  readonly nx = new Float64Array(CAPACITY);
  readonly ny = new Float64Array(CAPACITY);
  readonly nz = new Float64Array(CAPACITY);
  readonly d = new Float64Array(CAPACITY);
  radius = 1;
  readonly goal = new Vec3();
  /** Solution. After a failure: the optimum for the planes before the one that cannot be met. */
  readonly v = new Vec3();

  /** Returns `count`, or the index of the first plane that contradicts the ones before it. */
  solve(linear: boolean): number {
    const { nx, ny, nz, d, v, goal, radius } = this;
    const l = goal.length();
    if (linear) v.copy(goal).scale(radius);
    else v.copy(goal).scale(l > radius ? radius / l : 1);
    for (let i = 0; i < this.count; i++) {
      if (nx[i] * v.x + ny[i] * v.y + nz[i] * v.z >= d[i] - EPS) continue;
      if (!this.onPlane(i, linear)) return i;
    }
    return this.count;
  }

  /** Optimum on plane i among the planes before it. */
  private onPlane(i: number, linear: boolean): boolean {
    const { nx, ny, nz, d, v, goal, radius } = this;
    const nxi = nx[i];
    const nyi = ny[i];
    const nzi = nz[i];
    const di = d[i];
    const disk = radius * radius - di * di;
    if (disk < 0) return false;
    const { x: ox, y: oy, z: oz } = v;
    const g = goal.x * nxi + goal.y * nyi + goal.z * nzi;
    // Foot of the goal on the plane, relative to the centre of the disk in which the plane cuts the ball.
    const px = goal.x - g * nxi;
    const py = goal.y - g * nyi;
    const pz = goal.z - g * nzi;
    const l2 = px * px + py * py + pz * pz;
    const s = linear ? (l2 > EPS * EPS ? Math.sqrt(disk / l2) : 0) : l2 > disk ? Math.sqrt(disk / l2) : 1;
    v.x = di * nxi + s * px;
    v.y = di * nyi + s * py;
    v.z = di * nzi + s * pz;
    for (let j = 0; j < i; j++) {
      if (nx[j] * v.x + ny[j] * v.y + nz[j] * v.z >= d[j] - EPS) continue;
      if (!this.onLine(i, j, linear)) {
        v.x = ox;
        v.y = oy;
        v.z = oz;
        return false;
      }
    }
    return true;
  }

  /** Optimum on the line where planes i and j meet among the planes before j. */
  private onLine(i: number, j: number, linear: boolean): boolean {
    const { nx, ny, nz, d, v, goal, radius } = this;
    let ux = ny[i] * nz[j] - nz[i] * ny[j];
    let uy = nz[i] * nx[j] - nx[i] * nz[j];
    let uz = nx[i] * ny[j] - ny[i] * nx[j];
    const u2 = ux * ux + uy * uy + uz * uz;
    if (u2 < 1e-12) return false;
    const di = d[i] / u2;
    const dj = d[j] / u2;
    // Point of the line that is nearest to the origin: dᵢ (nⱼ × u) + dⱼ (u × nᵢ), over |u|².
    const px = di * (ny[j] * uz - nz[j] * uy) + dj * (uy * nz[i] - uz * ny[i]);
    const py = di * (nz[j] * ux - nx[j] * uz) + dj * (uz * nx[i] - ux * nz[i]);
    const pz = di * (nx[j] * uy - ny[j] * ux) + dj * (ux * ny[i] - uy * nx[i]);
    const reach = radius * radius - (px * px + py * py + pz * pz);
    if (reach < 0) return false;
    const ul = Math.sqrt(u2);
    ux /= ul;
    uy /= ul;
    uz /= ul;
    let hi = Math.sqrt(reach);
    let lo = -hi;
    for (let k = 0; k < j; k++) {
      const slope = nx[k] * ux + ny[k] * uy + nz[k] * uz;
      const rest = d[k] - (nx[k] * px + ny[k] * py + nz[k] * pz);
      if (Math.abs(slope) < EPS) {
        if (rest > EPS) return false;
        continue;
      }
      if (slope > 0) lo = Math.max(lo, rest / slope);
      else hi = Math.min(hi, rest / slope);
      if (lo > hi) return false;
    }
    let t: number;
    if (linear) t = goal.x * ux + goal.y * uy + goal.z * uz > 0 ? hi : lo;
    else t = Math.min(hi, Math.max(lo, (goal.x - px) * ux + (goal.y - py) * uy + (goal.z - pz) * uz));
    v.x = px + t * ux;
    v.y = py + t * uy;
    v.z = pz + t * uz;
    return true;
  }
}

/**
 * Velocity choice of one drone. The first `hard` planes are walls: they always hold, and since they allow standing still
 * (d ≤ 0) they never contradict each other. If the others cannot all hold as well, the largest violation among them is
 * made as small as possible.
 */
export class VelocityLp {
  readonly planes = new HalfSpaces();
  hard = 0;
  /** Largest violation that had to be accepted, in m/s. */
  slack = 0;
  private readonly eased = new HalfSpaces();

  clear(): void {
    this.planes.count = 0;
    this.hard = 0;
  }

  /** Index at which the caller writes the next plane. A hard one takes the place of the first soft one. */
  slot(hard: boolean): number {
    const p = this.planes;
    if (p.count === CAPACITY) throw new Error('VelocityLp: too many planes');
    const k = p.count++;
    if (!hard) return k;
    const h = this.hard++;
    p.nx[k] = p.nx[h];
    p.ny[k] = p.ny[h];
    p.nz[k] = p.nz[h];
    p.d[k] = p.d[h];
    return h;
  }

  /** The result is in `planes.v`. */
  solve(): void {
    const { planes: p, eased: e } = this;
    this.slack = 0;
    const failed = p.solve(false);
    if (failed === p.count) return;
    const { hard } = this;
    e.radius = p.radius;
    let slack = 0;
    for (let i = failed; i < p.count; i++) {
      const { v } = p;
      if (p.d[i] - (p.nx[i] * v.x + p.ny[i] * v.y + p.nz[i] * v.z) <= slack + EPS) continue;
      // Plane i is now the worst one: go as far along its normal as possible while no other plane becomes worse than it.
      for (let j = 0; j < hard; j++) {
        e.nx[j] = p.nx[j];
        e.ny[j] = p.ny[j];
        e.nz[j] = p.nz[j];
        e.d[j] = p.d[j];
      }
      let m = hard;
      for (let j = hard; j < i; j++) {
        const x = p.nx[j] - p.nx[i];
        const y = p.ny[j] - p.ny[i];
        const z = p.nz[j] - p.nz[i];
        const l = Math.sqrt(x * x + y * y + z * z);
        if (l < 1e-6) continue;
        e.nx[m] = x / l;
        e.ny[m] = y / l;
        e.nz[m] = z / l;
        e.d[m] = (p.d[j] - p.d[i]) / l;
        m++;
      }
      e.count = m;
      e.goal.x = p.nx[i];
      e.goal.y = p.ny[i];
      e.goal.z = p.nz[i];
      if (e.solve(true) === m) v.copy(e.v);
      slack = p.d[i] - (p.nx[i] * v.x + p.ny[i] * v.y + p.nz[i] * v.z);
    }
    this.slack = slack;
  }
}
