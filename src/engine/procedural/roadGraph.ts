import { clamp } from '../core/math/scalar';
import { rectOverlap } from '../physics/collision';
import { DESIGN_VEHICLE } from '../physics/vehiclePhysics';

/**
 * Directed lane graph of a street grid. Travel directions are numbered 0: +Z, 1: +X, 2: −Z, 3: −X, so the heading of
 * direction `d` is `d · 90°` about +Y, a left turn is `d + 1` and a right turn `d + 3`. Traffic drives on the right.
 *
 * Lanes run from junction to junction; connectors cross a junction from one lane to the next along a cubic Bézier curve.
 * Both are `Segment`s: a centre line resampled by arc length. A vehicle always sits on exactly one segment.
 */
export const LANE_WIDTH = 3.5;
/** Distance from the edge of the crossing street to the stop line: corner radius plus crosswalk. */
export const STOP_SETBACK = 7.5;
export const CROSSWALK_WIDTH = 3;

export const ARTERIAL_SPEED = 13.9;
export const LOCAL_SPEED = 11.1;
/** Lateral acceleration drivers accept in a bend, m/s². */
const LATERAL_COMFORT = 2.8;
const SWEEP_STEP = 0.75;
/** Distance behind a connector's end at which the centre of the largest vehicle has left the junction for certain. */
export const JUNCTION_TAIL = DESIGN_VEHICLE.halfLength + 2 * SWEEP_STEP;

export const SegmentKind = { LANE: 0, CONNECTOR: 1 } as const;
export type SegmentKind = (typeof SegmentKind)[keyof typeof SegmentKind];
export const Turn = { STRAIGHT: 0, LEFT: 1, RIGHT: 3 } as const;
export type Turn = (typeof Turn)[keyof typeof Turn];

const DIR_X = [0, 1, 0, -1] as const;
const DIR_Z = [1, 0, -1, 0] as const;

/**
 * A class rather than a literal: V8 lets all literals that start with the same keys share one field layout, and a single
 * one with something else than a number under `x` makes every later write to `x` allocate.
 */
export class PathPoint {
  x = 0;
  z = 0;
  /** Unit tangent */
  tx = 0;
  tz = 0;
}

export class Segment {
  /** Lane: [connectors]. Connector: [the lane it leads to]. */
  readonly next: number[] = [];
  readonly prev: number[] = [];
  /** Neighbouring lanes of the same road, or -1. */
  left = -1;
  right = -1;
  /**
   * Connector: the connectors of the same junction whose swept corridor overlaps this one, and for each the arc length
   * a vehicle's centre must have reached on that other connector before it no longer touches this one.
   */
  conflicts: readonly number[] = [];
  clearAt: readonly number[] = [];
  /** Connector: the other connectors that leave the same lane, and where a vehicle on those stops touching this one. */
  siblings: readonly number[] = [];
  siblingClearAt: readonly number[] = [];
  /** Position among the connectors of its junction, and the conflicts as a bit set over those positions. */
  index = 0;
  conflictMask = 0;
  /** Uniform samples of x, z, tx, tz. */
  readonly samples: Float64Array;
  readonly length: number;
  /** Comfortable speed, bends included. */
  readonly speed: number;

  constructor(
    readonly id: number,
    readonly kind: SegmentKind,
    /** Lane: junction at its end. Connector: the junction it crosses. */
    readonly junction: number,
    /** Lane: its road. Connector: the road it leads to. */
    readonly road: number,
    readonly turn: Turn,
    /** Lane index counted from the centre line. */
    readonly lane: number,
    speedLimit: number,
    path: { samples: Float64Array; length: number; maxCurvature: number },
  ) {
    this.samples = path.samples;
    this.length = path.length;
    this.speed = Math.min(speedLimit, Math.sqrt(LATERAL_COMFORT / Math.max(path.maxCurvature, 1e-6)));
  }

  /** Centre line at arc length `s`, extended straight beyond both ends. */
  sample(s: number, out: PathPoint): PathPoint {
    const d = this.samples;
    const n = d.length / 4 - 1;
    const u = clamp((s / this.length) * n, 0, n);
    const k = Math.min(Math.floor(u), n - 1);
    const f = u - k;
    const o = k * 4;
    const tx = d[o + 2] + (d[o + 6] - d[o + 2]) * f;
    const tz = d[o + 3] + (d[o + 7] - d[o + 3]) * f;
    const inv = 1 / Math.sqrt(tx * tx + tz * tz);
    out.tx = tx * inv;
    out.tz = tz * inv;
    const beyond = s < 0 ? s : s > this.length ? s - this.length : 0;
    out.x = d[o] + (d[o + 4] - d[o]) * f + out.tx * beyond;
    out.z = d[o + 1] + (d[o + 5] - d[o + 1]) * f + out.tz * beyond;
    return out;
  }
}

/** One direction of a street between two junctions. */
export interface Road {
  readonly id: number;
  readonly from: number;
  readonly to: number;
  readonly dir: number;
  /** Lane segment ids from the centre line outwards. */
  readonly lanes: readonly number[];
  readonly length: number;
  readonly speed: number;
}

export interface Junction {
  readonly id: number;
  readonly ix: number;
  readonly iz: number;
  readonly x: number;
  readonly z: number;
  /** Bit d is set when a road leaves in direction d. */
  readonly arms: number;
  /** Lanes per direction of the street along Z and of the street along X. */
  readonly lanesZ: number;
  readonly lanesX: number;
  /** Half size of the junction box, from its centre to the stop lines, along X and along Z. */
  readonly extentX: number;
  readonly extentZ: number;
  readonly signalled: boolean;
  /** Connector ids in creation order. */
  readonly connectors: readonly number[];
  /** Outgoing and incoming road per direction of travel, or -1. */
  readonly out: readonly number[];
  readonly in: readonly number[];
}

export interface StreetGrid {
  /** Centre lines of the streets along Z (x positions) and along X (z positions), ascending. */
  readonly xs: readonly number[];
  readonly zs: readonly number[];
  /** Lanes per direction of each street. */
  readonly lanesAtX: readonly number[];
  readonly lanesAtZ: readonly number[];
  /** Is the street piece between junction (ix, iz) and its neighbour in direction 0 (+Z) or 1 (+X) missing? */
  readonly closed?: (ix: number, iz: number, dir: 0 | 1) => boolean;
}

export class RoadGraph {
  readonly segments: Segment[] = [];
  readonly roads: Road[] = [];
  readonly junctions: Junction[] = [];
  /** 1 for lanes and connectors with an obstacle on them: nobody may enter. Derived state, see `setObstacles`. */
  closed = new Uint8Array(0);
  private readonly obstacles = new Map<number, readonly number[]>();

  constructor(readonly grid: StreetGrid) {
    this.build();
    this.closed = new Uint8Array(this.segments.length);
  }

  /** Closes a segment on which obstacles begin at the given arc lengths (ascending), or opens it if there are none. */
  setObstacles(segment: number, starts: readonly number[]): void {
    this.closed[segment] = starts.length > 0 ? 1 : 0;
    if (starts.length > 0) this.obstacles.set(segment, starts);
    else this.obstacles.delete(segment);
  }

  /** Arc length at which the next obstacle after `s` begins, +∞ if the way is clear. */
  obstacleAhead(segment: number, s: number): number {
    const starts = this.obstacles.get(segment);
    if (starts) for (let k = 0; k < starts.length; k++) if (starts[k] > s) return starts[k];
    return Infinity;
  }

  /** Connector from a lane to a road, or -1. */
  connectorTo(lane: number, road: number): number {
    const { next } = this.segments[lane];
    for (let k = 0; k < next.length; k++) if (this.segments[next[k]].road === road) return next[k];
    return -1;
  }

  /** Lane whose centre line is nearest to a point, with the arc length there. */
  nearestLane(x: number, z: number): { lane: number; s: number; distance: number } {
    const best = { lane: -1, s: 0, distance: Infinity };
    const p = new PathPoint();
    for (const seg of this.segments) {
      if (seg.kind !== SegmentKind.LANE) continue;
      seg.sample(0, p);
      const s = clamp((x - p.x) * p.tx + (z - p.z) * p.tz, 0, seg.length);
      seg.sample(s, p);
      const d = Math.hypot(x - p.x, z - p.z);
      if (d < best.distance) {
        best.lane = seg.id;
        best.s = s;
        best.distance = d;
      }
    }
    return best;
  }

  private build(): void {
    const { xs, zs, lanesAtX, lanesAtZ, closed } = this.grid;
    const nx = xs.length;
    const nz = zs.length;
    const open = (ix: number, iz: number, dir: number): boolean => {
      const ax = dir === 3 ? ix - 1 : ix;
      const az = dir === 2 ? iz - 1 : iz;
      const along = dir % 2 === 0 ? 0 : 1;
      if (ax < 0 || az < 0 || (along === 1 ? ax >= nx - 1 : az >= nz - 1)) return false;
      return !(closed?.(ax, az, along) ?? false);
    };

    interface Node { ix: number; iz: number; arms: number; ex: number; ez: number; out: number[]; in: number[]; connectors: number[] }
    const nodes: Node[] = [];
    for (let iz = 0; iz < nz; iz++) {
      for (let ix = 0; ix < nx; ix++) {
        let arms = 0;
        for (let d = 0; d < 4; d++) if (open(ix, iz, d)) arms |= 1 << d;
        nodes.push({
          ix, iz, arms,
          ex: lanesAtX[ix] * LANE_WIDTH + STOP_SETBACK,
          ez: lanesAtZ[iz] * LANE_WIDTH + STOP_SETBACK,
          out: [-1, -1, -1, -1], in: [-1, -1, -1, -1], connectors: [],
        });
      }
    }

    // Roads and their lanes.
    for (let a = 0; a < nodes.length; a++) {
      const from = nodes[a];
      for (let d = 0; d < 4; d++) {
        if ((from.arms & (1 << d)) === 0) continue;
        const b = a + DIR_X[d] + DIR_Z[d] * nx;
        const to = nodes[b];
        const alongZ = d % 2 === 0;
        const laneCount = alongZ ? lanesAtX[from.ix] : lanesAtZ[from.iz];
        const speed = laneCount > 1 ? ARTERIAL_SPEED : LOCAL_SPEED;
        const start = alongZ ? from.ez : from.ex;
        const end = alongZ ? to.ez : to.ex;
        const span = alongZ ? Math.abs(zs[to.iz] - zs[from.iz]) : Math.abs(xs[to.ix] - xs[from.ix]);
        const length = span - start - end;
        if (length < 20) throw new Error(`RoadGraph: junctions (${from.ix}, ${from.iz}) and (${to.ix}, ${to.iz}) are too close`);
        const id = this.roads.length;
        const lanes: number[] = [];
        for (let k = 0; k < laneCount; k++) {
          const offset = (k + 0.5) * LANE_WIDTH;
          // right of travel = forward × up = (−fz, 0, fx)
          const x0 = xs[from.ix] + DIR_X[d] * start - DIR_Z[d] * offset;
          const z0 = zs[from.iz] + DIR_Z[d] * start + DIR_X[d] * offset;
          const path = straight(x0, z0, x0 + DIR_X[d] * length, z0 + DIR_Z[d] * length);
          lanes.push(this.segments.length);
          this.segments.push(new Segment(this.segments.length, SegmentKind.LANE, b, id, Turn.STRAIGHT, k, speed, path));
        }
        for (let k = 0; k < laneCount; k++) {
          const s = this.segments[lanes[k]];
          s.left = k > 0 ? lanes[k - 1] : -1;
          s.right = k + 1 < laneCount ? lanes[k + 1] : -1;
        }
        this.roads.push({ id, from: a, to: b, dir: d, lanes, length, speed });
        from.out[d] = id;
        to.in[d] = id;
      }
    }

    // Connectors.
    const templates = new Map<string, ConflictTable>();
    for (let j = 0; j < nodes.length; j++) {
      const node = nodes[j];
      for (let d = 0; d < 4; d++) {
        if (node.in[d] < 0) continue;
        const lanes = this.roads[node.in[d]].lanes;
        const straightRoad = node.out[d];
        const leftRoad = node.out[(d + 1) % 4];
        const rightRoad = node.out[(d + 3) % 4];
        for (let k = 0; k < lanes.length; k++) {
          const inner = k === 0;
          const outer = k === lanes.length - 1;
          if (straightRoad >= 0) this.connect(node.connectors, j, lanes[k], straightRoad, k, Turn.STRAIGHT);
          // Without a straight arm the lanes split between left and right.
          if (leftRoad >= 0 && inner) this.connect(node.connectors, j, lanes[k], leftRoad, 0, Turn.LEFT);
          if (rightRoad >= 0 && outer) {
            this.connect(node.connectors, j, lanes[k], rightRoad, this.roads[rightRoad].lanes.length - 1, Turn.RIGHT);
          }
          if (straightRoad < 0 && (leftRoad < 0 || rightRoad < 0) && lanes.length > 1) {
            // An L-bend between two arterials: every lane follows the bend.
            const bend = leftRoad >= 0 ? leftRoad : rightRoad;
            const covered = leftRoad >= 0 ? inner : outer;
            if (!covered) {
              this.connect(node.connectors, j, lanes[k], bend, Math.min(k, this.roads[bend].lanes.length - 1), leftRoad >= 0 ? Turn.LEFT : Turn.RIGHT);
            }
          }
        }
      }
      const lanesZ = lanesAtX[node.ix];
      const lanesX = lanesAtZ[node.iz];
      const key = `${node.arms}/${lanesZ}/${lanesX}`;
      let table = templates.get(key);
      if (!table) {
        table = conflictTable(node.connectors.map((c) => this.segments[c]));
        templates.set(key, table);
      }
      const rows = table;
      node.connectors.forEach((c, i) => {
        const seg = this.segments[c];
        seg.index = i;
        const siblings = rows[i].filter((p) => this.segments[node.connectors[p.other]].prev[0] === seg.prev[0]);
        const crossing = rows[i].filter((p) => !siblings.includes(p));
        seg.conflicts = crossing.map((p) => node.connectors[p.other]);
        seg.clearAt = crossing.map((p) => p.clear);
        seg.siblings = siblings.map((p) => node.connectors[p.other]);
        seg.siblingClearAt = siblings.map((p) => p.clear);
        for (const p of crossing) seg.conflictMask |= 1 << p.other;
      });
      for (let d = 0; d < 4; d++) {
        if (node.in[d] < 0) continue;
        for (const lane of this.roads[node.in[d]].lanes) {
          if (this.segments[lane].next.length === 0) throw new Error(`RoadGraph: dead end at junction (${node.ix}, ${node.iz})`);
        }
      }
      let armCount = 0;
      for (let d = 0; d < 4; d++) armCount += (node.arms >> d) & 1;
      this.junctions.push({
        id: j, ix: node.ix, iz: node.iz, x: xs[node.ix], z: zs[node.iz],
        arms: node.arms, lanesZ, lanesX, extentX: node.ex, extentZ: node.ez,
        signalled: armCount >= 3, connectors: node.connectors, out: node.out, in: node.in,
      });
    }
  }

  private connect(list: number[], junction: number, fromLane: number, toRoad: number, toIndex: number, turn: Turn): void {
    const from = this.segments[fromLane];
    const road = this.roads[toRoad];
    const to = this.segments[road.lanes[Math.min(toIndex, road.lanes.length - 1)]];
    const a = new PathPoint();
    const b = new PathPoint();
    from.sample(from.length, a);
    to.sample(0, b);
    const id = this.segments.length;
    const speed = Math.max(this.roads[from.road].speed, road.speed);
    this.segments.push(new Segment(id, SegmentKind.CONNECTOR, junction, toRoad, turn, to.lane, speed, bezier(a, b)));
    from.next.push(id);
    to.prev.push(id);
    this.segments[id].next.push(to.id);
    this.segments[id].prev.push(from.id);
    list.push(id);
  }
}

function straight(x0: number, z0: number, x1: number, z1: number): { samples: Float64Array; length: number; maxCurvature: number } {
  const length = Math.hypot(x1 - x0, z1 - z0);
  const tx = (x1 - x0) / length;
  const tz = (z1 - z0) / length;
  return { samples: Float64Array.of(x0, z0, tx, tz, x1, z1, tx, tz), length, maxCurvature: 0 };
}

/** Handle length that makes a cubic Bézier quarter turn deviate from a circle by less than 0.03 %. */
const QUARTER_ARC = 0.5523;
const SAMPLE_SPACING = 0.25;

/** Cubic Bézier from pose `a` to pose `b`, resampled at uniform arc length. */
function bezier(a: PathPoint, b: PathPoint): { samples: Float64Array; length: number; maxCurvature: number } {
  const dx = b.x - a.x;
  const dz = b.z - a.z;
  const turning = Math.abs(a.tx * b.tz - a.tz * b.tx);
  // For a quarter turn the legs are the two sides of the corner; without a turn any third of the chord will do.
  const ha = turning > 0.5 ? QUARTER_ARC * Math.abs(dx * a.tx + dz * a.tz) : Math.hypot(dx, dz) / 3;
  const hb = turning > 0.5 ? QUARTER_ARC * Math.abs(dx * b.tx + dz * b.tz) : Math.hypot(dx, dz) / 3;
  const px = [a.x, a.x + a.tx * ha, b.x - b.tx * hb, b.x];
  const pz = [a.z, a.z + a.tz * ha, b.z - b.tz * hb, b.z];
  const at = (p: readonly number[], t: number): number => {
    const u = 1 - t;
    return u * u * u * p[0] + 3 * u * u * t * p[1] + 3 * u * t * t * p[2] + t * t * t * p[3];
  };
  const d1 = (p: readonly number[], t: number): number => {
    const u = 1 - t;
    return 3 * (u * u * (p[1] - p[0]) + 2 * u * t * (p[2] - p[1]) + t * t * (p[3] - p[2]));
  };
  const d2 = (p: readonly number[], t: number): number => 6 * ((1 - t) * (p[2] - 2 * p[1] + p[0]) + t * (p[3] - 2 * p[2] + p[1]));

  // Arc-length table by Simpson's rule, then inversion by linear search and interpolation.
  const steps = 256;
  const arc = new Float64Array(steps + 1);
  const speed = (t: number): number => Math.hypot(d1(px, t), d1(pz, t));
  let maxCurvature = 0;
  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    if (i > 0) {
      const t0 = (i - 1) / steps;
      arc[i] = arc[i - 1] + (speed(t0) + 4 * speed((t0 + t) / 2) + speed(t)) / (6 * steps);
    }
    const v = speed(t);
    maxCurvature = Math.max(maxCurvature, Math.abs(d1(px, t) * d2(pz, t) - d1(pz, t) * d2(px, t)) / (v * v * v));
  }
  const length = arc[steps];
  const n = Math.max(1, Math.ceil(length / SAMPLE_SPACING));
  const samples = new Float64Array((n + 1) * 4);
  let i = 0;
  for (let k = 0; k <= n; k++) {
    const s = (length * k) / n;
    while (i < steps - 1 && arc[i + 1] < s) i++;
    const t = clamp((i + (s - arc[i]) / (arc[i + 1] - arc[i])) / steps, 0, 1);
    const v = speed(t);
    samples[k * 4] = at(px, t);
    samples[k * 4 + 1] = at(pz, t);
    samples[k * 4 + 2] = d1(px, t) / v;
    samples[k * 4 + 3] = d1(pz, t) / v;
  }
  return { samples, length, maxCurvature };
}

/** For each connector of a junction: the connectors it touches, and where a vehicle on those stops touching it. */
type ConflictTable = readonly (readonly { readonly other: number; readonly clear: number }[])[];

/**
 * Two connectors touch when the footprints of two design vehicles following them can overlap. The footprints use the real
 * heading of a long vehicle: its centre follows the path, its rear axle cuts the corner and its nose swings wide.
 */
function conflictTable(connectors: readonly Segment[]): ConflictTable {
  const { halfLength, halfWidth } = DESIGN_VEHICLE;
  const tracks = connectors.map(sweep);
  const pairs: { other: number; clear: number }[][] = connectors.map(() => []);
  const reach2 = 4 * (halfLength * halfLength + halfWidth * halfWidth);
  for (let i = 0; i < tracks.length; i++) {
    for (let j = i + 1; j < tracks.length; j++) {
      const a = tracks[i];
      const b = tracks[j];
      let clearA = -Infinity;
      let clearB = -Infinity;
      for (let p = 0; p < a.length; p += 4) {
        const sa = (p / 4) * SWEEP_STEP - halfLength;
        for (let q = 0; q < b.length; q += 4) {
          const dx = b[q] - a[p];
          const dz = b[q + 1] - a[p + 1];
          if (dx * dx + dz * dz > reach2) continue;
          const sb = (q / 4) * SWEEP_STEP - halfLength;
          // Ahead of the stop line a vehicle is still in its lane, where nothing can cross it.
          if ((sa <= 0 && sb <= 0) || (sa <= clearA && sb <= clearB)) continue;
          if (!rectOverlap(dx, dz, a[p + 2], a[p + 3], halfWidth, halfLength, b[q + 2], b[q + 3], halfWidth, halfLength)) continue;
          clearA = Math.max(clearA, sa);
          clearB = Math.max(clearB, sb);
        }
      }
      if (clearA === -Infinity) continue;
      pairs[i].push({ other: j, clear: Math.max(0, clearB) + SWEEP_STEP });
      pairs[j].push({ other: i, clear: Math.max(0, clearA) + SWEEP_STEP });
    }
  }
  return pairs;
}

/** Centre and heading (sin, cos) of the design vehicle every `SWEEP_STEP`, from half a length before to half a length behind. */
function sweep(c: Segment): Float64Array {
  const { halfLength, rear } = DESIGN_VEHICLE;
  const n = Math.ceil((c.length + 2 * halfLength) / SWEEP_STEP) + 1;
  const out = new Float64Array(n * 4);
  const p = new PathPoint();
  c.sample(-halfLength, p);
  let yaw = Math.atan2(p.tx, p.tz);
  const sub = 8;
  for (let k = 0; k < n; k++) {
    const s = k * SWEEP_STEP - halfLength;
    c.sample(s, p);
    out[k * 4] = p.x;
    out[k * 4 + 1] = p.z;
    out[k * 4 + 2] = Math.sin(yaw);
    out[k * 4 + 3] = Math.cos(yaw);
    // The heading chases the course: dψ/ds = sin(course − ψ) / rear.
    for (let m = 0; m < sub; m++) {
      c.sample(s + ((m + 0.5) / sub) * SWEEP_STEP, p);
      yaw += (Math.sin(Math.atan2(p.tx, p.tz) - yaw) / rear) * (SWEEP_STEP / sub);
    }
  }
  return out;
}
