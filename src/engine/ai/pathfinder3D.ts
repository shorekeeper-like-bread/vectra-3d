import { IndexedHeap } from '../core/heap';
import { IntList } from '../core/intList';
import type { ReadonlyVec3 } from '../core/math/vec3';
import { Vec3 } from '../core/math/vec3';
import type { Octree } from './octree';
import { FREE } from './octree';

export const PlanResult = { OK: 0, START_BLOCKED: 1, GOAL_BLOCKED: 2, UNREACHABLE: 3 } as const;
export type PlanResult = (typeof PlanResult)[keyof typeof PlanResult];

/** A metre up or down costs as much as this many metres of level flight. */
const VERTICAL_COST = 1.35;
/** Overestimates the remaining cost a little: far fewer expansions, and `shorten` wins back most of the difference. */
const GREED = 1.12;
/** Expansions after which it is worth checking whether the goal lies in a closed pocket. */
const POCKET = 1500;
const MAX_EXPANSIONS = 60_000;
const BISECTIONS = 6;

/**
 * Any-angle search through the free leaves of the octree: Lazy Theta*, which gives every vertex the parent of its
 * predecessor and checks that line of sight only when the vertex is expanded. Vertices are leaf centres plus the exact
 * start and goal. The centres of two leaves with a common face always see each other, so the fallback needs no check.
 */
export class Pathfinder3D {
  /** x, y, z per point of the last path, start and goal included. */
  points = new Float64Array(3 * 32);
  count = 0;
  /** Vertices expanded by the last plan; 0 when the straight line was free. */
  expansions = 0;

  private stamp = 0;
  private seen = new Int32Array(0);
  private closed = new Int32Array(0);
  private parent = new Int32Array(0);
  private g = new Float64Array(0);
  private px = new Float64Array(0);
  private py = new Float64Array(0);
  private pz = new Float64Array(0);
  private readonly heap = new IndexedHeap(16);
  private readonly near = new IntList(512);

  constructor(private readonly tree: Octree) {}

  plan(from: ReadonlyVec3, to: ReadonlyVec3): PlanResult {
    const { tree } = this;
    this.count = 0;
    this.expansions = 0;
    const first = tree.locate(from);
    const last = tree.locate(to);
    if (first < 0 || tree.child[first] !== FREE) return PlanResult.START_BLOCKED;
    if (last < 0 || tree.child[last] !== FREE) return PlanResult.GOAL_BLOCKED;
    if (first === last || tree.segmentFree(from, to)) {
      this.put(0, from);
      this.put(1, to);
      this.count = 2;
      return PlanResult.OK;
    }
    const found = this.search(from, to, first, last);
    this.heap.clear();
    if (!found) return PlanResult.UNREACHABLE;
    this.trace(tree.count + 1);
    this.pull();
    this.tighten();
    return PlanResult.OK;
  }

  private search(from: ReadonlyVec3, to: ReadonlyVec3, first: number, last: number): boolean {
    const { tree, near } = this;
    const start = tree.count;
    const goal = tree.count + 1;
    this.reserve(tree.count + 2);
    const { heap, seen, closed, parent, g, px, py, pz } = this;
    const stamp = ++this.stamp;
    const { x: gx, y: gy, z: gz } = to;

    seen[start] = closed[start] = seen[goal] = stamp;
    closed[goal] = 0;
    parent[start] = start;
    g[start] = 0;
    px[start] = from.x;
    py[start] = from.y;
    pz[start] = from.z;
    g[goal] = Infinity;
    px[goal] = gx;
    py[goal] = gy;
    pz[goal] = gz;
    this.open(first, stamp);
    parent[first] = start;
    g[first] = Math.sqrt((px[first] - from.x) ** 2 + (VERTICAL_COST * (py[first] - from.y)) ** 2 + (pz[first] - from.z) ** 2);
    heap.key[first] = 0;
    heap.update(first);

    for (;;) {
      const n = heap.pop();
      if (n < 0 || this.expansions >= MAX_EXPANSIONS) return false;
      if (++this.expansions === POCKET && this.enclosed(last)) return false;

      near.clear();
      if (n === goal) near.push(last);
      else tree.neighbours(n, near);
      const p = parent[n];
      A.set(px[p], py[p], pz[p]);
      B.set(px[n], py[n], pz[n]);
      if (n !== first && !tree.segmentFree(A, B)) {
        g[n] = Infinity;
        for (let k = 0; k < near.length; k++) {
          const m = near.data[k];
          if (closed[m] !== stamp) continue;
          const c = g[m] + Math.sqrt((B.x - px[m]) ** 2 + (VERTICAL_COST * (B.y - py[m])) ** 2 + (B.z - pz[m]) ** 2);
          if (c < g[n]) {
            g[n] = c;
            parent[n] = m;
          }
        }
      }
      if (n === goal) return true;
      closed[n] = stamp;
      if (n === last) near.push(goal);

      const q = parent[n];
      const qx = px[q];
      const qy = py[q];
      const qz = pz[q];
      const gq = g[q];
      for (let k = 0; k < near.length; k++) {
        const m = near.data[k];
        if (seen[m] !== stamp) this.open(m, stamp);
        else if (closed[m] === stamp) continue;
        const c = gq + Math.sqrt((px[m] - qx) ** 2 + (VERTICAL_COST * (py[m] - qy)) ** 2 + (pz[m] - qz) ** 2);
        if (c >= g[m]) continue;
        g[m] = c;
        parent[m] = q;
        heap.key[m] = c + GREED * Math.sqrt((px[m] - gx) ** 2 + (VERTICAL_COST * (py[m] - gy)) ** 2 + (pz[m] - gz) ** 2);
        heap.update(m);
      }
    }
  }

  private open(node: number, stamp: number): void {
    this.seen[node] = stamp;
    this.closed[node] = 0;
    this.g[node] = Infinity;
    this.tree.center(node, C);
    this.px[node] = C.x;
    this.py[node] = C.y;
    this.pz[node] = C.z;
  }

  /** Can fewer than POCKET leaves be reached from here? Then the search would have met the goal already. */
  private enclosed(node: number): boolean {
    const { tree, near } = this;
    QUEUE.clear().push(node);
    SEEN.clear();
    SEEN.add(node);
    for (let i = 0; i < QUEUE.length; i++) {
      if (QUEUE.length > POCKET) return false;
      tree.neighbours(QUEUE.data[i], near.clear());
      for (let k = 0; k < near.length; k++) {
        const m = near.data[k];
        if (SEEN.has(m)) continue;
        SEEN.add(m);
        QUEUE.push(m);
      }
    }
    return true;
  }

  private reserve(n: number): void {
    this.heap.reserve(n);
    if (this.g.length >= n) return;
    const size = Math.ceil(n * 1.25);
    this.stamp = 0;
    this.seen = new Int32Array(size);
    this.closed = new Int32Array(size);
    this.parent = new Int32Array(size);
    this.g = new Float64Array(size);
    this.px = new Float64Array(size);
    this.py = new Float64Array(size);
    this.pz = new Float64Array(size);
  }

  private put(k: number, p: ReadonlyVec3): void {
    if (this.points.length < 3 * k + 3) {
      const points = new Float64Array(this.points.length * 2);
      points.set(this.points);
      this.points = points;
    }
    this.points[3 * k] = p.x;
    this.points[3 * k + 1] = p.y;
    this.points[3 * k + 2] = p.z;
  }

  private get(k: number, out: Vec3): Vec3 {
    return out.set(this.points[3 * k], this.points[3 * k + 1], this.points[3 * k + 2]);
  }

  private trace(goal: number): void {
    let n = 1;
    for (let i = goal; this.parent[i] !== i; i = this.parent[i]) n++;
    this.count = n;
    for (let i = goal; n > 0; i = this.parent[i]) this.put(--n, C.set(this.px[i], this.py[i], this.pz[i]));
  }

  /** Drops every point that the line between its neighbours makes superfluous. */
  private pull(): void {
    let kept = 1;
    for (let i = 0; i < this.count - 1; ) {
      let j = this.count - 1;
      this.get(i, A);
      while (j > i + 1 && !this.tree.segmentFree(A, this.get(j, B))) j--;
      this.put(kept++, this.get(j, B));
      i = j;
    }
    this.count = kept;
  }

  /** Moves the corners towards the chords of their neighbours as far as the free voxels allow. */
  private tighten(): void {
    const { tree } = this;
    for (let pass = 0; pass < 3 && this.count > 2; pass++) {
      for (let k = 1; k < this.count - 1; k++) {
        this.get(k - 1, A);
        this.get(k, B);
        this.get(k + 1, C);
        const dx = C.x - A.x;
        const dy = C.y - A.y;
        const dz = C.z - A.z;
        const l2 = dx * dx + dy * dy + dz * dz;
        if (l2 < 1e-12) continue;
        const u = Math.min(1, Math.max(0, ((B.x - A.x) * dx + (B.y - A.y) * dy + (B.z - A.z) * dz) / l2));
        const mx = A.x + u * dx - B.x;
        const my = A.y + u * dy - B.y;
        const mz = A.z + u * dz - B.z;
        let good = 0;
        let bad = 1;
        for (let i = 0; i < BISECTIONS; i++) {
          const t = (good + bad) / 2;
          Q.set(B.x + t * mx, B.y + t * my, B.z + t * mz);
          if (tree.segmentFree(A, Q) && tree.segmentFree(Q, C)) good = t;
          else bad = t;
        }
        this.put(k, Q.set(B.x + good * mx, B.y + good * my, B.z + good * mz));
      }
      this.pull();
    }
  }
}

const A = new Vec3();
const B = new Vec3();
const C = new Vec3();
const Q = new Vec3();
const QUEUE = new IntList(2048);
const SEEN = new Set<number>();
