import type { AABB } from '../core/math/aabb';
import type { RayProbe } from '../core/math/ray';
import type { ReadonlyVec3 } from '../core/math/vec3';
import type { IntList } from '../core/intList';

/** Exact test of one item: on a hit within `probe.limit`, stores the distance in `probe.t` and returns true. */
export type RayLeafTest = (item: number, probe: RayProbe) => boolean;

const BINS = 16;
/** Extra node width that keeps rounding from culling a box the exact leaf test would hit. */
const PAD_SLACK = 1e-6;

function area(minX: number, minY: number, minZ: number, maxX: number, maxY: number, maxZ: number): number {
  const dx = maxX - minX;
  const dy = maxY - minY;
  const dz = maxZ - minZ;
  return dx * dy + dy * dz + dz * dx;
}

/**
 * Bounding volume hierarchy over externally numbered items, one item per leaf, in flat arrays. Bulk builds use binned
 * SAH; single edits use the cheapest-sibling insertion with tree rotations, so the tree stays good while the editor
 * changes the city.
 */
export class BVH {
  root = -1;
  itemCount = 0;
  /** Bumped by every change; debug views and caches compare against it. */
  version = 0;

  /** `minX minY minZ maxX maxY maxZ` per node. Float64 so leaf bounds equal the item bounds exactly. */
  bounds: Float64Array;
  /** Child indices; `left < 0` marks a leaf whose item is stored in `right`. */
  left: Int32Array;
  right: Int32Array;
  private parent: Int32Array;
  private itemNode: Int32Array;
  private nodeTop = 0;
  private freeNode = -1;
  private stack = new Int32Array(256);

  private readonly binCount = new Int32Array(BINS);
  private readonly binBounds = new Float64Array(BINS * 6);
  private readonly rightArea = new Float64Array(BINS);
  private readonly rightCount = new Int32Array(BINS);

  constructor(capacity = 256) {
    this.bounds = new Float64Array(capacity * 2 * 6);
    this.left = new Int32Array(capacity * 2);
    this.right = new Int32Array(capacity * 2);
    this.parent = new Int32Array(capacity * 2);
    this.itemNode = new Int32Array(capacity).fill(-1);
  }

  has(item: number): boolean {
    return item < this.itemNode.length && this.itemNode[item] >= 0;
  }

  clear(): void {
    this.root = -1;
    this.itemCount = 0;
    this.nodeTop = 0;
    this.freeNode = -1;
    this.itemNode.fill(-1);
    this.version++;
  }

  /** Replaces the whole tree. `boundsOf` writes the bounds of an item into the given box. */
  build(items: ArrayLike<number>, scratch: AABB, boundsOf: (item: number, out: AABB) => void): void {
    this.clear();
    const n = items.length;
    if (n === 0) return;
    const leaves = new Int32Array(n);
    for (let i = 0; i < n; i++) {
      const item = items[i];
      boundsOf(item, scratch.makeEmpty());
      if (scratch.isEmpty()) throw new Error(`BVH: item ${item} has empty or NaN bounds`);
      leaves[i] = this.createLeaf(item, scratch);
    }
    this.itemCount = n;
    this.root = this.buildRange(leaves, 0, n);
    this.parent[this.root] = -1;
    this.version++;
  }

  insert(item: number, box: AABB): void {
    if (this.has(item)) throw new Error(`BVH: item ${item} is already in the tree`);
    if (!(box.minX <= box.maxX && box.minY <= box.maxY && box.minZ <= box.maxZ)) {
      throw new Error(`BVH: item ${item} has empty or NaN bounds`);
    }
    const leaf = this.createLeaf(item, box);
    this.itemCount++;
    this.version++;
    if (this.root < 0) {
      this.root = leaf;
      this.parent[leaf] = -1;
      return;
    }
    const sibling = this.findSibling(leaf);
    const oldParent = this.parent[sibling];
    const p = this.allocNode();
    this.left[p] = sibling;
    this.right[p] = leaf;
    this.parent[p] = oldParent;
    this.parent[sibling] = p;
    this.parent[leaf] = p;
    if (oldParent < 0) this.root = p;
    else if (this.left[oldParent] === sibling) this.left[oldParent] = p;
    else this.right[oldParent] = p;
    this.refitUp(p);
  }

  remove(item: number): boolean {
    if (!this.has(item)) return false;
    const leaf = this.itemNode[item];
    this.itemNode[item] = -1;
    this.itemCount--;
    this.version++;
    const p = this.parent[leaf];
    this.releaseNode(leaf);
    if (p < 0) {
      this.root = -1;
      return true;
    }
    const sibling = this.left[p] === leaf ? this.right[p] : this.left[p];
    const g = this.parent[p];
    this.parent[sibling] = g;
    this.releaseNode(p);
    if (g < 0) this.root = sibling;
    else {
      if (this.left[g] === p) this.left[g] = sibling;
      else this.right[g] = sibling;
      this.refitUp(g);
    }
    return true;
  }

  /** Appends every item whose bounds touch the box. Order depends on the tree shape; sort when it matters. */
  queryAABB(box: AABB, out: IntList): void {
    if (this.root < 0) return;
    const { minX, minY, minZ, maxX, maxY, maxZ } = box;
    const { left, right, bounds: b } = this;
    let stack = this.stack;
    let sp = 0;
    stack[sp++] = this.root;
    while (sp > 0) {
      const n = stack[--sp];
      const o = n * 6;
      // Written so that a NaN in the query matches nothing.
      if (!(
        b[o] <= maxX && b[o + 3] >= minX &&
        b[o + 1] <= maxY && b[o + 4] >= minY &&
        b[o + 2] <= maxZ && b[o + 5] >= minZ
      )) continue;
      if (left[n] < 0) {
        out.push(right[n]);
        continue;
      }
      if (sp + 2 > stack.length) stack = this.growStack();
      stack[sp++] = left[n];
      stack[sp++] = right[n];
    }
  }

  /**
   * Closest hit along a ray within `probe.limit`, in units of `d` (which need not be a unit vector). Returns the item
   * or -1 and leaves the distance in `probe.limit`. With `any` the first hit found ends the search.
   */
  raycast(o: ReadonlyVec3, d: ReadonlyVec3, probe: RayProbe, leafTest: RayLeafTest, any = false): number {
    if (this.root < 0) return -1;
    const { left, right, bounds: b } = this;
    const { x: ox, y: oy, z: oz } = o;
    const { x: dx, y: dy, z: dz } = d;
    if (!(dx * dx + dy * dy + dz * dz < Infinity)) return -1; // 1/∞ = 0 would put every box at distance 0
    const ix = 1 / dx;
    const iy = 1 / dy;
    const iz = 1 / dz;
    const pad = probe.radius + PAD_SLACK;
    let hit = -1;
    let stack = this.stack;
    let sp = 0;
    stack[sp++] = this.root;
    while (sp > 0) {
      const n = stack[--sp];
      const p = n * 6;
      let t0 = 0;
      let t1 = probe.limit;
      // Slab test. Zero direction components are tested by containment, so 0 · ∞ = NaN cannot arise.
      if (dx === 0) {
        if (!(ox >= b[p] - pad && ox <= b[p + 3] + pad)) continue;
      } else {
        const u = (b[p] - pad - ox) * ix;
        const v = (b[p + 3] + pad - ox) * ix;
        t0 = Math.max(t0, Math.min(u, v));
        t1 = Math.min(t1, Math.max(u, v));
      }
      if (dy === 0) {
        if (!(oy >= b[p + 1] - pad && oy <= b[p + 4] + pad)) continue;
      } else {
        const u = (b[p + 1] - pad - oy) * iy;
        const v = (b[p + 4] + pad - oy) * iy;
        t0 = Math.max(t0, Math.min(u, v));
        t1 = Math.min(t1, Math.max(u, v));
      }
      if (dz === 0) {
        if (!(oz >= b[p + 2] - pad && oz <= b[p + 5] + pad)) continue;
      } else {
        const u = (b[p + 2] - pad - oz) * iz;
        const v = (b[p + 5] + pad - oz) * iz;
        t0 = Math.max(t0, Math.min(u, v));
        t1 = Math.min(t1, Math.max(u, v));
      }
      if (!(t0 <= t1 + 1e-9 * (1 + Math.abs(t1)))) continue;
      if (left[n] < 0) {
        const item = right[n];
        // Ties are resolved by item id so the answer does not depend on the tree shape.
        if (leafTest(item, probe) && (hit < 0 || probe.t < probe.limit || (probe.t === probe.limit && item < hit))) {
          probe.limit = probe.t;
          hit = item;
          if (any) return hit;
        }
        continue;
      }
      const l = left[n];
      const r = right[n];
      const q = l * 6;
      const s = r * 6;
      // Push the child whose centre lies further along the ray first, so the nearer one is visited next.
      const ahead =
        (b[q] + b[q + 3] - b[s] - b[s + 3]) * dx +
        (b[q + 1] + b[q + 4] - b[s + 1] - b[s + 4]) * dy +
        (b[q + 2] + b[q + 5] - b[s + 2] - b[s + 5]) * dz;
      if (sp + 2 > stack.length) stack = this.growStack();
      stack[sp++] = ahead > 0 ? l : r;
      stack[sp++] = ahead > 0 ? r : l;
    }
    return hit;
  }

  /** Sum of internal node areas over the root area: the SAH quality measure (lower is better). */
  quality(): number {
    if (this.root < 0) return 0;
    let sum = 0;
    this.visit((n, isLeaf) => {
      if (!isLeaf) sum += this.nodeArea(n);
    });
    return sum / Math.max(this.nodeArea(this.root), 1e-300);
  }

  visit(fn: (node: number, isLeaf: boolean, depth: number) => void): void {
    const walk = (n: number, depth: number): void => {
      const leaf = this.left[n] < 0;
      fn(n, leaf, depth);
      if (!leaf) {
        walk(this.left[n], depth + 1);
        walk(this.right[n], depth + 1);
      }
    };
    if (this.root >= 0) walk(this.root, 0);
  }

  /** Structural self-check for tests: returns a description of the first violated invariant, or null. */
  validate(): string | null {
    let leaves = 0;
    let problem: string | null = null;
    this.visit((n, isLeaf) => {
      if (problem !== null) return;
      if (isLeaf) {
        leaves++;
        if (this.itemNode[this.right[n]] !== n) problem = `leaf ${n} and its item disagree`;
        return;
      }
      for (const c of [this.left[n], this.right[n]]) {
        if (this.parent[c] !== n) problem = `node ${c} has a wrong parent`;
      }
      const o = n * 6;
      const l = this.left[n] * 6;
      const r = this.right[n] * 6;
      for (let k = 0; k < 3; k++) {
        if (this.bounds[o + k] !== Math.min(this.bounds[l + k], this.bounds[r + k])) problem = `node ${n} min is stale`;
        if (this.bounds[o + 3 + k] !== Math.max(this.bounds[l + 3 + k], this.bounds[r + 3 + k])) problem = `node ${n} max is stale`;
      }
    });
    if (problem === null && leaves !== this.itemCount) problem = `${leaves} leaves for ${this.itemCount} items`;
    if (problem === null && this.root >= 0 && this.parent[this.root] !== -1) problem = 'root has a parent';
    return problem;
  }

  private createLeaf(item: number, box: AABB): number {
    if (item >= this.itemNode.length) {
      const next = new Int32Array(Math.max(item + 1, this.itemNode.length * 2)).fill(-1);
      next.set(this.itemNode);
      this.itemNode = next;
    }
    const n = this.allocNode();
    this.left[n] = -1;
    this.right[n] = item;
    this.itemNode[item] = n;
    const o = n * 6;
    this.bounds[o] = box.minX;
    this.bounds[o + 1] = box.minY;
    this.bounds[o + 2] = box.minZ;
    this.bounds[o + 3] = box.maxX;
    this.bounds[o + 4] = box.maxY;
    this.bounds[o + 5] = box.maxZ;
    return n;
  }

  private allocNode(): number {
    if (this.freeNode >= 0) {
      const n = this.freeNode;
      this.freeNode = this.parent[n];
      return n;
    }
    if (this.nodeTop === this.left.length) {
      const cap = this.left.length * 2;
      const grow = (a: Int32Array): Int32Array => {
        const b = new Int32Array(cap);
        b.set(a);
        return b;
      };
      this.left = grow(this.left);
      this.right = grow(this.right);
      this.parent = grow(this.parent);
      const bounds = new Float64Array(cap * 6);
      bounds.set(this.bounds);
      this.bounds = bounds;
    }
    return this.nodeTop++;
  }

  private releaseNode(n: number): void {
    this.parent[n] = this.freeNode;
    this.freeNode = n;
  }

  private growStack(): Int32Array<ArrayBuffer> {
    const next = new Int32Array(this.stack.length * 2);
    next.set(this.stack);
    this.stack = next;
    return next;
  }

  private nodeArea(n: number): number {
    const b = this.bounds;
    const o = n * 6;
    return area(b[o], b[o + 1], b[o + 2], b[o + 3], b[o + 4], b[o + 5]);
  }

  private unionArea(m: number, n: number): number {
    const b = this.bounds;
    const p = m * 6;
    const q = n * 6;
    return area(
      Math.min(b[p], b[q]), Math.min(b[p + 1], b[q + 1]), Math.min(b[p + 2], b[q + 2]),
      Math.max(b[p + 3], b[q + 3]), Math.max(b[p + 4], b[q + 4]), Math.max(b[p + 5], b[q + 5]),
    );
  }

  private refit(n: number): void {
    const b = this.bounds;
    const o = n * 6;
    const p = this.left[n] * 6;
    const q = this.right[n] * 6;
    b[o] = Math.min(b[p], b[q]);
    b[o + 1] = Math.min(b[p + 1], b[q + 1]);
    b[o + 2] = Math.min(b[p + 2], b[q + 2]);
    b[o + 3] = Math.max(b[p + 3], b[q + 3]);
    b[o + 4] = Math.max(b[p + 4], b[q + 4]);
    b[o + 5] = Math.max(b[p + 5], b[q + 5]);
  }

  private refitUp(from: number): void {
    for (let n = from; n >= 0; n = this.parent[n]) {
      this.refit(n);
      this.rotate(n);
    }
  }

  /** Swaps a child with a grandchild when that shrinks the area of the affected inner node. */
  private rotate(a: number): void {
    const b = this.left[a];
    const c = this.right[a];
    let bestGain = 1e-12 * this.nodeArea(a);
    let up = -1;
    let down = -1;
    let under = -1;
    if (this.left[c] >= 0) {
      const f = this.left[c];
      const g = this.right[c];
      const ac = this.nodeArea(c);
      const gainF = ac - this.unionArea(b, g);
      const gainG = ac - this.unionArea(b, f);
      if (gainF > bestGain) { bestGain = gainF; up = f; down = b; under = c; }
      if (gainG > bestGain) { bestGain = gainG; up = g; down = b; under = c; }
    }
    if (this.left[b] >= 0) {
      const d = this.left[b];
      const e = this.right[b];
      const ab = this.nodeArea(b);
      const gainD = ab - this.unionArea(c, e);
      const gainE = ab - this.unionArea(c, d);
      if (gainD > bestGain) { bestGain = gainD; up = d; down = c; under = b; }
      if (gainE > bestGain) { up = e; down = c; under = b; }
    }
    if (up < 0) return;
    if (this.left[a] === down) this.left[a] = up;
    else this.right[a] = up;
    if (this.left[under] === up) this.left[under] = down;
    else this.right[under] = down;
    this.parent[up] = a;
    this.parent[down] = under;
    this.refit(under);
  }

  /** Branch and bound over the total area increase caused by pairing the leaf with a node. */
  private findSibling(leaf: number): number {
    const leafArea = this.nodeArea(leaf);
    let best = this.root;
    let bestCost = Infinity;
    const walk = (n: number, inherited: number): void => {
      const direct = this.unionArea(n, leaf);
      const cost = direct + inherited;
      if (cost < bestCost) {
        bestCost = cost;
        best = n;
      }
      if (this.left[n] < 0) return;
      const down = inherited + direct - this.nodeArea(n);
      if (leafArea + down >= bestCost) return;
      const l = this.left[n];
      const r = this.right[n];
      // Visiting the cheaper child first tightens the bound sooner.
      if (this.unionArea(l, leaf) - this.nodeArea(l) <= this.unionArea(r, leaf) - this.nodeArea(r)) {
        walk(l, down);
        walk(r, down);
      } else {
        walk(r, down);
        walk(l, down);
      }
    };
    walk(this.root, 0);
    return best;
  }

  private centroid(n: number, axis: number): number {
    const o = n * 6 + axis;
    return (this.bounds[o] + this.bounds[o + 3]) * 0.5;
  }

  private buildRange(leaves: Int32Array, start: number, end: number): number {
    if (end - start === 1) return leaves[start];
    const mid = this.split(leaves, start, end);
    const n = this.allocNode();
    const l = this.buildRange(leaves, start, mid);
    const r = this.buildRange(leaves, mid, end);
    this.left[n] = l;
    this.right[n] = r;
    this.parent[l] = n;
    this.parent[r] = n;
    this.refit(n);
    return n;
  }

  /** Partitions `leaves[start, end)` at the best SAH bin boundary and returns the split position. */
  private split(leaves: Int32Array, start: number, end: number): number {
    let axis = 0;
    let lo = 0;
    let extent = -1;
    for (let k = 0; k < 3; k++) {
      let min = Infinity;
      let max = -Infinity;
      for (let i = start; i < end; i++) {
        const c = this.centroid(leaves[i], k);
        if (c < min) min = c;
        if (c > max) max = c;
      }
      if (max - min > extent) {
        extent = max - min;
        axis = k;
        lo = min;
      }
    }
    const mid = (start + end) >> 1;
    if (!(extent > 1e-12)) return mid;

    const { binCount, binBounds, rightArea, rightCount, bounds } = this;
    const scale = BINS / extent;
    const binOf = (leaf: number): number => Math.min(BINS - 1, Math.floor((this.centroid(leaf, axis) - lo) * scale));
    binCount.fill(0);
    for (let i = 0; i < BINS; i++) {
      binBounds.fill(Infinity, i * 6, i * 6 + 3);
      binBounds.fill(-Infinity, i * 6 + 3, i * 6 + 6);
    }
    for (let i = start; i < end; i++) {
      const bin = binOf(leaves[i]);
      const p = bin * 6;
      const o = leaves[i] * 6;
      binCount[bin]++;
      for (let k = 0; k < 3; k++) {
        binBounds[p + k] = Math.min(binBounds[p + k], bounds[o + k]);
        binBounds[p + 3 + k] = Math.max(binBounds[p + 3 + k], bounds[o + 3 + k]);
      }
    }
    const sweep = new Float64Array(6);
    const sweepArea = (): number => area(sweep[0], sweep[1], sweep[2], sweep[3], sweep[4], sweep[5]);
    const include = (bin: number): void => {
      for (let k = 0; k < 3; k++) {
        sweep[k] = Math.min(sweep[k], binBounds[bin * 6 + k]);
        sweep[3 + k] = Math.max(sweep[3 + k], binBounds[bin * 6 + 3 + k]);
      }
    };
    sweep.fill(Infinity, 0, 3).fill(-Infinity, 3, 6);
    let count = 0;
    for (let i = BINS - 1; i > 0; i--) {
      if (binCount[i] > 0) include(i);
      count += binCount[i];
      rightCount[i] = count;
      rightArea[i] = count > 0 ? sweepArea() : 0;
    }
    sweep.fill(Infinity, 0, 3).fill(-Infinity, 3, 6);
    count = 0;
    let bestCost = Infinity;
    let bestBin = -1;
    for (let i = 0; i < BINS - 1; i++) {
      if (binCount[i] > 0) include(i);
      count += binCount[i];
      if (count === 0 || rightCount[i + 1] === 0) continue;
      const cost = sweepArea() * count + rightArea[i + 1] * rightCount[i + 1];
      if (cost < bestCost) {
        bestCost = cost;
        bestBin = i;
      }
    }
    if (bestBin < 0) return mid;
    let i = start;
    let j = end - 1;
    while (i <= j) {
      if (binOf(leaves[i]) <= bestBin) i++;
      else {
        const t = leaves[i];
        leaves[i] = leaves[j];
        leaves[j] = t;
        j--;
      }
    }
    return i > start && i < end ? i : mid;
  }
}
