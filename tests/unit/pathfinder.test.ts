import { describe, expect, it } from 'vitest';
import { FREE, Octree } from '../../src/engine/ai/octree';
import { Pathfinder3D, PlanResult } from '../../src/engine/ai/pathfinder3D';
import { IndexedHeap } from '../../src/engine/core/heap';
import { IntList } from '../../src/engine/core/intList';
import { AABB, Rng, Vec3 } from '../../src/engine/core/math';
import { NO_FLY, SOLID } from '../../src/engine/physics/staticWorld';
import { cityWorld, clutter, freeLeaves, ownerBounds } from '../helpers/city';
import { generateCity } from '../../src/engine/procedural/cityGenerator';

const SMALL = { halfX: 60, halfZ: 60, floor: 8, ceiling: 70, leaf: 4, clearance: 4 };

const point = (f: Pathfinder3D, k: number): Vec3 => new Vec3(f.points[3 * k], f.points[3 * k + 1], f.points[3 * k + 2]);
const cost = (a: Vec3, b: Vec3): number => Math.hypot(a.x - b.x, 1.35 * (a.y - b.y), a.z - b.z);

function pathCost(f: Pathfinder3D): number {
  let sum = 0;
  for (let k = 0; k + 1 < f.count; k++) sum += cost(point(f, k), point(f, k + 1));
  return sum;
}

/** Cheapest route from leaf centre to leaf centre by plain Dijkstra, or Infinity. */
function graphCost(tree: Octree, from: Vec3, to: Vec3): number {
  const centre = (n: number): Vec3 => tree.center(n, new Vec3());
  const first = tree.locate(from);
  const last = tree.locate(to);
  const heap = new IndexedHeap(tree.count);
  heap.key.fill(Infinity);
  const done = new Set<number>();
  const near = new IntList();
  heap.key[first] = cost(from, centre(first));
  heap.update(first);
  for (let n = heap.pop(); n >= 0; n = heap.pop()) {
    if (n === last) return heap.key[n] + cost(centre(n), to);
    done.add(n);
    tree.neighbours(n, near.clear());
    for (let k = 0; k < near.length; k++) {
      const m = near.data[k];
      const c = heap.key[n] + cost(centre(n), centre(m));
      if (done.has(m) || c >= heap.key[m]) continue;
      heap.key[m] = c;
      heap.update(m);
    }
  }
  return Infinity;
}

/** Corners that could be moved 0.4 m towards the chord of their neighbours without leaving free air. */
function looseCorners(tree: Octree, f: Pathfinder3D): number {
  let loose = 0;
  for (let k = 1; k + 1 < f.count; k++) {
    const [a, b, c] = [point(f, k - 1), point(f, k), point(f, k + 1)];
    const chord = c.clone().sub(a);
    const u = Math.min(1, Math.max(0, b.clone().sub(a).dot(chord) / chord.lengthSq()));
    const way = a.clone().addScaled(chord, u).sub(b);
    if (way.length() < 0.5) continue;
    const q = b.clone().addScaled(way, 0.4 / way.length());
    if (tree.segmentFree(a, q) && tree.segmentFree(q, c)) loose++;
  }
  return loose;
}

describe('Pathfinder3D', () => {
  it('finds a path exactly when one exists, clear of every box, tight, and never longer than the best one through leaf centres', () => {
    const rng = new Rng(11);
    let found = 0;
    let unreachable = 0;
    let worst = 0;
    let corners = 0;
    let loose = 0;
    for (let scene = 0; scene < 12; scene++) {
      const world = clutter(rng, 30, 60);
      // A sealed box of no-fly slabs with free air inside.
      for (const [x, y, z, a, b, c] of [[0, 20, 0, 14, 1, 14], [0, 50, 0, 14, 1, 14], [-14, 35, 0, 1, 16, 14], [14, 35, 0, 1, 16, 14], [0, 35, -14, 14, 16, 1], [0, 35, 14, 14, 16, 1]]) {
        world.addBox(x, y, z, a, b, c, 0, NO_FLY, 500);
      }
      const tree = new Octree(world, SMALL);
      const finder = new Pathfinder3D(tree);
      const leaves = freeLeaves(tree);
      const a = new Vec3();
      const b = new Vec3();
      for (let k = 0; k < 120; k++) {
        const box = new AABB();
        for (const p of [a, b]) {
          tree.boundsOf(rng.pick(leaves), box);
          p.set(rng.range(box.minX, box.maxX), rng.range(box.minY, box.maxY), rng.range(box.minZ, box.maxZ));
        }
        if (k % 8 === 0) b.set(rng.range(-3, 3), rng.range(32, 38), rng.range(-3, 3));
        if (!tree.isFree(b)) continue;
        const best = graphCost(tree, a, b);
        const result = finder.plan(a, b);
        if (best === Infinity) {
          expect(result).toBe(PlanResult.UNREACHABLE);
          expect(finder.count).toBe(0);
          unreachable++;
          continue;
        }
        expect(result).toBe(PlanResult.OK);
        found++;
        expect(point(finder, 0).distanceTo(a)).toBe(0);
        expect(point(finder, finder.count - 1).distanceTo(b)).toBe(0);
        for (let i = 0; i + 1 < finder.count; i++) {
          expect(tree.segmentFree(point(finder, i), point(finder, i + 1))).toBe(true);
          expect(world.corridorBlocked(point(finder, i), point(finder, i + 1), 3.99, SOLID | NO_FLY)).toBe(false);
        }
        worst = Math.max(worst, pathCost(finder) / best);
        corners += finder.count - 2;
        loose += looseCorners(tree, finder);
      }
    }
    expect(found).toBeGreaterThan(1000);
    expect(unreachable).toBeGreaterThan(20);
    expect(worst).toBeLessThanOrEqual(1);
    expect(corners).toBeGreaterThan(1000);
    expect(loose / corners).toBeLessThan(0.01);
  });

  it('gives up quickly on a goal in a closed pocket of a large city', () => {
    const city = generateCity({ seed: 5, blocksX: 14, blocksZ: 14 });
    const world = cityWorld(city);
    const tree = new Octree(world, { ...SMALL, halfX: city.halfX + 16, halfZ: city.halfZ + 16, ceiling: 320 });
    const finder = new Pathfinder3D(tree);
    const from = new Vec3(-400, 300, -400);
    const to = new Vec3(100, 290, 100);
    expect(finder.plan(from, to)).toBe(PlanResult.OK);
    for (const [x, y, z, a, b, c] of [[0, -20, 0, 20, 1, 20], [0, 20, 0, 20, 1, 20], [-20, 0, 0, 1, 20, 20], [20, 0, 0, 1, 20, 20], [0, 0, -20, 20, 20, 1], [0, 0, 20, 20, 20, 1]]) {
      world.addBox(to.x + x, to.y + y, to.z + z, a, b, c, 0, NO_FLY, 9000);
    }
    tree.update(ownerBounds(world, 9000));
    expect(tree.isFree(to)).toBe(true);
    expect(finder.plan(from, to)).toBe(PlanResult.UNREACHABLE);
    expect(finder.expansions).toBeLessThan(2000);
    expect(finder.plan(to, from)).toBe(PlanResult.UNREACHABLE);
  });

  it('reports blocked end points and plans the same path again after unrelated plans', () => {
    const world = clutter(new Rng(12), 0, 10);
    world.addBox(0, 30, 0, 10, 30, 10, 0.2, SOLID, 1);
    const tree = new Octree(world, SMALL);
    const finder = new Pathfinder3D(tree);
    const west = new Vec3(-40, 20, 3);
    const east = new Vec3(40, 20, -3);
    const inside = new Vec3(0, 20, 0);
    expect(tree.child[tree.locate(west)]).toBe(FREE);
    expect(finder.plan(inside, west)).toBe(PlanResult.START_BLOCKED);
    expect(finder.plan(west, inside)).toBe(PlanResult.GOAL_BLOCKED);
    expect(finder.plan(west, new Vec3(0, 5000, 0))).toBe(PlanResult.GOAL_BLOCKED);
    expect(finder.plan(new Vec3(NaN, 0, 0), west)).toBe(PlanResult.START_BLOCKED);
    expect(finder.plan(west, east)).toBe(PlanResult.OK);
    const first = Array.from(finder.points.subarray(0, 3 * finder.count));
    expect(finder.count).toBeGreaterThan(2);
    expect(finder.plan(west, west)).toBe(PlanResult.OK);
    expect(finder.count).toBe(2);
    finder.plan(east, west);
    finder.plan(west, east);
    expect(Array.from(finder.points.subarray(0, 3 * finder.count))).toEqual(first);
    // Around the box, not over it, and close to the shortest detour.
    expect(pathCost(finder)).toBeLessThan(1.2 * cost(west, east));
  });
});
