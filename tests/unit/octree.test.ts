import { describe, expect, it } from 'vitest';
import type { AirspaceOptions } from '../../src/engine/ai/octree';
import { OCCUPIED, Octree } from '../../src/engine/ai/octree';
import { IntList } from '../../src/engine/core/intList';
import type { ReadonlyVec3 } from '../../src/engine/core/math';
import { AABB, OBB, Rng, Vec3 } from '../../src/engine/core/math';
import { NO_FLY, SOLID } from '../../src/engine/physics/staticWorld';
import { placeBuilding } from '../../src/engine/procedural/building';
import { generateCity } from '../../src/engine/procedural/cityGenerator';
import { cityWorld, clutter, freeLeaves, ownerBounds, randomBuilding } from '../helpers/city';
import { boxesIntersectByClipping } from '../helpers/oracles';

const SMALL: AirspaceOptions = { halfX: 50, halfZ: 38, floor: 8, ceiling: 70, leaf: 4, clearance: 4 };

const show = (p: ReadonlyVec3): string => `(${p.x}, ${p.y}, ${p.z})`;

function expectSameTree(a: Octree, b: Octree): void {
  let i = 0;
  while (i < b.count && a.child[i] === b.child[i] && a.cell[i] === b.cell[i] && a.scale[i] === b.scale[i]) i++;
  expect([a.count, i]).toEqual([b.count, b.count]);
}

describe('Octree', () => {
  it('occupies exactly the voxels that touch an inflated box or lie outside the airspace', () => {
    const rng = new Rng(1);
    let free = 0;
    let occupied = 0;
    let skipped = 0;
    for (let scene = 0; scene < 8; scene++) {
      const world = clutter(rng, 14, 55);
      const tree = new Octree(world, SMALL);
      const { leaf, clearance, air } = tree;
      // Large enough to be few, small enough that their centres are useful places to fly through.
      const largest = Math.max(...freeLeaves(tree).map((n) => leaf << tree.scale[n]));
      expect(largest).toBeLessThanOrEqual(32);
      expect(largest).toBeGreaterThanOrEqual(8);
      const cube = new OBB();
      const bounds = new AABB();
      const boxes: [OBB, OBB, AABB][] = [];
      for (let id = 16; id < world.highWater; id++) {
        if (world.alive[id] === 0) continue;
        const grown = [-1e-6, 1e-6].map((e) => {
          const box = world.getOBB(id, new OBB());
          box.half.set(box.half.x + clearance + e, box.half.y + clearance + e, box.half.z + clearance + e);
          return box;
        });
        boxes.push([grown[0], grown[1], grown[1].toAABB(new AABB())]);
      }
      const p = new Vec3();
      for (let x = 0; x < tree.cells; x++) for (let y = 0; y < tree.cells; y++) for (let z = 0; z < tree.cells; z++) {
        p.set(tree.originX + (x + 0.5) * leaf, (y + 0.5) * leaf, tree.originZ + (z + 0.5) * leaf);
        const inside = x >= air.x0 && x < air.x1 && y >= air.y0 && y < air.y1 && z >= air.z0 && z < air.z1;
        cube.setYaw(p.x, p.y, p.z, leaf / 2, leaf / 2, leaf / 2, 1, 0);
        cube.toAABB(bounds);
        const close = inside ? boxes.filter(([, , b]) => b.intersects(bounds)) : [];
        const surely = close.some(([inner]) => boxesIntersectByClipping(cube, inner));
        const maybe = surely || close.some(([, outer]) => boxesIntersectByClipping(cube, outer));
        if (inside && surely !== maybe) {
          skipped++;
          continue;
        }
        const want = inside && !surely;
        if (tree.isFree(p) !== want) expect.fail(`voxel ${x},${y},${z} of scene ${scene}: free should be ${want}`);
        if (want) free++;
        else occupied++;
      }
    }
    expect(free).toBeGreaterThan(5000);
    expect(occupied).toBeGreaterThan(5000);
    expect(skipped).toBeLessThan(20);
  });

  it('leaves open air in voxels of 32 m, which are few and still give the planner something to choose from', () => {
    const tree = new Octree(clutter(new Rng(3), 0, 10), { halfX: 256, halfZ: 256, floor: 0, ceiling: 256, leaf: 4, clearance: 4 });
    const leaves = freeLeaves(tree);
    expect(new Set(leaves.map((n) => tree.leaf << tree.scale[n]))).toEqual(new Set([32]));
    expect(leaves.length).toBe(16 * 16 * 8);
  });

  it('is the same after any sequence of local edits as after a rebuild from scratch', () => {
    const rng = new Rng(2);
    for (let scene = 0; scene < 6; scene++) {
      const world = clutter(rng, 6, 45);
      const tree = new Octree(world, SMALL);
      const owners: number[] = [];
      let next = 100;
      for (let step = 0; step < 40; step++) {
        const dirty = new AABB().makeEmpty();
        if (owners.length > 0 && rng.chance(0.5)) {
          const k = rng.int(0, owners.length - 1);
          dirty.union(ownerBounds(world, owners[k]));
          world.removeOwner(owners[k]);
          if (rng.chance(0.5)) owners.splice(k, 1);
          else {
            placeBuilding(world, randomBuilding(rng, 60), owners[k]);
            dirty.union(ownerBounds(world, owners[k]));
          }
        } else {
          placeBuilding(world, randomBuilding(rng, 60), next);
          dirty.union(ownerBounds(world, next));
          owners.push(next++);
        }
        tree.update(dirty);
        expectSameTree(tree, new Octree(world, SMALL));
      }
    }
  });

  it('grows its storage while it voxelises a whole city, and updates it locally', () => {
    const city = generateCity({ seed: 3, blocksX: 14, blocksZ: 14 });
    const world = cityWorld(city);
    const options = { halfX: city.halfX + 16, halfZ: city.halfZ + 16, floor: 8, ceiling: 320, leaf: 4, clearance: 4 };
    const tree = new Octree(world, options);
    expect(tree.count).toBeGreaterThan(200_000);
    const all = tree.visited;
    placeBuilding(world, { x: 30, y: 0, z: -40, yaw: 0.5, w: 50, h: 260, d: 50, style: 2, seed: 1, district: 0 }, 5000);
    tree.update(ownerBounds(world, 5000));
    expect(tree.visited).toBeLessThan(all / 10);
    expectSameTree(tree, new Octree(world, options));
  });

  it('answers line-of-sight queries like an exact test against every voxel', () => {
    const rng = new Rng(3);
    let clear = 0;
    let blocked = 0;
    for (let scene = 0; scene < 5; scene++) {
      const tree = new Octree(clutter(rng, 16, 50), SMALL);
      const solid: AABB[] = [];
      for (let n = 0; n < tree.count; n++) if (tree.child[n] === OCCUPIED) solid.push(tree.boundsOf(n, new AABB()));
      const a = new Vec3();
      const b = new Vec3();
      for (let k = 0; k < 1500; k++) {
        const snap = (v: number): number => (k % 3 === 0 ? Math.round(v / 2) * 2 : v); // onto faces, edges and corners
        a.set(snap(rng.range(-52, 52)), snap(rng.range(6, 72)), snap(rng.range(-40, 40)));
        b.set(snap(rng.range(-52, 52)), snap(rng.range(6, 72)), snap(rng.range(-40, 40)));
        if (k % 5 === 0) b.y = a.y;
        if (k % 7 === 0) b.x = a.x;
        const touches = (e: number): boolean => solid.some((s) => new AABB().copy(s).inflate(e).intersectsSegment(a, b));
        const free = tree.segmentFree(a, b);
        if (free && touches(-1e-6)) expect.fail(`segment ${show(a)} → ${show(b)} crosses an occupied voxel`);
        if (!free && !touches(1e-6)) expect.fail(`segment ${show(a)} → ${show(b)} is clear`);
        if (free) clear++;
        else blocked++;
      }
      expect(tree.segmentFree(a.set(0, NaN, 0), b)).toBe(false);
      expect(tree.segmentFree(b, a.set(0, Infinity, 0))).toBe(false);
      expect(tree.isFree(a)).toBe(false);
    }
    expect(clear).toBeGreaterThan(300);
    expect(blocked).toBeGreaterThan(300);
  });

  it('lists every free leaf that shares a face, once', () => {
    const rng = new Rng(4);
    const tree = new Octree(clutter(rng, 9, 45), SMALL);
    const leaves = freeLeaves(tree);
    const bounds = leaves.map((n) => tree.boundsOf(n, new AABB()));
    const found = new IntList();
    leaves.forEach((n, i) => {
      const a = bounds[i];
      const want = leaves.filter((_, j) => {
        const b = bounds[j];
        const ox = Math.min(a.maxX, b.maxX) - Math.max(a.minX, b.minX);
        const oy = Math.min(a.maxY, b.maxY) - Math.max(a.minY, b.minY);
        const oz = Math.min(a.maxZ, b.maxZ) - Math.max(a.minZ, b.minZ);
        return Math.min(ox, oy, oz) === 0 && [ox, oy, oz].filter((o) => o > 0).length === 2;
      });
      tree.neighbours(n, found.clear());
      expect(Array.from(found.data.subarray(0, found.length)).sort((p, q) => p - q)).toEqual(want);
    });
  });

  it('finds the nearest acceptable free point', () => {
    const rng = new Rng(6);
    const tree = new Octree(clutter(rng, 20, 45), SMALL);
    const leaves = freeLeaves(tree).map((n) => tree.boundsOf(n, new AABB()));
    const margin = 0.5;
    const p = new Vec3();
    const out = new Vec3();
    for (let k = 0; k < 400; k++) {
      p.set(rng.range(-60, 40), rng.range(-5, 80), rng.range(-50, 50));
      const accept = (q: { x: number }): boolean => k % 2 === 0 || q.x > p.x - 1;
      let best = Infinity;
      for (const b of leaves) {
        const q = new Vec3(
          Math.min(b.maxX - margin, Math.max(b.minX + margin, p.x)),
          Math.min(b.maxY - margin, Math.max(b.minY + margin, p.y)),
          Math.min(b.maxZ - margin, Math.max(b.minZ + margin, p.z)),
        );
        if (accept(q)) best = Math.min(best, q.distanceTo(p));
      }
      expect(tree.nearestFree(p, 1000, margin, accept, out)).toBe(true);
      expect(out.distanceTo(p)).toBeCloseTo(best, 9);
      expect(tree.isFree(out)).toBe(true);
      expect(tree.nearestFree(p, best * 0.99, margin, accept, out)).toBe(false);
    }
  });

  it('treats no-fly zones like walls and ignores the ground and other flags', () => {
    const rng = new Rng(7);
    const world = clutter(rng, 0, 10);
    const tree = new Octree(world, SMALL);
    const p = new Vec3(1, 9, 1);
    expect(tree.isFree(p)).toBe(true);
    for (const flag of [SOLID, NO_FLY]) {
      world.addBox(0, 20, 0, 5, 20, 5, 0.3, flag, 1);
      tree.update(ownerBounds(world, 1));
      expect(tree.isFree(p)).toBe(false);
      const dirty = ownerBounds(world, 1);
      world.removeOwner(1);
      tree.update(dirty);
      expect(tree.isFree(p)).toBe(true);
    }
  });
});
