import { describe, expect, it } from 'vitest';
import { IntList } from '../../src/engine/core/intList';
import { AABB, hash32, Ray, RayProbe, Rng } from '../../src/engine/core/math';
import { BVH } from '../../src/engine/physics/bvh';

const randomBox = (rng: Rng, span: number): AABB => {
  const flat = rng.chance(0.15);
  return new AABB().setCenterHalf(
    { x: rng.range(-span, span), y: rng.range(-span, span), z: rng.range(-span, span) },
    { x: rng.range(0.01, span * 0.1), y: flat ? 0 : rng.range(0.01, span * 0.2), z: rng.range(0.01, span * 0.1) },
  );
};

const sorted = (list: IntList): number[] => [...list.data.subarray(0, list.length)].sort((a, b) => a - b);

function check(bvh: BVH, boxes: Map<number, AABB>, rng: Rng, span: number): void {
  expect(bvh.validate()).toBeNull();
  const out = new IntList();
  const probe = new RayProbe();
  const leaf = (item: number, state: RayProbe): boolean => {
    state.t = RAY.intersectAABB(boxes.get(item) as AABB, state.limit);
    return state.t >= 0;
  };
  for (let q = 0; q < 6; q++) {
    const b = randomBox(rng, span);
    const expected = [...boxes].filter(([, box]) => box.intersects(b)).map(([id]) => id).sort((x, y) => x - y);
    bvh.queryAABB(b, out.clear());
    expect(sorted(out)).toEqual(expected);

    // A third of the rays run exactly along an axis, some of them exactly along a box face.
    const axis = rng.int(0, 8);
    RAY.set(
      rng.range(-span, span), rng.range(-span, span), rng.range(-span, span),
      axis === 0 ? 1 : axis > 2 ? rng.range(-1, 1) : 0, axis === 1 ? -1 : axis > 2 ? rng.range(-1, 1) : 0, axis === 2 ? 1 : axis > 2 ? rng.range(-1, 1) : 0,
    );
    if (axis < 3 && boxes.size > 0) RAY.origin.x = ([...boxes.values()][rng.int(0, boxes.size - 1)]).minX;
    const tMax = rng.range(0.1, span * 4);
    let bestT = Infinity;
    let bestId = -1;
    for (const [id, box] of [...boxes].sort((x, y) => x[0] - y[0])) {
      const t = RAY.intersectAABB(box, tMax);
      if (t >= 0 && t < bestT) {
        bestT = t;
        bestId = id;
      }
    }
    probe.limit = tMax;
    const hit = bvh.raycast(RAY.origin, RAY.dir, probe, leaf);
    expect(hit).toBe(bestId);
    expect(probe.limit).toBe(hit >= 0 ? bestT : tMax);
    probe.limit = tMax;
    expect(bvh.raycast(RAY.origin, RAY.dir, probe, leaf, true) >= 0).toBe(bestId >= 0);
  }
}
const RAY = new Ray();

describe('BVH', () => {
  it('matches brute force on 1 000 random scenes, before and after live edits', () => {
    const scratch = new AABB();
    let compared = 0;
    for (let scene = 0; scene < 1000; scene++) {
      const rng = new Rng(scene + 1);
      const span = rng.range(5, 500);
      const n = rng.int(0, 90);
      const boxes = new Map<number, AABB>();
      for (let i = 0; i < n; i++) boxes.set(i * 3, randomBox(rng, span));
      const bvh = new BVH(8);
      bvh.build([...boxes.keys()], scratch, (item, out) => void out.copy(boxes.get(item) as AABB));
      check(bvh, boxes, rng, span);
      for (let e = 0; e < 25; e++) {
        const ids = [...boxes.keys()];
        if (ids.length > 0 && rng.chance(0.5)) {
          const id = rng.pick(ids);
          boxes.delete(id);
          expect(bvh.remove(id)).toBe(true);
          expect(bvh.remove(id)).toBe(false);
        } else {
          const id = 1000 + e;
          const box = rng.chance(0.2) && ids.length > 0 ? (boxes.get(rng.pick(ids)) as AABB).clone() : randomBox(rng, span);
          boxes.set(id, box);
          bvh.insert(id, box);
        }
      }
      check(bvh, boxes, rng, span);
      compared++;
    }
    expect(compared).toBe(1000);
  });

  it('agrees with brute force on a lattice, where faces touch and rays hit several boxes at once', () => {
    const rng = new Rng(5);
    const out = new IntList();
    const probe = new RayProbe();
    let ties = 0;
    for (let scene = 0; scene < 400; scene++) {
      const boxes: AABB[] = [];
      for (let i = 0; i < 60; i++) {
        const x = rng.int(-4, 4);
        const y = rng.int(-4, 4);
        const z = rng.int(-4, 4);
        boxes.push(new AABB().set(x, y, z, x + rng.int(0, 2), y + rng.int(0, 2), z + rng.int(0, 2)));
      }
      const bvh = new BVH();
      // Insert in random order: the answer must not depend on it.
      const order = boxes.map((_, i) => i).sort((a, b) => hash32(scene, a) - hash32(scene, b));
      for (const i of order) bvh.insert(i, boxes[i]);
      const leaf = (i: number, p: RayProbe): boolean => (p.t = RAY.intersectAABB(boxes[i], p.limit)) >= 0;
      for (let q = 0; q < 20; q++) {
        const x = rng.int(-4, 4);
        const y = rng.int(-4, 4);
        const z = rng.int(-4, 4);
        const region = new AABB().set(x, y, z, x + rng.int(0, 2), y + rng.int(0, 2), z + rng.int(0, 2));
        bvh.queryAABB(region, out.clear());
        expect(sorted(out)).toEqual(boxes.map((_, i) => i).filter((i) => boxes[i].intersects(region)));
        const axis = rng.int(0, 2);
        RAY.set(axis === 0 ? -9 : x, axis === 1 ? -9 : y, axis === 2 ? -9 : z, axis === 0 ? 1 : 0, axis === 1 ? 1 : 0, axis === 2 ? 1 : 0);
        const t = boxes.map((b) => RAY.intersectAABB(b, 40));
        const best = Math.min(...t.filter((d) => d >= 0));
        if (t.filter((d) => d === best).length > 1) ties++;
        probe.limit = 40;
        expect(bvh.raycast(RAY.origin, RAY.dir, probe, leaf)).toBe(best < Infinity ? t.indexOf(best) : -1);
      }
    }
    expect(ties).toBeGreaterThan(500);
  });

  it('keeps its quality when a whole city is built by single insertions', () => {
    const rng = new Rng(77);
    const boxes: AABB[] = [];
    for (let i = 0; i < 3000; i++) {
      const h = rng.range(4, 120);
      boxes.push(new AABB().setCenterHalf({ x: rng.range(-500, 500), y: h, z: rng.range(-500, 500) }, { x: rng.range(4, 15), y: h, z: rng.range(4, 15) }));
    }
    const built = new BVH();
    built.build(boxes.map((_, i) => i), new AABB(), (i, out) => void out.copy(boxes[i]));
    const grown = new BVH();
    boxes.forEach((b, i) => grown.insert(i, b));
    expect(grown.validate()).toBeNull();
    expect(grown.quality()).toBeLessThan(built.quality() * 1.35);
    let depth = 0;
    grown.visit((_, __, d) => { depth = Math.max(depth, d); });
    expect(depth).toBeLessThan(40);
  });

  it('rejects duplicate items and invalid bounds', () => {
    const bvh = new BVH();
    const ok = new AABB().set(0, 0, 0, 1, 1, 1);
    bvh.insert(4, ok);
    expect(() => bvh.insert(4, ok)).toThrow(/already/);
    expect(() => bvh.insert(5, new AABB().set(NaN, 0, 0, 1, 1, 1))).toThrow(/NaN/);
    expect(() => bvh.insert(5, new AABB())).toThrow(/empty/);
    expect(bvh.itemCount).toBe(1);
    expect(bvh.validate()).toBeNull();
  });
});
