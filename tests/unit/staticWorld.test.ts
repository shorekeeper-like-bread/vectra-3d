import { describe, expect, it } from 'vitest';
import { IntList } from '../../src/engine/core/intList';
import { AABB, OBB, Ray, Rng, Vec3 } from '../../src/engine/core/math';
import { SpatialHash3D } from '../../src/engine/physics/spatialHash';
import { BOXES_PER_OWNER, GROUND, NO_FLY, SOLID, StaticWorld } from '../../src/engine/physics/staticWorld';

const v = (x: number, y: number, z: number): Vec3 => new Vec3(x, y, z);

function randomWorld(rng: Rng, n: number): StaticWorld {
  const world = new StaticWorld();
  world.bulkLoad(() => {
    for (let i = 0; i < n; i++) addRandom(world, rng, i);
  });
  return world;
}

function addRandom(world: StaticWorld, rng: Rng, owner: number): void {
  const flags = rng.chance(0.2) ? NO_FLY : SOLID;
  world.addBox(rng.range(-60, 60), rng.range(0, 40), rng.range(-60, 60), rng.range(0.05, 12), rng.range(0.05, 20), rng.range(0.05, 12), rng.range(-4, 4), flags, owner);
}

const distance = (world: StaticWorld, id: number, p: Vec3): number => {
  const box = world.getOBB(id, new OBB());
  const l = box.toLocal(p, v(0, 0, 0));
  return Math.hypot(Math.max(Math.abs(l.x) - box.half.x, 0), Math.max(Math.abs(l.y) - box.half.y, 0), Math.max(Math.abs(l.z) - box.half.z, 0));
};

const live = (world: StaticWorld): number[] => {
  const ids: number[] = [];
  for (let i = 0; i < world.highWater; i++) if (world.alive[i] === 1) ids.push(i);
  return ids;
};

describe('StaticWorld', () => {
  it('raycasts, sweeps, corridors and region queries match brute force while boxes come and go', () => {
    const rng = new Rng(21);
    const ray = new Ray();
    const box = new OBB();
    let hits = 0;
    for (let scene = 0; scene < 40; scene++) {
      const world = randomWorld(rng, 80);
      for (let round = 0; round < 25; round++) {
        world.removeOwner(rng.int(0, 99));
        addRandom(world, rng, 100 + round);
        expect(world.bvh.validate()).toBeNull();
        const ids = live(world);
        const mask = rng.pick([SOLID, NO_FLY, SOLID | NO_FLY]);

        const o = v(rng.range(-80, 80), rng.range(-5, 60), rng.range(-80, 80));
        const d = v(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)).normalize();
        ray.set(o.x, o.y, o.z, d.x, d.y, d.z);
        let best = Infinity;
        for (const id of ids) {
          if ((world.flags[id] & mask) === 0) continue;
          const t = ray.intersectOBB(world.getOBB(id, box), 200);
          if (t >= 0) best = Math.min(best, t);
        }
        const hit = world.raycast(o, d, 200, mask);
        expect(hit).toBe(best < Infinity);
        if (hit) {
          hits++;
          expect(world.hit.t).toBeCloseTo(best, 9);
          if (best > 0) expect(world.hit.normal.dot(d)).toBeLessThan(1e-9);
          expect(distance(world, world.hit.box, o.clone().addScaled(d, world.hit.t))).toBeLessThan(1e-7);
        }

        const r = rng.range(0.1, 2);
        const move = v(rng.range(-60, 60), rng.range(-30, 30), rng.range(-60, 60));
        const start = ids.reduce((m, id) => ((world.flags[id] & mask) === 0 ? m : Math.min(m, distance(world, id, o))), Infinity);
        if (start > r) {
          const swept = world.sweepSphere(o, move, r, mask);
          const p = v(0, 0, 0);
          let first = -1;
          for (let k = 0; k <= 400 && first < 0; k++) {
            p.copy(o).addScaled(move, k / 400);
            if (ids.some((id) => (world.flags[id] & mask) !== 0 && distance(world, id, p) <= r)) first = k / 400;
          }
          if (first >= 0) {
            expect(swept).toBe(true);
            expect(world.hit.t).toBeLessThanOrEqual(first + 1e-9);
          }
          if (swept) {
            const t = world.hit.t;
            const at = p.copy(o).addScaled(move, t);
            const nearest = Math.min(...ids.filter((id) => (world.flags[id] & mask) !== 0).map((id) => distance(world, id, at)));
            expect(Math.abs(nearest - r)).toBeLessThan(1e-5);
          }
          const end = p.copy(o).add(move);
          if (world.corridorBlocked(o, end, r, mask) !== swept) {
            // The two tests may only disagree on a graze within tolerance.
            expect(world.corridorBlocked(o, end, r + 1e-5, mask)).not.toBe(world.corridorBlocked(o, end, r - 1e-5, mask));
          }
        }

        const q = new AABB().setCenterHalf(v(rng.range(-60, 60), rng.range(0, 40), rng.range(-60, 60)), v(rng.range(1, 40), rng.range(1, 40), rng.range(1, 40)));
        const got = world.queryRegion(q, mask, new IntList());
        const want = ids.filter((id) => (world.flags[id] & mask) !== 0 && world.boundsOf(id, new AABB()).intersects(q));
        expect([...got.data.subarray(0, got.length)]).toEqual(want);
      }
    }
    expect(hits).toBeGreaterThan(300);
  });

  it('derives box ids from owner and order alone, whatever was added and removed before', () => {
    const add = (world: StaticWorld, owner: number, n: number): void => {
      for (let k = 0; k < n; k++) world.addBox(owner * 10, k * 3 + 1, 0, 1, 1, 1, 0, SOLID, owner);
    };
    const edited = new StaticWorld();
    for (let owner = 0; owner < 5; owner++) add(edited, owner, 3);
    edited.removeOwner(2);
    expect(edited.boxesOf(2)).toEqual([]);
    edited.removeOwner(4);
    add(edited, 2, 7);
    expect(edited.bvh.validate()).toBeNull();

    const fresh = new StaticWorld();
    fresh.bulkLoad(() => {
      add(fresh, 0, 3);
      add(fresh, 1, 3);
      add(fresh, 2, 7);
      add(fresh, 3, 3);
    });
    expect(live(edited)).toEqual(live(fresh));
    expect(edited.highWater).toBe(fresh.highWater);
    for (let owner = 0; owner < 5; owner++) expect(edited.boxesOf(owner)).toEqual(fresh.boxesOf(owner));
    for (const id of live(edited)) expect([edited.owner[id], edited.cy[id]]).toEqual([fresh.owner[id], fresh.cy[id]]);
  });

  it('refuses more boxes than an owner has ids for, and leaves the neighbours alone', () => {
    const world = new StaticWorld();
    for (let k = 0; k < BOXES_PER_OWNER; k++) world.addBox(0, k * 3, 0, 1, 1, 1, 0, SOLID, 7);
    expect(() => world.addBox(0, 99, 0, 1, 1, 1, 0, SOLID, 7)).toThrow(/more than/);
    world.addBox(0, 99, 0, 1, 1, 1, 0, SOLID, 8);
    expect(world.boxesOf(7)).toHaveLength(BOXES_PER_OWNER);
    expect(world.boxesOf(8)).toHaveLength(1);
  });

  it('grows past its initial capacity and refuses invalid boxes', () => {
    const world = new StaticWorld();
    world.bulkLoad(() => {
      for (let i = 0; i < 9000; i++) world.addBox((i % 100) * 3, 1, Math.floor(i / 100) * 3, 1, 1, 1, 0, i % 2 ? SOLID : GROUND, i);
    });
    expect(world.bvh.itemCount).toBe(9000);
    expect(world.raycast(v(3 * 57, 10, 3 * 89), v(0, -1, 0), 50, SOLID)).toBe(true);
    expect(world.hit.t).toBeCloseTo(8, 12);
    for (const bad of [0, -1, NaN, Infinity]) expect(() => world.addBox(0, 0, 0, bad, 1, 1, 0, SOLID, 1)).toThrow(/invalid/);
    expect(() => world.addBox(NaN, 0, 0, 1, 1, 1, 0, SOLID, 1)).toThrow(/invalid/);
    world.clear();
    expect(world.raycast(v(0, 10, 0), v(0, -1, 0), 50, SOLID)).toBe(false);
  });
});

describe('SpatialHash3D', () => {
  it('returns exactly the neighbours brute force finds, each once', () => {
    const rng = new Rng(31);
    const out = new IntList();
    for (let scene = 0; scene < 300; scene++) {
      const grid = new SpatialHash3D(rng.range(0.5, 40));
      const n = rng.int(0, 200);
      const span = rng.range(1, 400);
      const pts: Vec3[] = [];
      let biggest = 0;
      grid.begin(n);
      for (let i = 0; i < n; i++) {
        const p = v(rng.range(-span, span), rng.range(-span, span), rng.range(-span, span));
        const r = rng.range(0, 3);
        biggest = Math.max(biggest, r);
        pts.push(p);
        expect(grid.add(p, r)).toBe(i);
      }
      grid.end();
      for (let q = 0; q < 10; q++) {
        const c = n > 0 && rng.chance(0.5) ? pts[rng.int(0, n - 1)] : v(rng.range(-span, span), rng.range(-span, span), rng.range(-span, span));
        const r = rng.range(0, span * 0.5);
        grid.query(c, r, out.clear());
        const reach = r + biggest;
        const want = pts.map((_, i) => i).filter((i) => {
          const dx = pts[i].x - c.x;
          const dy = pts[i].y - c.y;
          const dz = pts[i].z - c.z;
          return dx * dx + dy * dy + dz * dz <= reach * reach;
        });
        expect([...out.sort().data.subarray(0, out.length)]).toEqual(want);
      }
    }
  });
});
