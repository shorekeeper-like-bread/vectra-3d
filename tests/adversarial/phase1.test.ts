import { describe, expect, it } from 'vitest';
import { World } from '../../src/engine/core/ecs';
import { IntList } from '../../src/engine/core/intList';
import { AABB, OBB, Quat, RayProbe, Rng, Simplex3, Vec3 } from '../../src/engine/core/math';
import { BVH } from '../../src/engine/physics/bvh';
import { collideObbObb, Manifold, obbOverlap } from '../../src/engine/physics/collision';
import { ContactSolver, STATIC_BODY } from '../../src/engine/physics/contactSolver';
import { SpatialHash3D } from '../../src/engine/physics/spatialHash';
import { SOLID, StaticWorld } from '../../src/engine/physics/staticWorld';
import { bytesPerCall } from '../helpers/alloc';
import { boxesIntersectByClipping } from '../helpers/oracles';

const v = (x: number, y: number, z: number): Vec3 => new Vec3(x, y, z);

describe('Tunnelling', () => {
  it('no sphere ever crosses a 5 mm roof, at 50 m/s and far beyond', () => {
    const rng = new Rng(1);
    const world = new StaticWorld();
    // A closed 20 m room made of 5 mm sheets, rotated so nothing is axis aligned.
    const yaw = 0.37;
    const c = Math.cos(yaw);
    const s = Math.sin(yaw);
    const T = 0.0025;
    world.addBox(0, 10, 0, 10, T, 10, yaw, SOLID, 0);
    world.addBox(0, -10, 0, 10, T, 10, yaw, SOLID, 0);
    for (const side of [-1, 1]) {
      world.addBox(side * 10 * c, 0, -side * 10 * s, T, 10, 10, yaw, SOLID, 0);
      world.addBox(side * 10 * s, 0, side * 10 * c, 10, 10, T, yaw, SOLID, 0);
    }
    const p = v(0, 0, 0);
    const vel = v(0, 0, 0);
    const d = v(0, 0, 0);
    for (const speed of [50, 300, 3000]) {
      for (let shot = 0; shot < 300; shot++) {
        const r = rng.range(0.02, 0.5);
        p.set(rng.range(-5, 5), rng.range(-5, 5), rng.range(-5, 5));
        vel.set(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)).normalize().scale(speed);
        for (let tick = 0; tick < 40; tick++) {
          let left = 1 / 60;
          for (let bounce = 0; bounce < 8 && left > 0; bounce++) {
            d.copy(vel).scale(left);
            if (!world.sweepSphere(p, d, r, SOLID)) {
              p.add(d);
              break;
            }
            p.addScaled(d, world.hit.t);
            left *= 1 - world.hit.t;
            vel.addScaled(world.hit.normal, -2 * vel.dot(world.hit.normal));
          }
          const lx = p.x * c - p.z * s;
          const lz = p.x * s + p.z * c;
          expect(Math.max(Math.abs(lx), Math.abs(p.y), Math.abs(lz))).toBeLessThan(10 - T - r + 1e-5);
        }
      }
    }
  });
});

describe('Hostile geometry', () => {
  it('SAT stays correct and finite when edges are almost parallel', () => {
    const rng = new Rng(2);
    const a = new OBB();
    const b = new OBB();
    const m = new Manifold();
    for (let i = 0; i < 40_000; i++) {
      const base = new Quat(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)).normalize();
      const eps = 10 ** rng.range(-12, -2);
      const nudge = new Quat().setAxisAngle(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1), eps);
      const h = v(rng.range(0.2, 2), rng.range(0.2, 2), rng.range(0.2, 2));
      a.set(v(0, 0, 0), h, base);
      b.set(v(rng.range(-3, 3), rng.range(-3, 3), rng.range(-3, 3)), v(rng.range(0.2, 2), rng.range(0.2, 2), rng.range(0.2, 2)), nudge.multiplyQuats(base, nudge));
      const hit = collideObbObb(a, b, m);
      if (hit !== boxesIntersectByClipping(a, b)) {
        b.half.addScaled(v(1, 1, 1), 1e-8);
        const grown = obbOverlap(a, b);
        b.half.addScaled(v(1, 1, 1), -2e-8);
        expect(grown).not.toBe(obbOverlap(a, b));
      }
      if (hit) {
        expect(m.normal.isFinite()).toBe(true);
        expect(m.count).toBeGreaterThan(0);
        for (let k = 0; k < m.count * 3; k++) expect(Number.isFinite(m.points[k])).toBe(true);
      }
    }
  });

  it('thousands of identical boxes neither overflow the stack nor lose items', () => {
    const bvh = new BVH();
    const box = new AABB().set(0, 0, 0, 1, 1, 1);
    const n = 4000;
    for (let i = 0; i < n; i++) bvh.insert(i, box);
    expect(bvh.validate()).toBeNull();
    const out = new IntList();
    bvh.queryAABB(new AABB().set(0.5, 0.5, 0.5, 0.6, 0.6, 0.6), out);
    expect(out.length).toBe(n);
    const probe = new RayProbe();
    probe.limit = 100;
    expect(bvh.raycast(v(-5, 0.5, 0.5), v(1, 0, 0), probe, (_, p) => ((p.t = 5), true))).toBe(0);
    for (let i = 0; i < n; i += 2) bvh.remove(i);
    expect(bvh.validate()).toBeNull();
    expect(bvh.itemCount).toBe(n / 2);
    const built = new BVH();
    built.build(Array.from({ length: 20_000 }, (_, i) => i), new AABB(), (_, o) => void o.copy(box));
    expect(built.validate()).toBeNull();
  });

  it('queries with NaN or infinite input end and report nothing', () => {
    const world = new StaticWorld();
    for (let i = 0; i < 50; i++) world.addBox(i * 3, 1, 0, 1, 1, 1, 0, SOLID, i);
    for (const bad of [NaN, Infinity, -Infinity]) {
      expect(world.raycast(v(bad, 1, 0), v(1, 0, 0), 10, SOLID)).toBe(false);
      expect(world.raycast(v(0, 10, 0), v(0, bad, 0), 10, SOLID)).toBe(false);
      expect(world.sweepSphere(v(0, bad, 0), v(1, 0, 0), 1, SOLID)).toBe(false);
      expect(world.corridorBlocked(v(0, bad, 0), v(1, 0, 0), 1, SOLID)).toBe(false);
      expect(world.queryRegion(new AABB().set(bad, 0, 0, bad, 1, 1), SOLID, new IntList()).length).toBe(0);
    }
    expect(world.raycast(v(0, 10, 0), v(0, 0, 0), 10, SOLID)).toBe(false);
    expect(world.sweepSphere(v(0, 10, 0), v(0, 0, 0), 1, SOLID)).toBe(false);
  });
});

describe('Hot paths do not allocate', () => {
  const rng = new Rng(3);
  const world = new StaticWorld();
  world.bulkLoad(() => {
    for (let i = 0; i < 2000; i++) world.addBox(rng.range(-500, 500), 20, rng.range(-500, 500), rng.range(4, 12), 20, rng.range(4, 12), rng.range(0, 3), SOLID, i);
  });
  const out = new IntList(4096);
  // Inputs are drawn beforehand: the generator returns doubles, which V8 boxes, and that is not what is measured here.
  const from = Array.from({ length: 256 }, () => v(rng.range(-500, 500), 30, rng.range(-500, 500)));
  const dir = Array.from({ length: 256 }, () => v(rng.range(-1, 1), rng.range(-0.2, 0.2), rng.range(-1, 1)).normalize());
  const region = from.map((p) => new AABB().set(p.x - 20, 0, p.z - 20, p.x + 20, 60, p.z + 20));
  const to = v(0, 0, 0);

  it('raycast, sweep, corridor and region queries', () => {
    let k = 0;
    expect(bytesPerCall(() => {
      k = (k + 1) & 255;
      world.raycast(from[k], dir[k], 200, SOLID);
      world.sweepSphere(from[k], dir[k], 0.5, SOLID);
      world.corridorBlocked(from[k], to.copy(from[k]).add(dir[k]), 1, SOLID);
      world.queryRegion(region[k], SOLID, out.clear());
    })).toBeLessThan(80);
  });

  it('SAT manifolds and the contact solver', () => {
    const solver = new ContactSolver();
    const m = new Manifold();
    const floor = new OBB().set(v(0, -1, 0), v(50, 1, 50), new Quat());
    const boxes = [0, 1, 2].map((i) => new OBB().set(v(0, 0.49 + i * 0.99, 0), v(0.5, 0.5, 0.5), new Quat().setYaw(i * 0.3)));
    const q = new Quat();
    const vel = v(0.2, -1, 0);
    const w = v(0.1, 0, 0);
    const invI = v(1, 1, 1);
    expect(bytesPerCall(() => {
      solver.begin();
      for (let i = 0; i < 3; i++) solver.addBody(1, invI, q, vel, w);
      if (collideObbObb(boxes[0], floor, m)) solver.addManifold(1, boxes[0].center, STATIC_BODY, floor.center, m, 0.5, 0.1);
      for (let i = 0; i < 2; i++) if (collideObbObb(boxes[i], boxes[i + 1], m)) solver.addManifold(i + 1, boxes[i].center, i + 2, boxes[i + 1].center, m, 0.5, 0.1);
      solver.solve();
      solver.velocity(2, to);
    })).toBeLessThan(80);
  });

  it('spatial hash rebuild, noise and ECS iteration', () => {
    const grid = new SpatialHash3D(10);
    const noise = new Simplex3(4);
    const ecs = new World(256);
    const store = ecs.defineStore('s', { x: 'f64' });
    for (let i = 0; i < 200; i++) ecs.add(store, ecs.create());
    const query = ecs.query(store);
    const grad = v(0, 0, 0);
    const p = v(0, 0, 0);
    expect(bytesPerCall(() => {
      query.refresh();
      grid.begin(query.count);
      for (let k = 0; k < query.count; k++) {
        const i = query.indices[k];
        p.x = store.x[i];
        p.y = i;
        p.z = k;
        store.x[i] += noise.sample(p, grad).value;
        grid.add(p, 1);
      }
      grid.end();
      grid.query(to, 20, out.clear());
    }, 600, 60)).toBeLessThan(64);
  });
});
