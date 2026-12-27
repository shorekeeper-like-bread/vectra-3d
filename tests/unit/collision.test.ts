import { describe, expect, it } from 'vitest';
import { AABB, OBB, Quat, RayProbe, Rng, Vec3 } from '../../src/engine/core/math';
import {
  closestSegmentBox, collideAabbAabb, collideCapsuleBox, collideObbObb, collideSphereBox, Manifold, obbOverlap, pointBoxDistance, sweepSphereBox,
} from '../../src/engine/physics/collision';
import { boxesIntersectByClipping } from '../helpers/oracles';

const v = (x: number, y: number, z: number): Vec3 => new Vec3(x, y, z);
const randomVec = (rng: Rng, s: number): Vec3 => v(rng.range(-s, s), rng.range(-s, s), rng.range(-s, s));
const randomQuat = (rng: Rng): Quat => new Quat(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)).normalize();
const outside = (p: Vec3, h: Vec3): number =>
  Math.hypot(Math.max(Math.abs(p.x) - h.x, 0), Math.max(Math.abs(p.y) - h.y, 0), Math.max(Math.abs(p.z) - h.z, 0));

describe('SAT OBB–OBB', () => {
  it('agrees with an independent polygon-clipping oracle on 60 000 pairs', () => {
    const rng = new Rng(1);
    const a = new OBB();
    const b = new OBB();
    let hits = 0;
    let misses = 0;
    let undecided = 0;
    for (let i = 0; i < 60_000; i++) {
      const thin = i % 5 === 0;
      const snapped = i % 7 === 0;
      a.set(v(0, 0, 0), v(rng.range(0.1, 3), thin ? 0.01 : rng.range(0.1, 3), rng.range(0.1, 3)), randomQuat(rng));
      const q = snapped ? new Quat().setAxisAngle(a.ay.x, a.ay.y, a.ay.z, rng.range(0, 3)) : randomQuat(rng);
      b.set(randomVec(rng, 3.2), v(rng.range(0.1, 3), rng.range(0.1, 3), rng.range(0.1, 3)), q);
      const sat = obbOverlap(a, b);
      const oracle = boxesIntersectByClipping(a, b);
      if (sat !== oracle) {
        // Only a contact within rounding distance of "just touching" may be judged differently.
        b.half.x += 1e-9; b.half.y += 1e-9; b.half.z += 1e-9;
        const grown = obbOverlap(a, b);
        b.half.x -= 2e-9; b.half.y -= 2e-9; b.half.z -= 2e-9;
        expect(grown).not.toBe(obbOverlap(a, b));
        undecided++;
      } else if (sat) hits++;
      else misses++;
    }
    expect(hits).toBeGreaterThan(10_000);
    expect(misses).toBeGreaterThan(5000);
    expect(undecided).toBeLessThan(3);
  });

  it('produces contacts that separate the boxes along the normal', () => {
    const rng = new Rng(2);
    const a = new OBB();
    const b = new OBB();
    const m = new Manifold();
    let contacts = 0;
    for (let i = 0; i < 30_000; i++) {
      const qa = randomQuat(rng);
      a.set(randomVec(rng, 2.5), v(rng.range(0.2, 2), rng.range(0.2, 2), rng.range(0.2, 2)), qa);
      b.set(v(0, 0, 0), v(rng.range(0.2, 2), rng.range(0.2, 2), rng.range(0.2, 2)), i % 3 === 0 ? qa : randomQuat(rng));
      const hit = collideObbObb(a, b, m);
      expect(hit).toBe(obbOverlap(a, b));
      if (!hit) continue;
      contacts++;
      expect(Math.abs(m.normal.length() - 1)).toBeLessThan(1e-9);
      expect(m.count).toBeGreaterThan(0);
      const depth = m.maxDepth();
      // Pushing A out by the reported depth (up to the 5 % face preference) must separate the boxes.
      a.center.addScaled(m.normal, depth * 1.12 + 1e-6);
      expect(obbOverlap(a, b)).toBe(false);
      a.center.addScaled(m.normal, -(depth * 1.12 + 1e-6));
      for (let k = 0; k < m.count; k++) {
        const p = v(m.points[k * 3], m.points[k * 3 + 1], m.points[k * 3 + 2]);
        const slack = depth + 1e-6;
        expect(outside(a.toLocal(p, v(0, 0, 0)), a.half)).toBeLessThan(slack);
        expect(outside(b.toLocal(p, v(0, 0, 0)), b.half)).toBeLessThan(slack);
        expect(m.depths[k]).toBeGreaterThanOrEqual(0);
      }
    }
    expect(contacts).toBeGreaterThan(8000);
  });

  it('gives a four-point manifold for a box resting on a box', () => {
    const m = new Manifold();
    const a = new OBB().set(v(0.2, 1.49, 0), v(0.5, 0.5, 0.5), new Quat().setYaw(0.3));
    const b = new OBB().set(v(0, 0, 0), v(5, 1, 5), new Quat());
    expect(collideObbObb(a, b, m)).toBe(true);
    expect(m.count).toBe(4);
    expect(m.normal.y).toBeCloseTo(1, 12);
    for (let i = 0; i < 4; i++) expect(m.depths[i]).toBeCloseTo(0.01, 12);
  });
});

describe('Sphere, capsule and swept sphere against a box', () => {
  it('sphere contact depth and normal match the geometric distance', () => {
    const rng = new Rng(3);
    const m = new Manifold();
    const n = v(0, 0, 0);
    for (let i = 0; i < 20_000; i++) {
      const h = v(rng.range(0.1, 2), rng.range(0.1, 2), rng.range(0.1, 2));
      const c = randomVec(rng, 4);
      const r = rng.range(0.05, 1.5);
      const d = outside(c, h);
      const signed = pointBoxDistance(c, h, n);
      if (d > 0) expect(signed).toBeCloseTo(d, 12);
      else expect(signed).toBeLessThanOrEqual(0);
      expect(collideSphereBox(c, r, h, m)).toBe(signed <= r);
      if (signed <= r) {
        const moved = c.clone().addScaled(m.normal, m.depths[0] + 1e-9);
        expect(outside(moved, h)).toBeGreaterThanOrEqual(r - 1e-9);
      }
    }
  });

  it('capsule axis: the closest parameter is never beaten by dense sampling', () => {
    const rng = new Rng(4);
    const m = new Manifold();
    for (let i = 0; i < 4000; i++) {
      const h = v(rng.range(0.1, 2), rng.range(0.1, 2), rng.range(0.1, 2));
      const a = randomVec(rng, 4);
      const b = i % 6 === 0 ? a.clone().add(v(rng.range(-3, 3), 0, 0)) : i % 11 === 0 ? a.clone() : randomVec(rng, 4);
      const p = v(0, 0, 0);
      closestSegmentBox(a, b, h, p);
      expect(p.distanceTo(a) + p.distanceTo(b)).toBeCloseTo(a.distanceTo(b), 9); // the point lies on the segment
      const d = outside(p, h);
      let best = Infinity;
      for (let k = 0; k <= 500; k++) best = Math.min(best, outside(p.lerpVectors(a, b, k / 500), h));
      expect(d).toBeLessThanOrEqual(best + 1e-9);
      const r = rng.range(0.05, 1);
      expect(collideCapsuleBox(a, b, r, h, m)).toBe(d <= r);
    }
  });

  it('swept sphere finds the first contact, with no false hit and no false miss', () => {
    const rng = new Rng(5);
    const n = v(0, 0, 0);
    const probe = new RayProbe();
    let hits = 0;
    let misses = 0;
    const p = v(0, 0, 0);
    for (let i = 0; i < 12_000; i++) {
      const h = v(rng.range(0.005, 2), rng.range(0.005, 2), rng.range(0.005, 2));
      const start = randomVec(rng, 6);
      const d = i % 4 === 0 ? randomVec(rng, 2).sub(start).scale(2) : randomVec(rng, 10);
      const r = rng.range(0.05, 1);
      if (outside(start, h) <= r) continue;
      probe.limit = 1;
      probe.radius = r;
      const hit = sweepSphereBox(start, d, h, probe, n);
      const t = probe.t;
      const steps = 800;
      let first = -1;
      let min = Infinity;
      for (let k = 0; k <= steps && first < 0; k++) {
        const f = outside(p.copy(start).addScaled(d, k / steps), h) - r;
        min = Math.min(min, f);
        if (f <= 0) first = k / steps;
      }
      if (hit) {
        hits++;
        expect(Math.abs(outside(p.copy(start).addScaled(d, t), h) - r)).toBeLessThan(1e-6);
        if (first >= 0) expect(t).toBeLessThanOrEqual(first + 1e-9);
        for (let k = 1; k < 20; k++) expect(outside(p.copy(start).addScaled(d, (t * k) / 20), h) - r).toBeGreaterThan(-1e-6);
        expect(n.dot(d)).toBeLessThan(0);
      } else {
        misses++;
        expect(first).toBe(-1);
        expect(min).toBeGreaterThan(-1e-9);
      }
    }
    expect(hits).toBeGreaterThan(1500);
    expect(misses).toBeGreaterThan(1500);
  });
});

describe('AABB–AABB', () => {
  it('reports the least translation that separates the boxes', () => {
    const rng = new Rng(6);
    const m = new Manifold();
    for (let i = 0; i < 20_000; i++) {
      const a = new AABB().setCenterHalf(randomVec(rng, 2), v(rng.range(0.1, 2), rng.range(0.1, 2), rng.range(0.1, 2)));
      const b = new AABB().setCenterHalf(randomVec(rng, 2), v(rng.range(0.1, 2), rng.range(0.1, 2), rng.range(0.1, 2)));
      const hit = collideAabbAabb(a, b, m);
      expect(hit).toBe(a.intersects(b));
      if (!hit) continue;
      const s = m.depths[0] + 1e-9;
      const moved = new AABB().set(
        a.minX + m.normal.x * s, a.minY + m.normal.y * s, a.minZ + m.normal.z * s,
        a.maxX + m.normal.x * s, a.maxY + m.normal.y * s, a.maxZ + m.normal.z * s,
      );
      expect(moved.intersects(b)).toBe(false);
    }
  });
});
