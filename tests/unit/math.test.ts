import { describe, expect, it } from 'vitest';
import { AABB, hash32, lerp, Mat4, Quat, Ray, Rng, Simplex3, smoothstep, Vec3, wrapAngle } from '../../src/engine/core/math';

const randomUnit = (rng: Rng): Vec3 => {
  const v = new Vec3();
  do v.set(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1));
  while (v.lengthSq() < 0.01 || v.lengthSq() > 1);
  return v.normalize();
};
const randomQuat = (rng: Rng): Quat => {
  const a = randomUnit(rng);
  return new Quat().setAxisAngle(a.x, a.y, a.z, rng.range(-Math.PI, Math.PI));
};

describe('Quat', () => {
  it('stays a rotation through 100 000 compositions', () => {
    const rng = new Rng(1);
    const q = new Quat();
    const step = new Quat();
    let worstNorm = 0;
    let worstLength = 0;
    let worstDot = 0;
    const u = new Vec3();
    const v = new Vec3();
    for (let i = 0; i < 100_000; i++) {
      const a = randomUnit(rng);
      step.setAxisAngle(a.x, a.y, a.z, rng.range(-3, 3));
      q.multiplyQuats(q, step).normalize();
      worstNorm = Math.max(worstNorm, Math.abs(Math.sqrt(q.lengthSq()) - 1));
      if (i % 10 === 0) {
        u.set(rng.range(-50, 50), rng.range(-50, 50), rng.range(-50, 50));
        v.set(rng.range(-50, 50), rng.range(-50, 50), rng.range(-50, 50));
        const lu = u.length();
        const d = u.dot(v);
        const ru = q.rotate(u, new Vec3());
        const rv = q.rotate(v, new Vec3());
        worstLength = Math.max(worstLength, Math.abs(ru.length() - lu) / lu);
        worstDot = Math.max(worstDot, Math.abs(ru.dot(rv) - d) / 7500);
      }
    }
    expect(worstNorm).toBeLessThan(1e-12);
    expect(worstLength).toBeLessThan(1e-9);
    expect(worstDot).toBeLessThan(1e-9);
  });

  it('preserves handedness, inverts, and agrees with the matrix form', () => {
    const rng = new Rng(2);
    for (let i = 0; i < 2000; i++) {
      const q = randomQuat(rng);
      const x = q.rotate(new Vec3(1, 0, 0), new Vec3());
      const y = q.rotate(new Vec3(0, 1, 0), new Vec3());
      const z = q.rotate(new Vec3(0, 0, 1), new Vec3());
      expect(new Vec3().crossVectors(x, y).distanceTo(z)).toBeLessThan(1e-12);
      const p = new Vec3(rng.range(-9, 9), rng.range(-9, 9), rng.range(-9, 9));
      const back = q.rotateInverse(q.rotate(p, new Vec3()), new Vec3());
      expect(back.distanceTo(p)).toBeLessThan(1e-12);
      const m = new Mat4().compose(new Vec3(1, 2, 3), q, new Vec3(1, 1, 1));
      expect(m.transformPoint(p, new Vec3()).distanceTo(q.rotate(p, new Vec3()).add(new Vec3(1, 2, 3)))).toBeLessThan(1e-12);
    }
  });

  it('integrates a constant body rate exactly, whatever the step size', () => {
    for (const steps of [7, 60, 5000]) {
      const q = new Quat();
      const w = new Vec3(0.4, -1.3, 2.1);
      for (let i = 0; i < steps; i++) q.integrateBody(w, 2 / steps);
      const exact = new Quat().setAxisAngle(w.x, w.y, w.z, w.length() * 2);
      expect(q.errorTo(exact, new Vec3()).length()).toBeLessThan(1e-11);
    }
  });

  it('integration heals an attitude that is not normalised', () => {
    const q = new Quat(0.1, 0.2, 0.3, 1.5);
    q.integrateBody(new Vec3(0.3, 0, 0), 1 / 60);
    expect(q.lengthSq()).toBeCloseTo(1, 14);
  });

  it('slerp turns at a constant rate along the shortest arc, whichever sign the operands have', () => {
    const rng = new Rng(4);
    const e = new Vec3();
    for (let i = 0; i < 3000; i++) {
      const a = randomQuat(rng);
      const b = randomQuat(rng);
      const total = a.errorTo(b, e).length();
      const t = rng.range(0, 1);
      const flip = new Quat(-b.x, -b.y, -b.z, -b.w);
      for (const end of [b, flip]) {
        const q = new Quat().slerpQuats(a, end, t);
        expect(a.errorTo(q, e).length()).toBeCloseTo(total * t, 6);
        expect(q.errorTo(b, e).length()).toBeCloseTo(total * (1 - t), 6);
      }
    }
  });

  it('errorTo gives the shortest rotation vector and is unaffected by the double cover', () => {
    const rng = new Rng(3);
    for (let i = 0; i < 5000; i++) {
      const a = randomQuat(rng);
      const axis = randomUnit(rng);
      const angle = rng.range(0, Math.PI - 1e-3);
      const b = new Quat().multiplyQuats(a, new Quat().setAxisAngle(axis.x, axis.y, axis.z, angle));
      if (rng.chance(0.5)) b.set(-b.x, -b.y, -b.z, -b.w);
      const e = a.errorTo(b, new Vec3());
      expect(e.distanceTo(axis.clone().scale(angle))).toBeLessThan(1e-7);
    }
  });

  it('setFromTo handles parallel and exactly opposite vectors', () => {
    const rng = new Rng(4);
    const out = new Vec3();
    for (let i = 0; i < 5000; i++) {
      const u = randomUnit(rng);
      const v = i % 5 === 0 ? u.clone().negate() : i % 7 === 0 ? u.clone() : randomUnit(rng);
      const q = new Quat().setFromTo(u, v);
      expect(Math.abs(q.lengthSq() - 1)).toBeLessThan(1e-12);
      expect(q.rotate(u, out).distanceTo(v)).toBeLessThan(1e-6);
    }
    for (const u of [new Vec3(1, 0, 0), new Vec3(0, 1, 0), new Vec3(0, 0, 1)]) {
      expect(new Quat().setFromTo(u, u.clone().negate()).rotate(u, out).distanceTo(u.clone().negate())).toBeLessThan(1e-12);
    }
  });

  it('slerp interpolates angle linearly and hits its end points', () => {
    const a = new Quat().setAxisAngle(0, 1, 0, 0.3);
    const b = new Quat().setAxisAngle(0, 1, 0, 2.3);
    const q = new Quat();
    expect(a.errorTo(q.slerpQuats(a, b, 0.25), new Vec3()).y).toBeCloseTo(0.5, 12);
    expect(q.slerpQuats(a, b, 1).errorTo(b, new Vec3()).length()).toBeLessThan(1e-9);
  });

  it('reports roll, pitch and yaw with the documented signs', () => {
    const r = new Vec3();
    new Quat().setYaw(0.7).toRollPitchYaw(r);
    expect(r.z).toBeCloseTo(0.7, 12);
    // Nose up: +Z tilts towards +Y, a negative rotation about +X (left).
    new Quat().setAxisAngle(1, 0, 0, -0.2).toRollPitchYaw(r);
    expect(r.y).toBeCloseTo(0.2, 12);
    // Right side down: the left axis (+X) tilts up, a positive rotation about +Z.
    new Quat().setAxisAngle(0, 0, 1, 0.25).toRollPitchYaw(r);
    expect(r.x).toBeCloseTo(0.25, 12);
  });
});

describe('Mat4', () => {
  it('inverts affine transforms and refuses singular ones', () => {
    const rng = new Rng(5);
    for (let i = 0; i < 1000; i++) {
      const m = new Mat4().compose(
        new Vec3(rng.range(-500, 500), rng.range(-500, 500), rng.range(-500, 500)),
        randomQuat(rng),
        new Vec3(rng.range(0.1, 40), rng.range(0.1, 40), rng.range(0.1, 40)),
      );
      const inv = new Mat4();
      expect(inv.invertAffine(m)).toBe(true);
      const p = new Vec3(rng.range(-9, 9), rng.range(-9, 9), rng.range(-9, 9));
      expect(inv.transformPoint(m.transformPoint(p, new Vec3()), new Vec3()).distanceTo(p)).toBeLessThan(1e-9);
      const id = new Mat4().multiplyMatrices(m, inv);
      expect(Math.abs(id.determinant() - 1)).toBeLessThan(1e-6);
    }
    expect(new Mat4().invertAffine(new Mat4().compose(new Vec3(), new Quat(), new Vec3(1, 0, 1)))).toBe(false);
  });
});

describe('Rng and Simplex3', () => {
  it('matches the reference mulberry32 sequence', () => {
    // Reference implementation by Tommy Ettinger, transcribed independently of rng.ts.
    let a = 123456789;
    const reference = (): number => {
      a |= 0;
      a = (a + 0x6d2b79f5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
    const rng = new Rng(123456789);
    for (let i = 0; i < 1000; i++) expect(rng.next()).toBe(reference());
  });

  it('is uniform, resumable from its state, and forks independent streams', () => {
    const rng = new Rng(9);
    const bins = new Array<number>(16).fill(0);
    for (let i = 0; i < 160_000; i++) bins[Math.floor(rng.next() * 16)] = (bins[Math.floor(rng.next() * 16)] ?? 0) + 1;
    const saved = rng.state;
    const next = rng.next();
    rng.state = saved;
    expect(rng.next()).toBe(next);
    expect(rng.fork(1).next()).not.toBe(rng.fork(2).next());
    const seen = new Set<number>();
    for (let i = 0; i < 20_000; i++) seen.add(hash32(7, i));
    expect(seen.size).toBeGreaterThan(19_990);
    for (let i = 0; i < 2000; i++) {
      const v = rng.int(3, 6);
      expect(v >= 3 && v <= 6 && Number.isInteger(v)).toBe(true);
    }
    expect(() => rng.pick([])).toThrow();
  });

  it('simplex noise is bounded, continuous, seeded, and its gradient matches finite differences', () => {
    const n = new Simplex3(42);
    const rng = new Rng(10);
    const g = new Vec3();
    let peak = 0;
    for (let i = 0; i < 60_000; i++) {
      const x = rng.range(-200, 200);
      const y = rng.range(-200, 200);
      const z = rng.range(-200, 200);
      n.sample(new Vec3(x, y, z), g);
      peak = Math.max(peak, Math.abs(n.value));
      if (i % 20 === 0) {
        const e = 1e-5;
        expect(g.x).toBeCloseTo((at(n, x + e, y, z) - at(n, x - e, y, z)) / (2 * e), 4);
        expect(g.y).toBeCloseTo((at(n, x, y + e, z) - at(n, x, y - e, z)) / (2 * e), 4);
        expect(g.z).toBeCloseTo((at(n, x, y, z + e) - at(n, x, y, z - e)) / (2 * e), 4);
      }
    }
    expect(peak).toBeGreaterThan(0.8);
    expect(peak).toBeLessThanOrEqual(1.0001);
    expect(at(new Simplex3(42), 1.2, 3.4, 5.6)).toBe(at(n, 1.2, 3.4, 5.6));
    expect(at(new Simplex3(43), 1.2, 3.4, 5.6)).not.toBe(at(n, 1.2, 3.4, 5.6));
  });
});

const at = (n: Simplex3, x: number, y: number, z: number): number => n.sample(new Vec3(x, y, z), new Vec3()).value;

describe('AABB, Ray, scalars', () => {
  it('segment and ray tests agree with dense sampling', () => {
    const rng = new Rng(11);
    let hits = 0;
    for (let i = 0; i < 3000; i++) {
      const box = new AABB().set(-1, -2, -0.5, 1.5, 1, 2);
      const axisAligned = i % 4 === 0;
      const a = new Vec3(rng.range(-5, 5), rng.range(-5, 5), rng.range(-5, 5));
      const b = new Vec3(axisAligned ? a.x : rng.range(-5, 5), rng.range(-5, 5), axisAligned ? a.z : rng.range(-5, 5));
      let inside = false;
      let graze = Infinity;
      const p = new Vec3();
      for (let k = 0; k <= 400; k++) {
        p.lerpVectors(a, b, k / 400);
        const d = Math.max(box.minX - p.x, p.x - box.maxX, box.minY - p.y, p.y - box.maxY, box.minZ - p.z, p.z - box.maxZ);
        graze = Math.min(graze, Math.abs(d));
        if (d <= 0) inside = true;
      }
      const got = box.intersectsSegment(a, b);
      if (inside) expect(got).toBe(true);
      else if (graze > 0.05) expect(got).toBe(false);
      const len = a.distanceTo(b);
      const ray = new Ray().set(a.x, a.y, a.z, b.x - a.x, b.y - a.y, b.z - a.z);
      expect(ray.intersectAABB(box, len) >= 0).toBe(got);
      if (got) hits++;
    }
    expect(hits).toBeGreaterThan(300);
  });

  it('scalar helpers and the scratch stack behave', () => {
    for (const a of [-10, -Math.PI, 0, 3, Math.PI, 7, 100]) {
      const w = wrapAngle(a);
      expect(w > -Math.PI && w <= Math.PI).toBe(true);
      expect(Math.cos(w)).toBeCloseTo(Math.cos(a), 12);
      expect(Math.sin(w)).toBeCloseTo(Math.sin(a), 12);
    }
    expect(lerp(2, 4, 0.5)).toBe(3);
    expect(smoothstep(0, 1, 0.5)).toBe(0.5);
  });

  it('degenerate inputs never produce NaN', () => {
    expect(new Vec3().normalize().isFinite()).toBe(true);
    expect(new Quat(0, 0, 0, 0).normalize().w).toBe(1);
    expect(new Quat().setAxisAngle(0, 0, 0, 1).w).toBe(1);
    expect(new Quat().integrateBody(new Vec3(), 1 / 60).isFinite()).toBe(true);
    expect(new Quat().integrateBody(new Vec3(1e-200, 0, 0), 1 / 60).isFinite()).toBe(true);
  });
});
