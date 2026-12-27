import { describe, expect, it } from 'vitest';
import { OBB, Quat, Rng, Vec3 } from '../../src/engine/core/math';
import { collideObbObb, Manifold } from '../../src/engine/physics/collision';
import { ContactSolver, integrateGyroscopic, STATIC_BODY } from '../../src/engine/physics/contactSolver';

const v = (x: number, y: number, z: number): Vec3 => new Vec3(x, y, z);
/** The engine solves contacts once per physics sub-step. */
const H = 1 / 240;
const G = 9.80665;

/** Minimal rigid box used to exercise the solver without the rest of the engine. */
class Box {
  readonly q = new Quat();
  readonly vel = v(0, 0, 0);
  readonly w = v(0, 0, 0); // body frame
  readonly invI: Vec3;
  readonly obb = new OBB();
  constructor(readonly pos: Vec3, readonly half: Vec3, readonly mass: number) {
    const k = mass / 3;
    this.invI = v(1 / (k * (half.y ** 2 + half.z ** 2)), 1 / (k * (half.x ** 2 + half.z ** 2)), 1 / (k * (half.x ** 2 + half.y ** 2)));
  }
  shape(): OBB {
    return this.obb.set(this.pos, this.half, this.q);
  }
  energy(): number {
    const wi = v(this.w.x ** 2 / this.invI.x, this.w.y ** 2 / this.invI.y, this.w.z ** 2 / this.invI.z);
    return 0.5 * this.mass * this.vel.lengthSq() + 0.5 * (wi.x + wi.y + wi.z);
  }
}

const solver = new ContactSolver();
const m = new Manifold();
const tmp = v(0, 0, 0);

function step(boxes: Box[], floor: OBB, mu: number, e: number, gravity: Vec3): void {
  solver.begin();
  for (const b of boxes) {
    b.vel.addScaled(gravity, H);
    solver.addBody(1 / b.mass, b.invI, b.q, b.vel, b.w);
  }
  // Body ids start at 1; 0 is the static world.
  boxes.forEach((b, i) => {
    if (collideObbObb(b.shape(), floor, m)) solver.addManifold(i + 1, b.pos, STATIC_BODY, floor.center, m, mu, e);
    for (let j = i + 1; j < boxes.length; j++) {
      const c = boxes[j];
      if (collideObbObb(b.obb, c.shape(), m)) solver.addManifold(i + 1, b.pos, j + 1, c.pos, m, mu, e);
    }
  });
  solver.solve();
  boxes.forEach((b, i) => {
    solver.velocity(i + 1, b.vel);
    solver.angularVelocity(i + 1, tmp);
    b.q.rotateInverse(tmp, b.w);
    b.pos.addScaled(b.vel, H).add(solver.correction(i + 1, tmp));
    b.q.integrateBody(b.w, H);
  });
}

describe('ContactSolver', () => {
  const floor = new OBB().set(v(0, -1, 0), v(50, 1, 50), new Quat());

  it('brings a dropped, tilted box to rest on the floor without sinking or jitter', () => {
    const b = new Box(v(0, 4, 0), v(0.6, 0.3, 0.5), 9);
    b.q.setAxisAngle(0.3, 0.2, 1, 0.7);
    for (let i = 0; i < 6000; i++) step([b], floor, 0.6, 0.1, v(0, -G, 0));
    expect(b.vel.length()).toBeLessThan(0.02);
    expect(b.w.length()).toBeLessThan(0.05);
    const lowest = Math.min(b.half.x, b.half.y, b.half.z);
    expect(b.pos.y).toBeGreaterThan(lowest - 0.012);
    expect(b.pos.y).toBeLessThan(0.65);
  });

  it('holds stacks for 20 s without creeping', () => {
    for (const [n, limit] of [[1, 0.001], [2, 0.005], [5, 0.08]]) {
      const stack = Array.from({ length: n }, (_, i) => new Box(v(0.03 * (i % 2), 0.5 + i * 1.001, 0), v(0.5, 0.5, 0.5), 5));
      for (let i = 0; i < 4800; i++) step(stack, floor, 0.6, 0, v(0, -G, 0));
      stack.forEach((b, i) => {
        expect(Math.abs(b.pos.y - (0.5 + i))).toBeLessThan(0.006 * (i + 1));
        expect(Math.hypot(b.pos.x - 0.03 * (i % 2), b.pos.z)).toBeLessThan(limit);
      });
    }
  });

  it('obeys the Coulomb cone: sticks below the friction angle, slides at g(sin a − mu cos a) above it', () => {
    const slope = 0.45; // tan = 0.483
    const g = v(Math.sin(slope) * G, -Math.cos(slope) * G, 0);
    const stick = new Box(v(0, 0.299, 0), v(1, 0.3, 1), 4);
    for (let i = 0; i < 1200; i++) step([stick], floor, 0.7, 0, g);
    expect(Math.abs(stick.vel.x)).toBeLessThan(0.001);
    expect(Math.abs(stick.pos.x)).toBeLessThan(0.005);
    for (const mu of [0.2, 0.45]) {
      const slide = new Box(v(0, 0.299, 0), v(1, 0.3, 1), 4);
      for (let i = 0; i < 480; i++) step([slide], floor, mu, 0, g);
      expect(slide.vel.x).toBeCloseTo((Math.sin(slope) - mu * Math.cos(slope)) * G * 2, 1);
    }
  });

  it('applies restitution once and conserves momentum between two free bodies', () => {
    const rng = new Rng(8);
    const free = new OBB().set(v(0, -500, 0), v(1, 1, 1), new Quat());
    for (let k = 0; k < 400; k++) {
      const a = new Box(v(0, 0, 0), v(rng.range(0.2, 1), rng.range(0.2, 1), rng.range(0.2, 1)), rng.range(0.5, 30));
      const b = new Box(v(rng.range(0.4, 1.6), rng.range(-0.6, 0.6), rng.range(-0.6, 0.6)), v(rng.range(0.2, 1), rng.range(0.2, 1), rng.range(0.2, 1)), rng.range(0.5, 30));
      a.q.set(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)).normalize();
      a.vel.set(rng.range(0, 12), rng.range(-3, 3), rng.range(-3, 3));
      b.vel.set(rng.range(-12, 0), rng.range(-3, 3), rng.range(-3, 3));
      a.w.set(rng.range(-4, 4), rng.range(-4, 4), rng.range(-4, 4));
      const p0 = a.vel.clone().scale(a.mass).addScaled(b.vel, b.mass);
      const l0 = angularMomentum(a).add(angularMomentum(b));
      const e0 = a.energy() + b.energy();
      const pa = a.pos.clone();
      const pb = b.pos.clone();
      const qa = a.q.clone();
      const qb = b.q.clone();
      step([a, b], free, 0.5, rng.range(0, 1), v(0, 0, 0));
      const p1 = a.vel.clone().scale(a.mass).addScaled(b.vel, b.mass);
      expect(p1.distanceTo(p0)).toBeLessThan(1e-9 * (1 + p0.length()));
      // Impulses act at the configuration before integration, so that is where angular momentum must balance.
      a.pos.copy(pa);
      b.pos.copy(pb);
      a.q.copy(qa);
      b.q.copy(qb);
      const wa = angularMomentumWorld(a, solver.angularVelocity(1, v(0, 0, 0)));
      const wb = angularMomentumWorld(b, solver.angularVelocity(2, v(0, 0, 0)));
      expect(wa.add(wb).distanceTo(l0)).toBeLessThan(1e-9 * (1 + l0.length()));
      expect(a.energy() + b.energy()).toBeLessThanOrEqual(e0 * (1 + 1e-6));
    }
  });

  it('bounces to the expected height', () => {
    const b = new Box(v(0, 3, 0), v(0.3, 0.3, 0.3), 1);
    let peak = 0;
    let bounced = false;
    for (let i = 0; i < 640; i++) {
      step([b], floor, 0, 0.6, v(0, -G, 0));
      if (b.vel.y > 0) bounced = true;
      if (bounced) peak = Math.max(peak, b.pos.y - 0.3);
    }
    // Drop of 2.7 m, restitution 0.6 → 0.36 · 2.7 m = 0.97 m, minus one tick of discretisation.
    expect(peak).toBeGreaterThan(0.92);
    expect(peak).toBeLessThan(1);
  });

  it('position correction resolves deep overlap without adding any velocity', () => {
    const b = new Box(v(0, 0.1, 0), v(0.5, 0.5, 0.5), 2);
    for (let i = 0; i < 240; i++) {
      step([b], floor, 0.5, 0, v(0, 0, 0));
      expect(b.vel.length()).toBeLessThan(1e-9);
    }
    expect(b.pos.y).toBeGreaterThan(0.49);
  });

  it('survives immovable pairs and extreme mass ratios', () => {
    solver.begin();
    const a = solver.addBody(0, v(0, 0, 0), new Quat(), v(5, 0, 0), v(0, 0, 0));
    const b = solver.addBody(0, v(0, 0, 0), new Quat(), v(-5, 0, 0), v(0, 0, 0));
    m.reset();
    m.normal.set(1, 0, 0);
    m.add(0, 0, 0, 0.5);
    solver.addManifold(a, v(1, 0, 0), b, v(-1, 0, 0), m, 0.5, 0.5);
    solver.solve();
    expect(solver.velocity(a, tmp).x).toBe(5);
    expect(solver.correction(b, tmp).length()).toBe(0);
    const heavy = new Box(v(0, 1.2, 0), v(0.5, 0.5, 0.5), 1e6);
    const light = new Box(v(0, 0.3, 0), v(0.3, 0.3, 0.3), 0.01);
    for (let i = 0; i < 300; i++) step([heavy, light], floor, 0.5, 0, v(0, -G, 0));
    expect(heavy.pos.isFinite() && light.pos.isFinite() && light.vel.isFinite()).toBe(true);
  });
});

function angularMomentumWorld(b: Box, w: Vec3): Vec3 {
  const l = b.q.rotateInverse(w, v(0, 0, 0));
  l.set(l.x / b.invI.x, l.y / b.invI.y, l.z / b.invI.z);
  b.q.rotate(l, l);
  return l.add(v(0, 0, 0).crossVectors(b.pos, b.vel).scale(b.mass));
}
function angularMomentum(b: Box): Vec3 {
  return angularMomentumWorld(b, b.q.rotate(b.w, v(0, 0, 0)));
}

describe('integrateGyroscopic', () => {
  it('never gains energy, even for violent asymmetric tumbling', () => {
    const rng = new Rng(9);
    for (let k = 0; k < 500; k++) {
      const I = v(rng.range(0.05, 3), rng.range(0.05, 3), rng.range(0.05, 3));
      const w = v(rng.range(-80, 80), rng.range(-80, 80), rng.range(-80, 80));
      let e = I.x * w.x ** 2 + I.y * w.y ** 2 + I.z * w.z ** 2;
      for (let i = 0; i < 400; i++) {
        integrateGyroscopic(w, I, 1 / 240);
        const next = I.x * w.x ** 2 + I.y * w.y ** 2 + I.z * w.z ** 2;
        expect(next).toBeLessThanOrEqual(e * (1 + 1e-9));
        e = next;
      }
      expect(w.isFinite()).toBe(true);
    }
  });

  it('follows the exact torque-free precession for small steps', () => {
    // Axisymmetric body: the transverse rate rotates at (Iz − Ix)/Ix · wz.
    const w = v(1, 0, 6);
    const steps = 200_000;
    const T = 1;
    for (let i = 0; i < steps; i++) integrateGyroscopic(w, v(2, 2, 3), T / steps);
    const rate = ((3 - 2) / 2) * 6;
    expect(w.x).toBeCloseTo(Math.cos(rate * T), 3);
    expect(Math.abs(w.y)).toBeCloseTo(Math.abs(Math.sin(rate * T)), 3);
    expect(w.z).toBeCloseTo(6, 9);
  });
});
