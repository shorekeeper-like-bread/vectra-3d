import { describe, expect, it } from 'vitest';
import { EventType } from '../../src/engine/core/events';
import { AABB, OBB, Quat, Rng, Vec3 } from '../../src/engine/core/math';
import { approachSpeed, ControlMode, Saturation } from '../../src/engine/physics/droneController';
import { Contact } from '../../src/engine/physics/dronePhysics';
import { DRONE, GRAVITY, HOVER_SPEED } from '../../src/engine/physics/droneSpec';
import { SOLID } from '../../src/engine/physics/staticWorld';
import { WindField } from '../../src/engine/physics/windField';
import { FlightRig } from '../helpers/flight';

function finite(rig: FlightRig, i: number): boolean {
  for (const s of [rig.c.transform, rig.c.body, rig.c.rotor, rig.c.control, rig.c.air]) {
    for (const f of s.fieldNames) if (!Number.isFinite(s.field(f)[i])) return false;
  }
  return true;
}

describe('6-DOF model', () => {
  it('balances gravity exactly at the hover speed', () => {
    expect(4 * DRONE.kf * HOVER_SPEED ** 2).toBeCloseTo(DRONE.mass * GRAVITY, 10);
    const rig = new FlightRig();
    rig.wind.speed = 0;
    const i = rig.spawn(0, 50, 0);
    for (let k = 0; k < 600; k++) rig.step();
    expect(rig.error(i)).toBeLessThan(1e-9);
    expect(rig.c.rotor.w0[i]).toBeCloseTo(HOVER_SPEED, 6);
  });

  it('falls like a body with quadratic drag when the rotors stop', () => {
    const rig = new FlightRig();
    rig.wind.speed = 0;
    const i = rig.spawn(0, 1000, 0, false);
    const { body: b, transform: t } = rig.c;
    // v(t) = v∞ tanh(g t / v∞) for a fall from rest
    const terminal = Math.sqrt((2 * DRONE.mass * GRAVITY) / (1.225 * DRONE.dragArea.y));
    for (let k = 1; k <= 600; k++) {
      rig.step();
      expect(-b.vy[i]).toBeCloseTo(terminal * Math.tanh((GRAVITY * k) / 60 / terminal), 1);
    }
    expect(t.qw[i]).toBe(1);
  });

  it('turns rotor imbalance into the torque the mixer matrix promises', () => {
    // One rotor faster than the rest: 0 front-left rolls the left side up, pitches the nose up and yaws positive.
    const expected = [[-1, 1, 1], [-1, -1, -1], [1, 1, -1], [1, -1, 1]];
    for (let r = 0; r < 4; r++) {
      const rig = new FlightRig();
      rig.wind.speed = 0;
      const i = rig.spawn(0, 50, 0);
      const { rotor, body } = rig.c;
      const eff = [rotor.e0, rotor.e1, rotor.e2, rotor.e3][r];
      eff[i] = 1.02;
      rig.step();
      expect([body.wx[i], body.wy[i], body.wz[i]].map(Math.sign)).toEqual(expected[r]);
    }
  });

  it('conserves momentum between two colliding drones', () => {
    const rig = new FlightRig();
    rig.wind.speed = 0;
    const a = rig.spawn(-3, 400, 0, false);
    const b = rig.spawn(3, 400.05, 0.4, false);
    const { body } = rig.c;
    body.vx[a] = 9;
    body.vx[b] = -7;
    const drag = DRONE.dragArea.x;
    DRONE.dragArea.x = 0;
    for (let k = 0; k < 60; k++) rig.step();
    DRONE.dragArea.x = drag;
    expect(rig.events.totals[EventType.DRONE_DRONE]).toBe(1);
    expect(body.vx[a]).toBeLessThan(2);
    expect(body.vx[b]).toBeGreaterThan(0);
    // Tilted hulls still see some lateral drag, so the total is only conserved to that extent.
    expect(Math.abs(body.vx[a] + body.vx[b] - 2)).toBeLessThan(1.5);
  });
});

describe('Battery', () => {
  it('pays for hovering and for the electronics, and for nothing once the drone sleeps', () => {
    const rig = new FlightRig();
    rig.wind.speed = 0;
    const flying = rig.spawn(0, 50, 0);
    const parked = rig.spawn(20, DRONE.half.y, 0, false);
    for (let k = 0; k < 3600; k++) rig.step();
    const { energy } = rig.c.rotor;
    expect((DRONE.battery - energy[flying]) / 60).toBeCloseTo(DRONE.hoverPower + DRONE.avionicsPower, 0);
    expect(energy[parked]).toBeCloseTo(DRONE.battery, 6);
  });
});

describe('Flight controller', () => {
  it('cancels the gyroscopic torque of its own rotation', () => {
    const rig = new FlightRig();
    const i = rig.spawn(0, 50, 0);
    const { control: c, body: b, rotor: r } = rig.c;
    c.attP[i] = c.rateP[i] = c.rateI[i] = c.rateD[i] = 0;
    c.fy[i] = DRONE.mass * GRAVITY;
    for (const w of [new Vec3(2, 0.8, -1.5), new Vec3(-1, 0.5, 3), new Vec3(0, -1, 2)]) {
      [b.wx[i], b.wy[i], b.wz[i]] = [w.x, w.y, w.z];
      rig.controller.inner(i);
      const [f0, f1, f2, f3] = [r.c0[i], r.c1[i], r.c2[i], r.c3[i]].map((speed) => DRONE.kf * speed * speed);
      const spin = new Vec3(w.x * DRONE.inertia.x, w.y * DRONE.inertia.y, w.z * DRONE.inertia.z);
      const wanted = new Vec3().crossVectors(w, spin);
      expect(DRONE.arm * (-f0 - f1 + f2 + f3)).toBeCloseTo(wanted.x, 9);
      expect(DRONE.kappa * (f0 - f1 + f2 - f3)).toBeCloseTo(wanted.y, 9);
      expect(DRONE.arm * (f0 - f1 - f2 + f3)).toBeCloseTo(wanted.z, 9);
    }
  });

  it('has a braking profile that is continuous and always able to stop', () => {
    let v = approachSpeed(60, 1.1, 3);
    let x = 60;
    let accel = 0;
    for (let k = 0; k < 6000; k++) {
      const next = approachSpeed(x, 1.1, 3);
      accel = Math.max(accel, (v - next) * 60);
      v = next;
      x -= v / 60;
    }
    expect(accel).toBeLessThan(3.05);
    expect(x).toBeGreaterThan(-1e-9);
    expect(approachSpeed(5, 0, 3)).toBe(0);
  });

  it('MANDATORY: hovers and answers way-point steps for 10 000 ticks in turbulence', () => {
    const rig = new FlightRig(11);
    rig.wind.speed = 5;
    rig.wind.turbulence = 0.3;
    const i = rig.spawn(0, 60, 0);
    const { control: c } = rig.c;
    const goals = [[0, 60, 0], [40, 75, 10], [40, 40, -35], [-30, 90, -35], [0, 60, 0]];
    const settle: number[] = [];
    const reached: number[] = [];
    for (let k = 0; k < 10_000; k++) {
      const leg = Math.floor(k / 2000);
      if (k % 2000 === 0) {
        [c.tx[i], c.ty[i], c.tz[i]] = goals[leg];
        settle[leg] = 0;
        reached[leg] = 0;
      }
      rig.step();
      if (k % 50 === 0) expect(finite(rig, i)).toBe(true);
      const e = rig.error(i);
      if (e >= 0.5) settle[leg] = (k % 2000) / 60;
      if (k % 2000 >= 1200) reached[leg] = Math.max(reached[leg], e);
    }
    for (const t of settle) expect(t).toBeLessThan(14);
    for (const e of reached) expect(e).toBeLessThan(0.5);
    expect(rig.events.written).toBe(0);
  });

  it('keeps flying with a weak rotor, a payload it does not know about, and gusts', () => {
    for (const setup of [
      (r: FlightRig, i: number): void => { r.c.rotor.e1[i] = 0.5; },
      (r: FlightRig, i: number): void => { r.c.rotor.e3[i] = 0.7; r.c.body.mass[i] = 11.5; },
      (r: FlightRig, i: number): void => { r.c.air.gx[i] = 14; r.c.air.gz[i] = -6; r.c.air.gustD[i] = 3; },
    ]) {
      const rig = new FlightRig(5);
      rig.wind.speed = 4;
      const i = rig.spawn(0, 60, 0);
      for (let k = 0; k < 300; k++) rig.step();
      setup(rig, i);
      let peak = 0;
      for (let k = 0; k < 900; k++) {
        rig.step();
        peak = Math.max(peak, rig.error(i));
      }
      expect(peak).toBeLessThan(3);
      expect(rig.error(i)).toBeLessThan(0.4);
    }
  });

  it('recovers from being thrown upside down', () => {
    const rig = new FlightRig();
    const i = rig.spawn(0, 120, 0);
    const { transform: t, body: b } = rig.c;
    t.qw[i] = 0;
    t.qz[i] = 1;
    b.wx[i] = 9;
    b.wy[i] = -4;
    b.wz[i] = 6;
    for (let k = 0; k < 1200; k++) rig.step();
    expect(rig.error(i)).toBeLessThan(0.5);
    expect(rig.tilt(i)).toBeLessThan(0.4);
  });

  it('does not wind up its rate loop while it tumbles faster than its rotors can stop at once', () => {
    for (const spin of [20, 30, 50]) {
      const rig = new FlightRig();
      rig.wind.speed = 0;
      const i = rig.spawn(0, 500, 0);
      const { body: b, control: c } = rig.c;
      b.wx[i] = spin;
      b.wz[i] = -spin / 3;
      let integral = 0;
      let saturated = 0;
      for (let k = 0; k < 600; k++) {
        rig.step();
        integral = Math.max(integral, Math.abs(c.iwx[i]), Math.abs(c.iwz[i]));
        if ((c.saturated[i] & Saturation.ROLL_PITCH) !== 0) saturated++;
      }
      expect(saturated).toBeGreaterThan(3);
      expect(integral).toBeLessThan(15);
      expect(rig.tilt(i)).toBeLessThan(0.02);
      expect(rig.error(i)).toBeLessThan(0.1);
    }
  });

  it('does not wind up while a wind it cannot beat holds it back', () => {
    const rig = new FlightRig();
    rig.wind.turbulence = 0;
    rig.wind.speed = 0;
    const i = rig.spawn(0, 60, 0);
    const { control: c, air: a } = rig.c;
    // 45 m/s for ten seconds: far beyond the tilt limit
    a.gx[i] = 45;
    a.gustD[i] = 10;
    let saturated = 0;
    for (let k = 0; k < 600; k++) {
      rig.step();
      if ((c.saturated[i] & Saturation.TILT) !== 0) saturated++;
    }
    expect(saturated).toBeGreaterThan(120);
    expect(Math.hypot(c.ivx[i], c.ivz[i])).toBeLessThan(4);
    // Released, it returns without sailing past the target.
    let overshoot = 0;
    for (let k = 0; k < 1800; k++) {
      rig.step();
      overshoot = Math.max(overshoot, -rig.c.transform.px[i]);
    }
    expect(overshoot).toBeLessThan(2.5);
    expect(rig.error(i)).toBeLessThan(0.05);
  });

  it('does not wind up while its rotors are too weak to carry it', () => {
    const rig = new FlightRig();
    rig.wind.speed = 0;
    const i = rig.spawn(0, 200, 0);
    const { control: c, rotor: r, transform: t } = rig.c;
    const weaken = (e: number): void => void (r.e0[i] = r.e1[i] = r.e2[i] = r.e3[i] = e);
    weaken(0.36);
    let saturated = 0;
    for (let k = 0; k < 360; k++) {
      rig.step();
      if ((c.saturated[i] & Saturation.THRUST) !== 0) saturated++;
    }
    expect(saturated).toBeGreaterThan(200);
    expect(t.py[i]).toBeLessThan(180);
    expect(c.ivy[i]).toBeLessThan(4);
    weaken(1);
    let overshoot = 0;
    for (let k = 0; k < 1200; k++) {
      rig.step();
      overshoot = Math.max(overshoot, t.py[i] - 200);
    }
    expect(overshoot).toBeLessThan(0.3);
    expect(rig.error(i)).toBeLessThan(0.05);
  });
});

describe('Contact with the city', () => {
  it('lands, comes to rest on the pad and falls asleep', () => {
    const rig = new FlightRig();
    rig.wind.speed = 4;
    rig.statics.addBox(0, 20, 0, 8, 20, 8, 0.4, SOLID, 7);
    const i = rig.spawn(1, 42, -1);
    const { control: c, body: b, transform: t } = rig.c;
    const sink = (): void => {
      c.ty[i] = Math.max(39, c.ty[i] - 0.7 / 60);
      rig.step();
    };
    let k = 0;
    while ((b.contact[i] & Contact.GROUNDED) === 0 && k++ < 600) sink();
    expect(b.impact[i]).toBeLessThan(1.2);
    // The first corner touches while the drone still leans into the wind. Rotors stay on until the hull lies flat.
    for (k = 0; k < 15; k++) sink();
    c.mode[i] = ControlMode.OFF;
    for (k = 0; k < 240; k++) rig.step();
    expect(b.asleep[i]).toBe(1);
    expect(t.py[i]).toBeCloseTo(40 + DRONE.half.y, 1);
    expect(rig.tilt(i)).toBeLessThan(0.02);
    expect(rig.events.written).toBe(0);
  });

  it('is woken by another drone that runs into it', () => {
    // Pairs are handled in index order, so the sleeper has to be tried on either side.
    for (const sleeperFirst of [true, false]) {
      const rig = new FlightRig();
      rig.wind.speed = 0;
      const { transform: t, body: b } = rig.c;
      const spawn = (x: number): number => rig.spawn(x, DRONE.half.y, 0, false);
      const [a, z] = sleeperFirst ? [spawn(0), spawn(-3)] : [spawn(-3), spawn(0)];
      const sleeper = sleeperFirst ? a : z;
      const other = sleeperFirst ? z : a;
      for (let k = 0; k < 120; k++) rig.step();
      expect([b.asleep[sleeper], b.asleep[other]]).toEqual([1, 1]);
      b.asleep[other] = 0;
      b.vx[other] = 9;
      for (let k = 0; k < 300; k++) rig.step();
      expect(rig.events.totals[EventType.DRONE_DRONE]).toBeGreaterThan(0);
      // Shoved out of the way it would move half a metre; awake it slides on with the speed it was given.
      expect(t.px[sleeper]).toBeGreaterThan(1);
      expect([b.asleep[sleeper], b.asleep[other]]).toEqual([1, 1]);
    }
  });

  it('never ends up inside or below a roof, however it hits', () => {
    const rng = new Rng(21);
    for (let trial = 0; trial < 60; trial++) {
      const rig = new FlightRig(trial);
      rig.wind.speed = 0;
      // A 6 cm slab, thinner than the drone, 30 m up.
      const slab = rig.statics.addBox(0, 30, 0, 12, 0.03, 12, rng.range(0, 1.5), SOLID, 7);
      const i = rig.spawn(rng.range(-5, 5), 34, rng.range(-5, 5), false);
      const { transform: t, body: b } = rig.c;
      const q = new Quat().setAxisAngle(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1), rng.range(0, 3));
      [t.qx[i], t.qy[i], t.qz[i], t.qw[i]] = [q.x, q.y, q.z, q.w];
      b.vy[i] = -rng.range(5, 50);
      b.vx[i] = rng.range(-3, 3);
      b.wx[i] = rng.range(-8, 8);
      for (let k = 0; k < 500; k++) {
        rig.step();
        const inside = Math.abs(t.px[i]) < 8 && Math.abs(t.pz[i]) < 8;
        if (inside) expect(t.py[i]).toBeGreaterThan(30);
      }
      expect(finite(rig, i)).toBe(true);
      expect(rig.events.totals[EventType.DRONE_STATIC]).toBeGreaterThan(0);
      void slab;
    }
  });

  it('does not tunnel through a 2 cm sheet at 60 to 120 m/s', () => {
    const rng = new Rng(8);
    for (let trial = 0; trial < 80; trial++) {
      const rig = new FlightRig(trial);
      rig.wind.speed = 0;
      rig.statics.addBox(0, 30, 0, 12, 0.01, 12, 0, SOLID, 7);
      const i = rig.spawn(0, rng.range(34, 36), 0, false);
      rig.c.body.vy[i] = -rng.range(60, 120);
      for (let k = 0; k < 60; k++) {
        rig.step();
        expect(rig.c.transform.py[i]).toBeGreaterThan(30);
      }
    }
  });

  it('is stopped by a wall in full flight and keeps its hull outside', () => {
    const rig = new FlightRig();
    rig.wind.speed = 0;
    rig.statics.addBox(30, 40, 0, 5, 40, 20, 0, SOLID, 3);
    const i = rig.spawn(0, 40, 0);
    const { control: c, transform: t, body: b } = rig.c;
    c.tx[i] = 60;
    const hull = new OBB();
    const bounds = new AABB();
    let deepest = 0;
    for (let k = 0; k < 900; k++) {
      rig.step();
      hull.set(new Vec3(t.px[i], t.py[i], t.pz[i]), DRONE.half, new Quat(t.qx[i], t.qy[i], t.qz[i], t.qw[i])).toAABB(bounds);
      if (t.py[i] < 80) deepest = Math.max(deepest, bounds.maxX - 25);
    }
    expect(rig.events.totals[EventType.DRONE_STATIC]).toBeGreaterThan(0);
    expect(deepest).toBeLessThan(0.15);
    expect(t.px[i]).toBeLessThan(25);
    expect(Math.abs(b.vx[i])).toBeLessThan(8);
  });

  it('is pushed by a moving vehicle without passing through it', () => {
    const speed = 9;
    let tick = 0;
    const rig: FlightRig = new FlightRig(1, {
      count: 1,
      radius: () => 3,
      entity: () => 50,
      position: (_, out) => void out.set(-20 + (speed * tick) / 60, 0.8, 0),
      load: (_, box, v) => {
        box.setYaw(-20 + (speed * tick) / 60, 0.8, 0, 2.3, 0.8, 0.95, 1, 0);
        v.set(speed, 0, 0);
      },
    });
    rig.wind.speed = 0;
    const i = rig.spawn(0, DRONE.half.y, 0, false);
    let thrown = 0;
    for (; tick < 170; tick++) {
      rig.step();
      thrown = Math.max(thrown, rig.c.body.vx[i]);
    }
    expect(rig.events.totals[EventType.DRONE_VEHICLE]).toBeGreaterThan(0);
    // The impact hands over the speed of the vehicle, it does not just shove the drone out of the way.
    expect(thrown).toBeGreaterThan(speed * 0.9);
    // The front bumper is now at x = 7.7: the drone was carried along or thrown clear, never overlapped.
    const dx = Math.abs(rig.c.transform.px[i] - (-20 + speed * (tick / 60)));
    expect(dx > 2.3 || rig.c.transform.py[i] > 1.5).toBe(true);
  });
});

describe('WindField', () => {
  const at = (w: WindField, x: number, y: number, z: number, wake = 0): Vec3 => w.sample(new Vec3(x, y, z), wake, new Vec3());

  it('follows the power law and blows towards its heading', () => {
    const w = new WindField(1);
    w.speed = 6;
    w.heading = Math.PI / 2;
    w.turbulence = 0;
    expect(at(w, 0, 10, 0).x).toBeCloseTo(6, 12);
    expect(at(w, 0, 100, 0).x).toBeCloseTo(6 * 10 ** 0.28, 10);
    expect(at(w, 0, 100, 0).z).toBeCloseTo(0, 10);
  });

  it('is divergence free, has the requested intensity and does not repeat in time', () => {
    const w = new WindField(3);
    w.speed = 5;
    w.turbulence = 0.3;
    const rng = new Rng(4);
    let sum = 0;
    const h = 1e-3;
    const n = 20_000;
    for (let k = 0; k < n; k++) {
      const [x, y, z] = [rng.range(-3000, 3000), 500, rng.range(-3000, 3000)];
      if (k < 500) {
        const div = at(w, x + h, y, z).x - at(w, x - h, y, z).x + at(w, x, y + h, z).y - at(w, x, y - h, z).y + at(w, x, y, z + h).z - at(w, x, y, z - h).z;
        expect(Math.abs(div / (2 * h))).toBeLessThan(1e-6);
      }
      sum += at(w, x, y, z).y ** 2;
    }
    expect(Math.sqrt(sum / n) / 5).toBeCloseTo(0.3, 1);
    const before = at(w, 10, 50, 10).x;
    for (let k = 0; k < 600; k++) w.advance(1 / 60);
    expect(Math.abs(at(w, 10, 50, 10).x - before)).toBeGreaterThan(1e-3);
  });

  it('carries its eddies along with the wind', () => {
    const w = new WindField(5);
    w.speed = 6;
    w.heading = 0.7;
    w.turbulence = 0.3;
    const eddy = (p: Vec3): Vec3 => {
      const v = w.sample(p, 0, new Vec3());
      const mean = 6 * (p.y / 10) ** 0.28;
      return v.sub(new Vec3(Math.sin(0.7) * mean, 0, Math.cos(0.7) * mean));
    };
    const p = new Vec3(30, 60, -20);
    const start = w.drift.clone();
    const before = eddy(p);
    for (let k = 0; k < 300; k++) w.advance(1 / 60);
    const moved = w.drift.clone().sub(start);
    expect(moved.x * Math.sin(0.7) + moved.z * Math.cos(0.7)).toBeGreaterThan(20);
    const after = eddy(p.clone().add(moved));
    expect(after.distanceTo(before)).toBeLessThan(1e-9);
    expect(before.length()).toBeGreaterThan(0.1);
  });

  it('stays continuous when the user changes speed or heading', () => {
    const w = new WindField(3);
    for (let k = 0; k < 36_000; k++) w.advance(1 / 60);
    const a = at(w, 5, 60, 5);
    w.speed += 0.001;
    w.heading += 0.0001;
    const b = at(w, 5, 60, 5);
    expect(a.distanceTo(b)).toBeLessThan(0.01);
  });

  it('finds the wake behind a building and none beside or in front of it', () => {
    const rig = new FlightRig();
    rig.wind.heading = 0; // towards +Z
    rig.statics.addBox(0, 30, 0, 10, 30, 10, 0, SOLID, 1);
    const wake = (x: number, y: number, z: number): number => rig.wind.wakeAt(rig.statics, new Vec3(x, y, z));
    expect(wake(0, 30, 20)).toBeGreaterThan(0.7);
    expect(wake(0, 30, 60)).toBeLessThan(wake(0, 30, 20));
    expect(wake(0, 30, -20)).toBe(0);
    expect(wake(20, 30, 20)).toBe(0);
    expect(wake(0, 70, 20)).toBe(0);
    // Behind the building the wind is weaker but gustier.
    const spread = (w: number): number => {
      let sum = 0;
      for (let k = 0; k < 400; k++) sum += at(rig.wind, k * 13, 30, k * 7, w).x ** 2;
      return Math.sqrt(sum / 400);
    };
    expect(spread(0.8)).toBeGreaterThan(spread(0) * 1.8);
    rig.wind.turbulence = 0;
    expect(at(rig.wind, 0, 30, 20, 0.8).z).toBeCloseTo(at(rig.wind, 0, 30, 20, 0).z * 0.48, 6);
  });
});
