import { describe, expect, it } from 'vitest';
import { EventType } from '../../src/engine/core/events';
import { Rng } from '../../src/engine/core/math/rng';
import type { DroneGains } from '../../src/engine/physics/droneController';
import { ControlMode, DEFAULT_GAINS, GAIN_KEYS } from '../../src/engine/physics/droneController';
import { AIR_DENSITY, DRONE, GRAVITY, MAX_THRUST } from '../../src/engine/physics/droneSpec';
import { SOLID } from '../../src/engine/physics/staticWorld';
import { bytesPerCall } from '../helpers/alloc';
import { FlightRig } from '../helpers/flight';

/** Ends of the sliders in the inspector. */
const GAIN_RANGE: Record<keyof DroneGains, readonly [number, number]> = {
  posP: [0.2, 3], velP: [0.5, 6], velI: [0, 4], velD: [0, 1],
  attP: [1, 15], rateP: [4, 40], rateI: [0, 40], rateD: [0, 1],
};

/** Throws unless every number of a drone's state is finite, its rotation a unit quaternion and its speed physical. */
function expectSane(rig: FlightRig, i: number, maxSpeed = 90): void {
  const { transform: t, body: b, rotor: r, control: c } = rig.c;
  const state = [
    t.px[i], t.py[i], t.pz[i], b.vx[i], b.vy[i], b.vz[i], b.wx[i], b.wy[i], b.wz[i],
    r.w0[i], r.w1[i], r.w2[i], r.w3[i], c.ivx[i], c.ivy[i], c.ivz[i], c.iwx[i], c.iwy[i], c.iwz[i], c.yaw[i], r.energy[i],
  ];
  if (!state.every(Number.isFinite)) throw new Error(`tick ${rig.tick}: drone ${i} has a broken state ${state.join(', ')}`);
  const norm = Math.hypot(t.qx[i], t.qy[i], t.qz[i], t.qw[i]);
  if (Math.abs(norm - 1) > 1e-9) throw new Error(`tick ${rig.tick}: |q| = ${norm}`);
  const speed = Math.hypot(b.vx[i], b.vy[i], b.vz[i]);
  if (speed > maxSpeed) throw new Error(`tick ${rig.tick}: drone ${i} flies at ${speed} m/s`);
  if (t.py[i] < 0) throw new Error(`tick ${rig.tick}: drone ${i} is ${-t.py[i]} m below the ground`);
}

describe('Hostile input', () => {
  it('survives every corner of the gain sliders and flies again with normal gains', () => {
    const rig = new FlightRig(4);
    rig.wind.speed = 5;
    const drones: number[] = [];
    for (let mask = 0; mask < 256; mask++) {
      const i = rig.spawn((mask % 16) * 40, 150, Math.floor(mask / 16) * 40);
      const gains: DroneGains = { ...DEFAULT_GAINS };
      GAIN_KEYS.forEach((key, bit) => (gains[key] = GAIN_RANGE[key][(mask >> bit) & 1]));
      rig.controller.setGains(i, gains);
      rig.c.control.tx[i] += 15;
      drones.push(i);
    }
    for (let k = 0; k < 900; k++) {
      rig.step();
      for (const i of drones) expectSane(rig, i);
    }
    const flying = drones.filter((i) => rig.c.body.contact[i] === 0 && rig.c.transform.py[i] > 20);
    expect(flying.length).toBeGreaterThan(200);
    for (const i of flying) rig.controller.setGains(i, DEFAULT_GAINS);
    // Some have lost 120 m of height and climb at 5 m/s.
    for (let k = 0; k < 2100; k++) rig.step();
    for (const i of flying) expect(rig.error(i)).toBeLessThan(1);
  });

  it('holds its position when a set-point is not a number, infinite or absurd', () => {
    const rig = new FlightRig(2);
    rig.wind.speed = 4;
    const bad = [NaN, Infinity, -Infinity, 1e300, -1e300];
    const { control: c, transform: t } = rig.c;
    const drones = bad.flatMap((value, n) => ['tx', 'ty', 'tz', 'yawT'].map((key, m) => {
      const i = rig.spawn(n * 50, 80, m * 50);
      return { i, key: key as 'tx' | 'ty' | 'tz' | 'yawT', value };
    }));
    for (let k = 0; k < 60; k++) rig.step();
    for (const d of drones) c[d.key][d.i] = d.value;
    const start = drones.map((d) => [t.px[d.i], t.py[d.i], t.pz[d.i]]);
    for (let k = 0; k < 600; k++) {
      rig.step();
      for (const d of drones) expectSane(rig, d.i);
    }
    // Not finite, or so far off that the square overflows: nothing sensible to fly to, so stay.
    drones.forEach((d, n) => {
      const moved = Math.hypot(t.px[d.i] - start[n][0], t.py[d.i] - start[n][1], t.pz[d.i] - start[n][2]);
      expect(moved).toBeLessThan(6);
      c.tx[d.i] = start[n][0];
      c.ty[d.i] = start[n][1];
      c.tz[d.i] = start[n][2];
      c.yawT[d.i] = 1;
    });
    for (let k = 0; k < 900; k++) rig.step();
    for (const d of drones) {
      expect(rig.error(d.i)).toBeLessThan(0.7);
      expect(c.yaw[d.i]).toBeCloseTo(1, 6);
    }
  });

  it('stays finite in a 60 m/s hurricane and when rotors die in flight', () => {
    const rig = new FlightRig(6);
    rig.wind.speed = 60;
    rig.wind.turbulence = 0.5;
    const { rotor: r, body: b, control: c, transform: t, air: a } = rig.c;
    const drones: number[] = [];
    for (let n = 0; n < 16; n++) {
      const i = rig.spawn(n * 60, 120, 0);
      // Every combination of dead rotors.
      r.e0[i] = n & 1 ? 0 : 1;
      r.e1[i] = n & 2 ? 0 : 1;
      r.e2[i] = n & 4 ? 0 : 1;
      r.e3[i] = n & 8 ? 0 : 1;
      drones.push(i);
    }
    // Above this airspeed drag beats full thrust and gravity together, so nobody can outrun the strongest gust by more.
    const terminal = Math.sqrt((MAX_THRUST + DRONE.mass * GRAVITY) / (0.5 * AIR_DENSITY * DRONE.dragArea.x));
    let gust = 0;
    for (let k = 0; k < 1200; k++) {
      rig.step();
      for (const i of drones) {
        gust = Math.max(gust, Math.hypot(a.ax[i], a.ay[i], a.az[i]));
        expectSane(rig, i, gust + terminal);
      }
    }
    expect(gust).toBeGreaterThan(150);
    rig.wind.speed = 0;
    for (const i of drones) c.mode[i] = ControlMode.OFF;
    for (let k = 0; k < 3000; k++) rig.step();
    for (const i of drones) {
      expectSane(rig, i);
      expect(b.asleep[i]).toBe(1);
      expect(t.py[i]).toBeLessThan(0.9);
    }
    expect(rig.events.totals[EventType.DRONE_STATIC]).toBeGreaterThan(0);
  });

  it('a building dropped on flying drones throws nobody into orbit', () => {
    const rig = new FlightRig(3);
    const drones: number[] = [];
    for (let n = 0; n < 27; n++) drones.push(rig.spawn((n % 3) * 7 - 7, 20 + Math.floor(n / 9) * 12, (Math.floor(n / 3) % 3) * 7 - 7));
    for (let k = 0; k < 60; k++) rig.step();
    rig.statics.addBox(0, 30, 0, 12, 30, 12, 0.4, SOLID, -1);
    for (let k = 0; k < 1800; k++) {
      rig.step();
      for (const i of drones) expectSane(rig, i, 40);
    }
    // Everyone has been pushed out of the walls, through whichever side was nearest.
    const { transform: t } = rig.c;
    const cos = Math.cos(0.4);
    const sin = Math.sin(0.4);
    for (const i of drones) {
      const lx = t.px[i] * cos - t.pz[i] * sin;
      const lz = t.px[i] * sin + t.pz[i] * cos;
      const depth = Math.min(12 - Math.abs(lx), 12 - Math.abs(lz), 60 - t.py[i]);
      expect(depth).toBeLessThan(0.1);
    }
  });
});

describe('Crowds', () => {
  it('sixty drones thrown at each other gain no energy and end up apart', () => {
    const rig = new FlightRig(1);
    rig.wind.speed = 0;
    const rng = new Rng(9);
    const { body: b, transform: t, control: c } = rig.c;
    const drones: number[] = [];
    for (let n = 0; n < 60; n++) {
      const i = rig.spawn((n % 5) * 2.2 - 4.4, 12 + (Math.floor(n / 5) % 4) * 1.2, Math.floor(n / 20) * 2.2 - 2.2, false);
      b.vx[i] = rng.next() * 40 - 20;
      b.vy[i] = rng.next() * 20 - 10;
      b.vz[i] = rng.next() * 40 - 20;
      c.mode[i] = ControlMode.OFF;
      drones.push(i);
    }
    const energy = (): number => drones.reduce((sum, i) => sum +
      0.5 * DRONE.mass * (b.vx[i] ** 2 + b.vy[i] ** 2 + b.vz[i] ** 2) + DRONE.mass * 9.81 * t.py[i] +
      0.5 * (DRONE.inertia.x * b.wx[i] ** 2 + DRONE.inertia.y * b.wy[i] ** 2 + DRONE.inertia.z * b.wz[i] ** 2), 0);
    let last = energy();
    for (let k = 0; k < 1800; k++) {
      rig.step();
      for (const i of drones) expectSane(rig, i, 60);
      const now = energy();
      expect(now).toBeLessThan(last * 1.002 + 5);
      last = now;
    }
    for (const i of drones) expect(b.asleep[i]).toBe(1);
  });
});

describe('Determinism', () => {
  it('two runs agree bit for bit, and a saved flight continues identically', () => {
    const make = (): FlightRig => {
      const rig = new FlightRig(12);
      rig.statics.addBox(30, 25, 0, 8, 25, 8, 0.3, SOLID, -1);
      return rig;
    };
    const populate = (rig: FlightRig): void => {
      for (let n = 0; n < 12; n++) {
        const i = rig.spawn(n * 6 - 30, 25 + n, (n % 4) * 5);
        rig.c.control.tx[i] = 60 - n * 6;
        rig.c.control.tz[i] = 20;
        rig.c.rotor.e2[i] = n % 3 === 0 ? 0.7 : 1;
      }
    };
    const a = make();
    const b = make();
    populate(a);
    populate(b);
    for (let k = 0; k < 700; k++) {
      a.step();
      b.step();
    }
    expect(b.world.hash()).toBe(a.world.hash());
    const c = make();
    c.world.deserialize(JSON.parse(JSON.stringify(a.world.serialize())) as ReturnType<typeof a.world.serialize>);
    c.tick = a.tick;
    c.wind.drift.copy(a.wind.drift);
    for (let k = 0; k < 700; k++) {
      a.step();
      c.step();
    }
    expect(c.world.hash()).toBe(a.world.hash());
  });
});

describe('Cost', () => {
  it('allocates next to nothing per tick for thirty drones between buildings', () => {
    const rig = new FlightRig(3);
    for (let k = 0; k < 30; k++) rig.statics.addBox((k % 6) * 60, 40, Math.floor(k / 6) * 60, 12, 40, 12, 0.2 * k, SOLID, k);
    for (let k = 0; k < 30; k++) rig.spawn((k % 6) * 60 + 20, 50, Math.floor(k / 6) * 60 + 5);
    expect(bytesPerCall(() => rig.step(), 2000, 100, 15)).toBeLessThan(2000);
  });
});
