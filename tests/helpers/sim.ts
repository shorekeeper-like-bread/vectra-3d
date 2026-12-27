import { Vec3 } from '../../src/engine/core/math';
import type { Simulation } from '../../src/engine/simulation';

export function run(sim: Simulation, ticks: number, each: () => void = () => undefined): Simulation {
  for (let k = 0; k < ticks; k++) {
    sim.step();
    each();
  }
  return sim;
}

/** Entity indices that match a query now. */
export function list(q: { refresh(): { indices: Int32Array; count: number } }): number[] {
  const { indices, count } = q.refresh();
  return Array.from(indices.subarray(0, count));
}

/** Position of an entity. */
export const at = (sim: Simulation, i: number): Vec3 => new Vec3(sim.c.transform.px[i], sim.c.transform.py[i], sim.c.transform.pz[i]);

/** Runs until some drone fulfils a condition, and returns its index. */
export function until(sim: Simulation, ok: (i: number) => boolean, limit = 6000): number {
  for (let k = 0; k <= limit; k++) {
    const i = list(sim.drones).find(ok);
    if (i !== undefined) return i;
    sim.step();
  }
  throw new Error(`Nothing of the kind happened in ${limit} ticks`);
}

/** Whatever the user does: every number stays finite, every rotation a rotation, and nobody leaves the world. */
export function expectSane(sim: Simulation): void {
  const { transform: t, body: b, rotor: r, control: c, vehicle: a, nav } = sim.c;
  for (let k = 0; k < sim.drones.count; k++) {
    const i = sim.drones.indices[k];
    const sum = t.px[i] + t.py[i] + t.pz[i] + b.vx[i] + b.vy[i] + b.vz[i] + b.wx[i] + b.wy[i] + b.wz[i] + r.w0[i] + r.w1[i] + r.w2[i] + r.w3[i]
      + c.ivx[i] + c.ivy[i] + c.ivz[i] + c.iwx[i] + c.iwy[i] + c.iwz[i] + c.rvx[i] + c.rvy[i] + c.rvz[i] + c.tx[i] + c.ty[i] + c.tz[i]
      + nav.gx[i] + nav.gy[i] + nav.gz[i] + r.energy[i];
    if (!Number.isFinite(sum)) throw new Error(`tick ${sim.tick}: drone ${i} has a broken state`);
    const norm = Math.hypot(t.qx[i], t.qy[i], t.qz[i], t.qw[i]);
    if (Math.abs(norm - 1) > 1e-9) throw new Error(`tick ${sim.tick}: |q| = ${norm}`);
    const speed = Math.hypot(b.vx[i], b.vy[i], b.vz[i]);
    if (speed > 90) throw new Error(`tick ${sim.tick}: drone ${i} flies at ${speed} m/s`);
  }
  for (let k = 0; k < sim.traffic.vehicles.count; k++) {
    const i = sim.traffic.vehicles.indices[k];
    if (!Number.isFinite(t.px[i] + t.pz[i] + a.v[i] + a.acc[i] + a.yaw[i] + a.s[i])) throw new Error(`tick ${sim.tick}: vehicle ${i} has a broken state`);
  }
}
