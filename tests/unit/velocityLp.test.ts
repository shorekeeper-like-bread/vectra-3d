import { describe, expect, it } from 'vitest';
import { VelocityLp } from '../../src/engine/ai/velocityLp';
import { Rng, Vec3 } from '../../src/engine/core/math';

const RADIUS = 10;

function direction(rng: Rng, out: Vec3): Vec3 {
  do out.set(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1));
  while (out.length() > 1 || out.length() < 0.1);
  return out.normalize();
}

describe('VelocityLp', () => {
  /** Largest violation of planes [from, to) at v; negative if all hold with room to spare. */
  const violation = (lp: VelocityLp, v: Vec3, from: number, to: number): number => {
    let worst = -Infinity;
    const p = lp.planes;
    for (let k = from; k < to; k++) worst = Math.max(worst, p.d[k] - (p.nx[k] * v.x + p.ny[k] * v.y + p.nz[k] * v.z));
    return worst;
  };

  it('finds the feasible velocity nearest to the goal, or the least bad one, against exhaustive refinement', () => {
    const rng = new Rng(77);
    const lp = new VelocityLp();
    const n = new Vec3();
    const q = new Vec3();
    let feasible = 0;
    let relaxed = 0;
    for (let round = 0; round < 1500; round++) {
      lp.clear();
      const p = lp.planes;
      p.radius = RADIUS;
      direction(rng, p.goal).scale(rng.range(0, 13));
      const count = rng.int(1, 14);
      const walls = rng.int(0, 2);
      for (let k = 0; k < count; k++) {
        // Hard planes always admit v = 0, as real walls do.
        const hard = k % 3 === 0 && lp.hard < walls;
        const s = lp.slot(hard);
        direction(rng, n);
        if (rng.chance(0.1) && k > 0) n.set(p.nx[0], p.ny[0], p.nz[0]).scale(rng.chance(0.5) ? 1 : -1);
        p.nx[s] = n.x;
        p.ny[s] = n.y;
        p.nz[s] = n.z;
        p.d[s] = hard ? -rng.range(0, 4) : rng.range(-9, round % 2 === 0 ? 2 : 7);
      }
      lp.solve();
      const v = p.v.clone();
      expect(v.length()).toBeLessThanOrEqual(RADIUS + 1e-6);
      if (lp.hard > 0) expect(violation(lp, v, 0, lp.hard)).toBeLessThan(1e-6);
      const slack = Math.max(0, violation(lp, v, lp.hard, count));
      // Random search that shrinks around the best point: no admissible point may beat the solver.
      const soft = slack > 1e-6;
      const value = (x: Vec3): number => {
        if (x.length() > RADIUS || violation(lp, x, 0, lp.hard) > 1e-9) return Infinity;
        const bad = Math.max(0, violation(lp, x, lp.hard, count));
        return soft ? bad : bad > 1e-9 ? Infinity : x.distanceTo(p.goal);
      };
      const own = soft ? slack : v.distanceTo(p.goal);
      let best = Infinity;
      for (let k = 0; k < 250; k++) {
        direction(rng, q).scale(RADIUS * Math.cbrt(rng.next()));
        best = Math.min(best, value(q));
      }
      for (let k = 0; k < 250; k++) {
        q.copy(v).add(direction(rng, n).scale(3 * 0.96 ** k));
        best = Math.min(best, value(q));
      }
      expect(best).toBeGreaterThan(own - 1e-5);
      if (soft) relaxed++;
      else feasible++;
    }
    expect(feasible).toBeGreaterThan(400);
    expect(relaxed).toBeGreaterThan(300);
  });

  it('keeps every plane when a hard one is inserted before the soft ones', () => {
    const lp = new VelocityLp();
    const write = (hard: boolean, value: number): void => {
      const s = lp.slot(hard);
      lp.planes.d[s] = value;
    };
    [false, false, true, false, true].forEach((hard, k) => write(hard, k));
    expect(lp.hard).toBe(2);
    expect(Array.from(lp.planes.d.subarray(0, 2))).toEqual([2, 4]);
    expect(Array.from(lp.planes.d.subarray(2, 5)).sort()).toEqual([0, 1, 3]);
    expect(() => { for (let k = 0; k < 40; k++) lp.slot(false); }).toThrow('too many');
  });
});
