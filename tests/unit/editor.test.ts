import { PerspectiveCamera, Vector3 } from 'three';
import { beforeAll, describe, expect, it } from 'vitest';
import type { Metrics as MetricsType } from '../../src/editor/metrics';
import type { EditorCommand } from '../../src/editor/commands';
import { History } from '../../src/editor/commands';
import { nice } from '../../src/editor/chart';
import { attitude, inspect, setPoint } from '../../src/editor/entities';
import type { GizmoMode, Handle, Limits, Pose, Snap } from '../../src/editor/gizmo';
import { Gizmo } from '../../src/editor/gizmo';
import { Metrics, SAMPLES } from '../../src/editor/metrics';
import { groundPoint, pick, pixelSize, pointerRay, project } from '../../src/editor/picking';
import { NavState } from '../../src/engine/ai/missionManager';
import { EventType } from '../../src/engine/core/events';
import { NULL_ENTITY } from '../../src/engine/core/ecs/world';
import { Quat, Ray, Rng, Vec3 } from '../../src/engine/core/math';
import type { Engine } from '../../src/engine/engine';
import { SOLID } from '../../src/engine/physics/staticWorld';
import { VEHICLES } from '../../src/engine/physics/vehiclePhysics';
import { Materials } from '../../src/engine/renderer/materials';
import { SharedUniforms } from '../../src/engine/renderer/shared';
import { Stage } from '../../src/engine/renderer/stage';
import { Simulation } from '../../src/engine/simulation';
import { at, list, run, until } from '../helpers/sim';

const W = 1000;
const H = 640;

function cameraAt(x: number, y: number, z: number, tx: number, ty: number, tz: number, fov = 55): PerspectiveCamera {
  const c = new PerspectiveCamera(fov, W / H, 0.1, 6000);
  c.position.set(x, y, z);
  c.lookAt(tx, ty, tz);
  c.updateMatrixWorld();
  c.matrixWorldInverse.copy(c.matrixWorld).invert();
  return c;
}

const rng = new Rng(77);
const between = (a: number, b: number): number => a + rng.next() * (b - a);

describe('pointer and picture', () => {
  it('projects like the camera of the renderer, and the ray through a pixel meets what is drawn there', () => {
    const out = { x: 0, y: 0 };
    const ray = new Ray();
    let seen = 0;
    for (let n = 0; n < 500; n++) {
      const c = cameraAt(between(-200, 200), between(1, 300), between(-200, 200), between(-90, 90), between(0, 60), between(-90, 90), between(25, 95));
      const p = new Vec3(between(-200, 200), between(0, 200), between(-200, 200));
      const truth = new Vector3(p.x, p.y, p.z).project(c);
      const front = new Vector3(p.x, p.y, p.z).applyMatrix4(c.matrixWorldInverse).z < -1e-3;
      expect(project(c, p, W, H, out)).toBe(front);
      if (!front) continue;
      seen++;
      expect(out.x).toBeCloseTo(((truth.x + 1) / 2) * W, 3);
      expect(out.y).toBeCloseTo(((1 - truth.y) / 2) * H, 3);
      pointerRay(c, out.x, out.y, W, H, ray);
      const off = new Vec3().subVectors(p, ray.origin);
      expect(off.distanceTo(ray.dir.clone().scale(off.length()))).toBeLessThan(1e-6 * off.length());
    }
    expect(seen).toBeGreaterThan(150);
  });
});

describe('picking', () => {
  let sim: Simulation;
  beforeAll(() => {
    sim = run(new Simulation({ city: { seed: 5, blocksX: 6, blocksZ: 6 }, drones: 10, vehicles: 40 }), 900);
  });
  const PIXEL = pixelSize(cameraAt(0, 1, 0, 1, 1, 1), H);
  const from = (p: Vec3, dx: number, dy: number, dz: number, l: number): Ray => {
    const r = new Ray();
    r.set(p.x - dx * l, p.y - dy * l, p.z - dz * l, dx, dy, dz);
    return r;
  };

  it('finds every drone and vehicle from above', () => {
    for (const i of list(sim.movers)) {
      const p = at(sim, i);
      const hit = pick(sim, from(p, 0, -1, 0, 300), PIXEL, 1);
      const above = list(sim.drones).some((k) => k !== i && Math.hypot(at(sim, k).x - p.x, at(sim, k).z - p.z) < 5);
      if (!above) expect(hit?.entity).toBe(sim.world.entityAt(i));
    }
  });

  it('gives a drone a wide margin, but only in pixels', () => {
    const i = until(sim, (k) => sim.c.nav.state[k] === NavState.CRUISE);
    const p = at(sim, i);
    const find = (off: number, distance: number): number | undefined => pick(sim, from(new Vec3(p.x + off, p.y, p.z), 0, -1, 0, distance), PIXEL, 1)?.entity;
    const e = sim.world.entityAt(i);
    expect(find(8 * PIXEL * 1000, 1000)).toBe(e);
    expect(find(10 * PIXEL * 1000, 1000)).not.toBe(e);
    expect(find(0.8, 5)).toBe(e);
    expect(find(1.2, 5)).not.toBe(e);
  });

  it('agrees with the nearest solid box for buildings, and reports the ground as nothing', () => {
    let [ground, sky, building] = [0, 0, 0];
    for (let n = 0; n < 400; n++) {
      const a = between(0, 2 * Math.PI);
      const dive = between(-0.9, 0.2);
      const ray = new Ray();
      ray.set(between(-200, 200), between(60, 300), between(-200, 200), Math.sin(a), dive, Math.cos(a));
      const hit = pick(sim, ray, 0, 1);
      if (!sim.statics.raycast(ray.origin, ray.dir, 5000, SOLID)) {
        if (!hit) sky++;
        continue;
      }
      const { t, box } = sim.statics.hit;
      if (!hit || hit.distance < t - 1e-9) continue; // Something moving is in front.
      expect(hit.distance).toBe(t);
      const owner = sim.statics.owner[box];
      expect(hit.entity).toBe(owner < 0 ? NULL_ENTITY : sim.world.entityAt(owner));
      if (owner < 0) ground++;
      else building++;
    }
    expect(Math.min(ground, sky, building)).toBeGreaterThan(20);
  });

  it('takes a zone in front of the ground, and what is inside a zone before the zone', () => {
    const s = new Simulation({ city: { seed: 5, blocksX: 6, blocksZ: 6 }, drones: 0, vehicles: 12 });
    run(s, 60);
    const car = list(s.traffic.vehicles)[0];
    const p = at(s, car);
    const zone = s.addZone({ x: p.x, y: 0, z: p.z, yaw: 0.3, w: 30, h: 50, d: 30 });
    expect(pick(s, from(p, 0, -1, 0, 200), PIXEL, 1)?.entity).toBe(s.world.entityAt(car));
    const { length, width } = VEHICLES[s.c.vehicle.kind[car]];
    // Beside the car there is only road.
    const beside = pick(s, from(new Vec3(p.x + length, 0, p.z + width + length), 0, -1, 0, 200), PIXEL, 1);
    if (beside && beside.entity !== zone) expect(s.world.isAlive(beside.entity)).toBe(true);
    else expect(beside?.entity).toBe(zone);
    expect(beside?.distance).toBeLessThan(200);
  });

  it('finds the ground through buildings only when it should', () => {
    const b = list(sim.buildings)[0];
    const { x, z, h } = sim.c.building;
    const ray = from(new Vec3(x[b], 0, z[b]), 0, -1, 0, 400);
    expect(groundPoint(sim, ray, false)?.y).toBe(0);
    expect(groundPoint(sim, ray, true)?.y).toBeGreaterThan(h[b] * 0.2);
    ray.set(0, 50, 0, 0, 1, 0.1);
    expect(groundPoint(sim, ray, true)).toBeNull();
  });
});

describe('gizmo', () => {
  const free: Snap = { grid: 0, angle: 0 };
  const limits: Limits = { footprint: 6, height: 3 };
  const pose = (): Pose => ({ x: between(-50, 50), y: between(0, 20), z: between(-50, 50), yaw: between(-3, 3), w: between(10, 60), h: between(10, 90), d: between(10, 60) });
  const make = (mode: GizmoMode): Gizmo => {
    const g = new Gizmo(new Stage(), new Materials(new SharedUniforms()));
    g.mode = mode;
    return g;
  };
  const middle = (p: Pose): Vec3 => new Vec3(p.x, p.y + p.h / 2, p.z);
  /** A camera from which no axis is seen end-on, nor a plane edge-on. */
  const oblique = (p: Pose): PerspectiveCamera => {
    const a = rng.pick([0.7, 2.2, 3.9, 5.4]) + between(-0.2, 0.2);
    const l = between(60, 400);
    const m = middle(p);
    return cameraAt(m.x + Math.sin(a) * l, m.y + between(0.4, 0.9) * l, m.z + Math.cos(a) * l, m.x + between(-5, 5), m.y, m.z);
  };
  /** Drags the handle from one point of the world to another. */
  const pull = (g: Gizmo, handle: Handle, p: Pose, camera: PerspectiveCamera, a: Vec3, b: Vec3, snap = free): Pose | null => {
    const s = { x: 0, y: 0 };
    expect(project(camera, a, W, H, s)).toBe(true);
    if (!g.grab(handle, p, pointerRay(camera, s.x, s.y, W, H, new Ray()))) return null;
    expect(project(camera, b, W, H, s)).toBe(true);
    const out = g.drag(pointerRay(camera, s.x, s.y, W, H, new Ray()), snap, limits);
    g.release();
    return out;
  };

  it('moves along axes and planes by exactly what the pointer covers', () => {
    const g = make('translate');
    const steps: Readonly<Record<string, readonly [number, number, number]>> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1], xz: [1, 0, 0.6], xy: [1, 0.7, 0], yz: [0, 0.5, 1] };
    for (let n = 0; n < 60; n++) {
      const p = pose();
      const camera = oblique(p);
      const m = middle(p);
      for (const [handle, [i, j, k]] of Object.entries(steps)) {
        const by = between(0, 12);
        const q = pull(g, handle as Handle, p, camera, m, new Vec3(m.x + i * by, m.y + j * by, m.z + k * by));
        expect(q?.x).toBeCloseTo(p.x + i * by, 5);
        expect(q?.y).toBeCloseTo(p.y + j * by, 5);
        expect(q?.z).toBeCloseTo(p.z + k * by, 5);
        expect({ ...q, x: 0, y: 0, z: 0 }).toEqual({ ...p, x: 0, y: 0, z: 0 });
      }
    }
  });

  it('turns with the pointer, also across ±180°', () => {
    const g = make('rotate');
    for (let n = 0; n < 60; n++) {
      const p = pose();
      const m = middle(p);
      const from = between(-3.1, 3.1);
      const by = between(-1.5, 1.5);
      const on = (a: number): Vec3 => new Vec3(m.x + 12 * Math.sin(a), m.y, m.z + 12 * Math.cos(a));
      const q = pull(g, 'yaw', p, oblique(p), on(from), on(from + by));
      expect(Math.cos((q?.yaw ?? NaN) - p.yaw - by)).toBeCloseTo(1, 9);
      expect(Math.abs(q?.yaw ?? NaN)).toBeLessThanOrEqual(Math.PI + 1e-12);
    }
  });

  it('sizes about the middle, keeps the base on the ground, and stops at the limits', () => {
    const g = make('scale');
    for (let n = 0; n < 60; n++) {
      const p = pose();
      // The sides of the thing are the axes here.
      const camera = oblique({ ...p, yaw: 0 });
      const m = middle(p);
      const side = { w: [Math.cos(p.yaw), 0, -Math.sin(p.yaw)], d: [Math.sin(p.yaw), 0, Math.cos(p.yaw)], h: [0, 1, 0] } as const;
      for (const key of ['w', 'h', 'd'] as const) {
        const [i, j, k] = side[key];
        const by = between(-4, 8);
        const q = pull(g, key, p, camera, m, new Vec3(m.x + i * by, m.y + j * by, m.z + k * by));
        // From some directions the side points at the camera.
        if (!q) continue;
        expect(q[key]).toBeCloseTo(Math.max(key === 'h' ? 3 : 6, p[key] + (key === 'h' ? 1 : 2) * by), 4);
        expect([q.x, q.y, q.z, q.yaw]).toEqual([p.x, p.y, p.z, p.yaw]);
      }
      const small = pull(g, 'h', p, camera, m, new Vec3(m.x, m.y - 200, m.z));
      if (small) expect(small.h).toBe(3);
      const all = pull(g, 'all', p, camera, m, new Vec3(m.x, m.y + 5, m.z));
      expect((all?.w ?? NaN) / p.w).toBeCloseTo((all?.h ?? NaN) / p.h, 9);
      expect((all?.w ?? NaN) / p.w).toBeGreaterThan(1);
    }
  });

  it('rounds the result to the grid', () => {
    const g = make('translate');
    for (let n = 0; n < 30; n++) {
      const p = pose();
      const m = middle(p);
      const q = pull(g, 'xz', p, oblique(p), m, new Vec3(m.x + between(-9, 9), m.y, m.z + between(-9, 9)), { grid: 5, angle: 0 });
      expect(Math.abs((q?.x ?? NaN) % 5)).toBe(0);
      expect(Math.abs((q?.z ?? NaN) % 5)).toBe(0);
      expect(q?.y).toBe(p.y);
    }
  });

  it('offers only handles that can be dragged from where the camera is', () => {
    for (const mode of ['translate', 'rotate', 'scale'] as const) {
      const g = make(mode);
      for (let n = 0; n < 40; n++) {
        const p = pose();
        const m = middle(p);
        const l = between(40, 300);
        // Straight along an axis, or nearly.
        const [i, j, k] = rng.pick([[1, 0, 0], [0, 1, 0], [0, 0, 1], [0.7, 0.4, 0.6]]);
        const camera = cameraAt(m.x + i * l + between(-1, 1), m.y + j * l + between(-1, 1), m.z + k * l + between(-1, 1), m.x, m.y, m.z);
        let found = 0;
        for (let y = 100; y < H - 100; y += 6) {
          for (let x = 280; x < W - 280; x += 6) {
            const handle = g.find(p, camera, x, y, W, H);
            if (!handle) continue;
            found++;
            const ray = pointerRay(camera, x, y, W, H, new Ray());
            expect(g.grab(handle, p, ray)).toBe(true);
            const still = g.drag(ray, free, { footprint: 0, height: 0 });
            for (const key of ['x', 'y', 'z', 'w', 'h', 'd'] as const) expect(still?.[key]).toBeCloseTo(p[key], 6);
            // One pixel further is a small step.
            const q = g.drag(pointerRay(camera, x + 1, y + 1, W, H, new Ray()), free, { footprint: 0, height: 0 });
            if (q) expect(Math.hypot(q.x - p.x, q.y - p.y, q.z - p.z)).toBeLessThan(0.05 * l);
            g.release();
          }
        }
        expect(found).toBeGreaterThan(mode === 'rotate' && j === 0 ? -1 : 10);
      }
    }
  });
});

describe('what the panels show', () => {
  it('reads angles off a rotation: right side down, nose up, to the left', () => {
    const turn = (x: number, y: number, z: number, a: number): Quat => new Quat().setAxisAngle(x, y, z, a);
    const near = (q: Quat, r: number, p: number, y: number): void => attitude(q).forEach((v, k) => expect(v).toBeCloseTo([r, p, y][k], 6));
    near(new Quat(), 0, 0, 0);
    near(turn(0, 0, 1, 0.3), (0.3 * 180) / Math.PI, 0, 0);
    near(turn(1, 0, 0, -0.2), 0, (0.2 * 180) / Math.PI, 0);
    near(turn(0, 1, 0, 1.1), 0, 0, (1.1 * 180) / Math.PI);
    for (const v of attitude(turn(1, 0, 0, -Math.PI / 2))) expect(Number.isFinite(v)).toBe(true);
  });

  it('measures the error against the path in flight, and against the set-point over a pad', () => {
    const sim = new Simulation({ city: { seed: 5, blocksX: 6, blocksZ: 6 }, drones: 8, vehicles: 0 });
    const P = new Vec3();
    let [cruising, climbing] = [0, 0];
    run(sim, 2400, () => {
      const { nav, control, path } = sim.c;
      for (const i of list(sim.drones)) {
        const p = setPoint(sim, i, P);
        const d = p.distanceTo(at(sim, i));
        const way = path.get(i);
        if (nav.state[i] === NavState.IDLE) expect(d).toBe(0);
        else if (nav.state[i] === NavState.CLIMB) {
          climbing++;
          expect([p.x, p.y, p.z]).toEqual([control.tx[i], control.ty[i], control.tz[i]]);
        } else if (nav.state[i] === NavState.CRUISE && way) {
          cruising++;
          // No point of the current leg is nearer.
          const o = 3 * nav.leg[i];
          for (let k = 0; k <= 20; k++) {
            const u = k / 20;
            const q = new Vec3(way[o] + u * (way[o + 3] - way[o]), way[o + 1] + u * (way[o + 4] - way[o + 1]), way[o + 2] + u * (way[o + 5] - way[o + 2]));
            expect(q.distanceTo(at(sim, i))).toBeGreaterThanOrEqual(d - 1e-9);
          }
          expect(d).toBeLessThan(8);
        }
      }
    });
    expect(Math.min(cruising, climbing)).toBeGreaterThan(300);
  });

  it('describes every kind of entity without a single broken number', () => {
    const sim = run(new Simulation({ city: { seed: 5, blocksX: 6, blocksZ: 6 }, drones: 4, vehicles: 10 }), 200);
    const e = sim.addZone({ x: 0, y: 5, z: 0, yaw: 0.5, w: 20, h: 30, d: 40 });
    const all = [...list(sim.drones), ...list(sim.traffic.vehicles), ...list(sim.zones), ...list(sim.buildings)];
    const kinds = new Set<string>();
    for (const i of all) {
      const view = inspect(sim, sim.world.entityAt(i));
      kinds.add(view?.kind ?? 'none');
      expect(JSON.stringify(view)).not.toMatch(/null|undefined/);
    }
    expect([...kinds].sort()).toEqual(['building', 'drone', 'vehicle', 'vertiport', 'zone']);
    expect(inspect(sim, e)).toMatchObject({ kind: 'zone', x: 0, y: 5, w: 20, h: 30, d: 40 });
    sim.remove(e);
    expect(inspect(sim, e)).toBeNull();
  });
});

describe('metrics', () => {
  /** As much of the engine as the metrics read. */
  const engine = (sim: Simulation): { sim: Simulation; timing: { frame: number; simulation: number; ticks: number }; view: { stats: { calls: number; triangles: number } }; selectedDrone: number } => ({
    sim, timing: { frame: 16, simulation: 3, ticks: 2 }, view: { stats: { calls: 40, triangles: 1000 } }, selectedDrone: -1,
  });
  const record = (m: MetricsType, e: object, n = 1): void => {
    for (let k = 0; k < n; k++) m.record(e as Engine);
  };
  const sim = new Simulation({ city: { seed: 5, blocksX: 6, blocksZ: 6 }, drones: 2, vehicles: 0 });

  it('keeps the newest samples, and summarises them', () => {
    const m = new Metrics();
    const e = engine(sim);
    expect(m.summary('calls').now).toBeNaN();
    for (let k = 0; k < SAMPLES + 100; k++) {
      e.view.stats.calls = k;
      record(m, e);
    }
    expect(m.at('calls', 0)).toBe(SAMPLES + 99);
    expect(m.at('calls', SAMPLES - 1)).toBe(100);
    expect(m.at('calls', SAMPLES)).toBeNaN();
    expect(m.summary('calls')).toEqual({ now: SAMPLES + 99, min: 100, mean: 100 + (SAMPLES - 1) / 2, max: SAMPLES + 99 });
    expect(m.at('tick', 0)).toBe(1.5);
    e.timing.ticks = 0;
    record(m, e);
    expect(m.at('tick', 0)).toBeNaN();
  });

  it('does not count the pause before the first frames as a slow frame', () => {
    const m = new Metrics();
    const e = engine(sim);
    e.timing.frame = 5000;
    record(m, e, 3);
    e.timing.frame = 16;
    record(m, e, 20);
    expect(m.summary('frame').max).toBe(16);
    m.resume();
    e.timing.frame = 9000;
    record(m, e);
    e.timing.frame = 16;
    record(m, e, 5);
    expect(m.summary('frame').max).toBe(16);
    e.timing.frame = 300;
    record(m, e);
    expect(m.summary('frame').max).toBe(300);
  });

  it('counts the contacts of the last second', () => {
    const m = new Metrics();
    const e = engine(sim);
    record(m, e, 10);
    for (let k = 0; k < 3; k++) sim.events.push(EventType.NEAR_MISS, 0, 0, 1, 0, 0, 0, 1);
    sim.events.push(EventType.DRONE_STATIC, 0, 0, -1, 0, 0, 0, 1);
    record(m, e);
    expect([m.at('misses', 0), m.at('hits', 0)]).toEqual([3, 1]);
    record(m, e, 59);
    expect(m.at('misses', 0)).toBe(3);
    record(m, e);
    expect([m.at('misses', 0), m.at('hits', 0)]).toEqual([0, 0]);
  });

  it('starts the curves of a drone afresh when another one is selected', () => {
    const m = new Metrics();
    const e = engine(sim);
    const [a, b] = list(sim.drones);
    e.selectedDrone = a;
    record(m, e, 50);
    expect(m.at('altitude', 49)).toBeCloseTo(sim.c.transform.py[a], 4);
    e.selectedDrone = b;
    record(m, e, 2);
    expect(m.at('altitude', 1)).toBeCloseTo(sim.c.transform.py[b], 4);
    expect(m.at('altitude', 2)).toBeNaN();
  });

  it('gives the charts round upper ends', () => {
    for (let n = 0; n < 200; n++) {
      const v = 10 ** between(-3, 7);
      const top = nice(v);
      expect(top).toBeGreaterThanOrEqual(v);
      expect(top).toBeLessThanOrEqual(2.6 * v);
      expect(Number((top / 10 ** Math.floor(Math.log10(top) + 1e-9)).toFixed(6)) % 0.5).toBe(0);
    }
  });
});

describe('a gesture that is called off', () => {
  it('leaves neither an undo nor a redo behind', () => {
    let value = 0;
    const add = (n: number): EditorCommand & { n: number } => ({
      label: 'Add', n,
      execute() { value += this.n; },
      undo() { value -= this.n; },
      absorb(next) {
        this.n += (next as { n: number } & EditorCommand).n;
        return true;
      },
    });
    const h = new History();
    h.run(add(1));
    h.run(add(10), true);
    h.run(add(100), true);
    expect([value, h.size]).toEqual([111, 2]);
    h.cancel();
    expect([value, h.size, h.undoLabel, h.redoLabel]).toEqual([1, 1, 'Add', null]);
  });
});
