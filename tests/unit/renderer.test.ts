import type { BufferGeometry } from 'three';
import { Matrix4, PerspectiveCamera, Vector3, Vector4 } from 'three';
import { describe, expect, it } from 'vitest';
import { NavState } from '../../src/engine/ai/missionManager';
import { Quat, Rng, Vec3 } from '../../src/engine/core/math';
import { VEHICLES } from '../../src/engine/physics/vehiclePhysics';
import { SOLID } from '../../src/engine/physics/staticWorld';
import { Light, CYCLE_TICKS, GREEN_TICKS, YELLOW_TICKS } from '../../src/engine/procedural/trafficLightSystem';
import { AIR, Atmosphere } from '../../src/engine/renderer/atmosphere';
import { CAMERA_MODES, CameraInput, CameraRigs } from '../../src/engine/renderer/cameraRigs';
import { signalShift } from '../../src/engine/renderer/cityLayers';
import { BuildingBoxes, buildGround, buildWater, KERB_HEIGHT } from '../../src/engine/renderer/cityMeshBuilder';
import { occupancy } from '../../src/engine/renderer/cityRenderer';
import { Daylight, HARMONICS, harmonic, sunDirection } from '../../src/engine/renderer/daylight';
import { DEBUG_LAYERS, DebugVisualizer } from '../../src/engine/renderer/debugVisualizer';
import type { DebugLayer } from '../../src/engine/renderer/debugVisualizer';
import { FleetLayer } from '../../src/engine/renderer/fleetLayer';
import { instanced, InstanceList } from '../../src/engine/renderer/instances';
import { Materials } from '../../src/engine/renderer/materials';
import { droneModel, farDroneModel, farVehicleModel, lampModel, rotorModel, signalModel, treeModel, vehicleModel } from '../../src/engine/renderer/models';
import { reflectCamera } from '../../src/engine/renderer/renderPipeline';
import { SharedUniforms } from '../../src/engine/renderer/shared';
import { ResolutionGovernor } from '../../src/engine/renderer/resolution';
import { sliceSphere, splitDepths } from '../../src/engine/renderer/shadowCascades';
import { Stage } from '../../src/engine/renderer/stage';
import { Simulation } from '../../src/engine/simulation';
import { at, list, run, until } from '../helpers/sim';

const air = new Atmosphere();
const CITY = { seed: 5, blocksX: 8, blocksZ: 8 };

interface Triangle { readonly p: Vector3[]; readonly normal: Vector3; readonly given: Vector3; readonly area: number }

function triangles(g: BufferGeometry): Triangle[] {
  const position = g.getAttribute('position');
  const normal = g.getAttribute('normal');
  const index = g.getIndex();
  const n = index ? index.count : position.count;
  const out: Triangle[] = [];
  for (let k = 0; k < n; k += 3) {
    const v = [0, 1, 2].map((j) => (index ? index.getX(k + j) : k + j));
    const p = v.map((i) => new Vector3().fromBufferAttribute(position, i));
    const c = new Vector3().subVectors(p[1], p[0]).cross(new Vector3().subVectors(p[2], p[0]));
    const given = new Vector3();
    if (normal as unknown) for (const i of v) given.add(new Vector3().fromBufferAttribute(normal, i));
    out.push({ p, normal: c.clone().normalize(), given: given.normalize(), area: c.length() / 2 });
  }
  return out;
}

/** Every triangle shows its front to the side to which its normals point. */
function expectFacing(g: BufferGeometry, least = 0.5, name = ''): Triangle[] {
  const all = triangles(g);
  expect(all.length).toBeGreaterThan(0);
  for (const t of all) {
    expect(t.area).toBeGreaterThan(1e-9);
    expect(t.normal.dot(t.given), name).toBeGreaterThan(least);
  }
  return all;
}

describe('atmosphere and daylight', () => {
  it('lets less blue than red through, less from a low sun, and nothing from below the horizon', () => {
    const r = AIR.ground + AIR.observer;
    const c = new Vec3();
    let last = 1;
    for (const mu of [1, 0.7, 0.4, 0.2, 0.1, 0.05, 0.02]) {
      air.light(r, mu, c);
      expect(c.x).toBeGreaterThan(c.y);
      expect(c.y).toBeGreaterThan(c.z);
      expect(c.z).toBeGreaterThanOrEqual(0);
      expect(c.x).toBeLessThan(last);
      last = c.x;
    }
    expect(air.light(r, -0.2, c).length()).toBe(0);
  });

  it('gives a finite sky without negative light at any time and in any direction', () => {
    const day = new Daylight(air);
    const rng = new Rng(3);
    const v = new Vec3();
    const c = new Vec3();
    for (let time = 0; time < 24; time += 0.4) {
      day.update(time, rng.chance(0.5) ? 0 : rng.next());
      expect(day.sun.length()).toBeCloseTo(1, 9);
      expect(day.key.y).toBeGreaterThan(-0.02);
      for (let k = 0; k < 12; k++) {
        const y = rng.next();
        const a = rng.range(0, 6.3);
        const s = Math.sqrt(1 - y * y);
        day.sky(v.set(s * Math.cos(a), y, s * Math.sin(a)), c);
        for (const x of [c.x, c.y, c.z]) {
          expect(Number.isFinite(x)).toBe(true);
          expect(x).toBeGreaterThanOrEqual(0);
        }
      }
    }
  });

  it('is blue overhead at noon and red where the sun sets', () => {
    const day = new Daylight(air);
    const c = new Vec3();
    day.update(12, 0);
    expect(day.night).toBe(0);
    day.sky(new Vec3(0, 1, 0), c);
    expect(c.z).toBeGreaterThan(1.8 * c.x);
    let time = 12;
    while (sunDirection(time, c).y > 0.01) time += 0.01;
    day.update(time, 0);
    day.sky(new Vec3(day.sun.x, 0.03, day.sun.z).normalize(), c);
    expect(c.x).toBeGreaterThan(1.5 * c.z);
    day.update(0, 0);
    expect(day.night).toBe(1);
  });

  it('never lights a surface with less than nothing, whatever its direction', () => {
    const day = new Daylight(air);
    const rng = new Rng(8);
    for (let time = 0; time < 24; time += 0.5) {
      day.update(time, rng.chance(0.3) ? 1 : 0);
      for (let k = 0; k < 40; k++) {
        const n = new Vec3(rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)).normalize();
        for (let ch = 0; ch < 3; ch++) expect(evaluate(day.ambient, ch, n)).toBeGreaterThanOrEqual(0);
      }
    }
  });

  it('projects the sky onto the harmonics: they give the same light as a sum over all directions', () => {
    const day = new Daylight(air);
    // Overcast, so that nothing but sky and ground contributes. Colour is compared as brightness, which white balance keeps.
    day.update(11, 1);
    const n = 4000;
    const c = new Vec3();
    const v = new Vec3();
    const sum = { x: 0, y: 0, z: 0 };
    for (let i = 0; i < n; i++) {
      const y = (i + 0.5) / n;
      const s = Math.sqrt(1 - y * y);
      day.sky(v.set(s * Math.cos(i * 2.4), y, s * Math.sin(i * 2.4)), c);
      const w = (2 * v.y) / n;
      sum.x += c.x * w;
      sum.y += c.y * w;
      sum.z += c.z * w;
    }
    const up = [0, 1, 2].map((ch) => evaluate(day.ambient, ch, new Vec3(0, 1, 0)));
    const luminance = (r: number, g: number, b: number): number => 0.2126 * r + 0.7152 * g + 0.0722 * b;
    expect(luminance(up[0], up[1], up[2]) / luminance(sum.x, sum.y, sum.z)).toBeGreaterThan(0.95);
    expect(luminance(up[0], up[1], up[2]) / luminance(sum.x, sum.y, sum.z)).toBeLessThan(1.05);
  });

  it('keeps the share of lit rooms continuous around the clock', () => {
    for (let h = 0; h < 24; h += 0.05) {
      expect(occupancy(h)).toBeGreaterThan(0.1);
      expect(occupancy(h)).toBeLessThan(0.7);
      expect(Math.abs(occupancy(h + 0.05) - occupancy(h))).toBeLessThan(0.02);
    }
  });
});

function evaluate(sh: Float32Array, channel: number, n: Vec3): number {
  let sum = 0;
  for (let k = 0; k < HARMONICS; k++) sum += sh[k * 3 + channel] * harmonic(k, n.x, n.y, n.z);
  return sum;
}

describe('shadow cascades', () => {
  it('splits the view without gaps, and every slice fits into its sphere', () => {
    for (const [near, far] of [[1, 520], [30, 520], [400, 1700]]) {
      const d = splitDepths(near, far, 3);
      expect(d[0]).toBeCloseTo(near, 9);
      expect(d[3]).toBeCloseTo(far, 9);
      for (let i = 0; i < 3; i++) {
        expect(d[i + 1]).toBeGreaterThan(d[i]);
        for (const k of [0.3, 0.95, 2.4]) {
          const s = sliceSphere(d[i], d[i + 1], k);
          for (const z of [d[i], d[i + 1]]) expect(Math.hypot(z - s.depth, z * k)).toBeLessThanOrEqual(s.radius * (1 + 1e-9));
          // No larger than a sphere around both ends would have to be.
          expect(s.radius).toBeLessThanOrEqual(Math.hypot((d[i + 1] - d[i]) / 2, d[i + 1] * k) + 1e-9);
        }
      }
    }
  });
});

describe('city meshes', () => {
  const sim = new Simulation({ city: CITY, drones: 0, vehicles: 0 });

  it('covers the whole island with ground exactly once', () => {
    const { city, graph } = sim;
    const flat = expectFacing(buildGround(city, graph)).filter((t) => t.normal.y > 0.99);
    const area = flat.reduce((sum, t) => sum + t.area, 0);
    expect(area / (4 * city.halfX * city.halfZ)).toBeCloseTo(1, 5);
    const rng = new Rng(1);
    for (let k = 0; k < 600; k++) {
      const x = rng.range(-city.halfX, city.halfX);
      const z = rng.range(-city.halfZ, city.halfZ);
      let covered = 0;
      for (const { p } of flat) {
        const side = (a: Vector3, b: Vector3): number => (b.z - a.z) * (x - a.x) - (b.x - a.x) * (z - a.z);
        if (side(p[0], p[1]) >= 0 && side(p[1], p[2]) >= 0 && side(p[2], p[0]) >= 0) covered++;
      }
      expect(covered).toBe(1);
    }
  });

  it('puts the lanes on the street and the buildings on the blocks', () => {
    const flat = triangles(buildGround(sim.city, sim.graph)).filter((t) => t.normal.y > 0.99);
    const heightAt = (x: number, z: number): number => {
      for (const { p } of flat) {
        const side = (a: Vector3, b: Vector3): number => (b.z - a.z) * (x - a.x) - (b.x - a.x) * (z - a.z);
        if (side(p[0], p[1]) >= -1e-6 && side(p[1], p[2]) >= -1e-6 && side(p[2], p[0]) >= -1e-6) return p[0].y;
      }
      return NaN;
    };
    const point = { x: 0, z: 0, tx: 0, tz: 0 };
    for (const s of sim.graph.segments) {
      s.sample(s.length / 2, point);
      expect(heightAt(point.x, point.z)).toBe(0);
    }
    for (const b of sim.city.buildings) expect(heightAt(b.x, b.z)).toBeCloseTo(KERB_HEIGHT, 6);
  });

  it('draws water that faces up all around the island', () => {
    const g = buildWater(sim.city);
    for (const t of triangles(g)) expect(t.normal.y).toBeCloseTo(1, 9);
  });

  it('draws one box per collider, with the same place and size, also after edits', () => {
    const s = new Simulation({ city: CITY, drones: 0, vehicles: 0 });
    const boxes = new BuildingBoxes();
    const check = (): void => {
      expect(boxes.update(s.statics, s.c)).toBe(true);
      expect(boxes.update(s.statics, s.c)).toBe(false);
      const { statics: w } = s;
      const center = boxes.geometry.getAttribute('iCenter');
      const half = boxes.geometry.getAttribute('iHalf');
      let n = 0;
      for (let i = 0; i < w.highWater; i++) {
        if (w.alive[i] === 0 || w.owner[i] < 0 || (w.flags[i] & SOLID) === 0) continue;
        expect([center.getX(n), center.getY(n), center.getZ(n), half.getX(n), half.getY(n), half.getZ(n)])
          .toEqual([w.cx[i], w.cy[i], w.cz[i], w.hx[i], w.hy[i], w.hz[i]].map(Math.fround));
        n++;
      }
      expect(boxes.geometry.instanceCount).toBe(n);
    };
    check();
    s.addZone({ x: 0, y: 0, z: 0, yaw: 0, w: 40, h: 60, d: 40 });
    const added = Array.from({ length: 40 }, (_, k) => s.addBuilding({ x: 12 * k - 240, y: 0, z: 9, yaw: 0.3, w: 10, h: 30, d: 10, style: k % 7, seed: k, district: 0 }));
    check();
    for (const e of added) s.remove(e);
    check();
    for (const t of triangles(boxes.geometry)) expect(t.normal.dot(t.given)).toBeCloseTo(1, 6);
  });
});

describe('models', () => {
  it('turns every face outwards', () => {
    VEHICLES.forEach((s, k) => expectFacing(vehicleModel(k, s), 0.3, s.name));
    const all = { farVehicleModel, droneModel, farDroneModel, rotorModel, nearTree: () => treeModel(true), farTree: () => treeModel(false), nearLamp: () => lampModel(true), farLamp: () => lampModel(false), signalModel };
    for (const [name, build] of Object.entries(all)) expectFacing(build(), 0.3, name);
  });

  it('makes vehicles as large as their colliders', () => {
    VEHICLES.forEach((s, kind) => {
      const g = vehicleModel(kind, s);
      g.computeBoundingBox();
      const { min, max } = g.boundingBox ?? { min: new Vector3(), max: new Vector3() };
      expect(max.z).toBeLessThanOrEqual(s.length / 2 + 0.03);
      expect(max.z - min.z).toBeGreaterThan(s.length - 0.06);
      expect(max.x - min.x).toBeGreaterThan(s.width - 0.06);
      expect(max.x - min.x).toBeLessThan(s.width + 0.06);
      expect(max.y).toBeCloseTo(s.height, 1);
      expect(min.y).toBeGreaterThan(-0.03);
      expect(min.y).toBeLessThan(0.05);
    });
  });
});

describe('instance lists', () => {
  it('keep what has been written when they grow', () => {
    const g = instanced(rotorModel());
    const l = new InstanceList([['a', 3], ['b', 2]], 4, [g]);
    for (let round = 0; round < 2; round++) {
      l.begin();
      for (let i = 0; i < 77; i++) {
        const o = l.next();
        for (let k = 0; k < 5; k++) l.data[o + k] = i * 10 + k + round;
      }
      l.end();
      expect(g.instanceCount).toBe(77);
      for (let i = 0; i < 77; i++) {
        expect(g.getAttribute('a').getZ(i)).toBe(i * 10 + 2 + round);
        expect(g.getAttribute('b').getY(i)).toBe(i * 10 + 4 + round);
      }
    }
  });
});

describe('signals', () => {
  it('show in the picture what the traffic obeys', () => {
    const sim = new Simulation({ city: CITY, drones: 0, vehicles: 0 });
    const { lights } = sim.traffic;
    for (const j of sim.graph.junctions) {
      if (!j.signalled) continue;
      for (let d = 0; d < 4; d++) for (let tick = 0; tick < 2 * CYCLE_TICKS; tick += 37) {
        // The same arithmetic as in the shader.
        const t = (tick + signalShift(lights.offset[j.id], d)) % CYCLE_TICKS;
        expect(t < GREEN_TICKS ? Light.GREEN : t < GREEN_TICKS + YELLOW_TICKS ? Light.YELLOW : Light.RED).toBe(lights.light(j.id, d, tick));
      }
    }
  });
});

describe('resolution', () => {
  const feed = (g: ResolutionGovernor, frame: number, cpu: number, n = 400): number => {
    for (let k = 0; k < n; k++) g.sample(frame, cpu);
    return g.scale;
  };
  it('falls only while the graphics card is what takes the time', () => {
    expect(feed(new ResolutionGovernor(), 16.7, 3)).toBe(1);
    expect(feed(new ResolutionGovernor(), 40, 35)).toBe(1);
    expect(feed(new ResolutionGovernor(), 1000, 3)).toBe(1);
    const g = new ResolutionGovernor();
    expect(feed(g, 60, 3, 45)).toBe(0.8);
    expect(feed(g, 60, 3)).toBe(0.5);
    g.reset();
    expect(g.scale).toBe(1);
  });
});

describe('mirror', () => {
  it('sees a point where the camera sees its mirror image', () => {
    const rng = new Rng(4);
    for (let k = 0; k < 200; k++) {
      const view = new PerspectiveCamera(50, 1.6, 0.5, 5000);
      view.position.set(rng.range(-50, 50), rng.range(1, 80), rng.range(-50, 50));
      view.lookAt(rng.range(-50, 50), rng.range(0, 60), rng.range(-50, 50));
      view.updateMatrixWorld();
      view.updateProjectionMatrix();
      const out = new PerspectiveCamera();
      const lookup = new Matrix4();
      reflectCamera(view, out, lookup);
      expect(out.matrixWorld.determinant()).toBeCloseTo(1, 6);
      const p = new Vector3(rng.range(-50, 50), rng.range(0, 30), rng.range(-50, 50));
      const direct = new Vector4(p.x, -p.y, p.z, 1).applyMatrix4(view.matrixWorldInverse).applyMatrix4(view.projectionMatrix);
      const mirrored = new Vector4(p.x, p.y, p.z, 1).applyMatrix4(out.matrixWorldInverse).applyMatrix4(out.projectionMatrix);
      expect(mirrored.w).toBeCloseTo(direct.w, 4);
      expect(mirrored.y).toBeCloseTo(direct.y, 4);
      expect(mirrored.x).toBeCloseTo(-direct.x, 4);
      const uv = new Vector4(p.x, p.y, p.z, 1).applyMatrix4(lookup);
      expect(uv.x).toBeCloseTo((mirrored.x + mirrored.w) / 2, 4);
    }
  });
});

describe('cameras', () => {
  const sim = run(new Simulation({ city: CITY, drones: 8, vehicles: 20 }), 500);
  const forward = (r: CameraRigs): Vector3 => r.camera.getWorldDirection(new Vector3());

  it('look at the target from the orbit and never go under the ground', () => {
    const rigs = new CameraRigs();
    const input = new CameraInput();
    const rng = new Rng(2);
    for (let k = 0; k < 400; k++) {
      input.turnX = rng.range(-90, 90);
      input.turnY = rng.range(-90, 90);
      input.wheel = rng.range(-2, 2);
      rigs.update(1 / 60, input, sim, 1);
      expect(rigs.camera.position.y).toBeGreaterThanOrEqual(0.8);
      expect(rigs.camera.quaternion.length()).toBeCloseTo(1, 9);
    }
    rigs.lookAt(30, 10, -20, 100);
    rigs.pitch = 0.5;
    rigs.snap();
    rigs.update(1 / 60, input, sim, 1);
    const to = new Vector3(30, 10, -20).sub(rigs.camera.position);
    expect(to.length()).toBeCloseTo(100, 6);
    expect(to.normalize().dot(forward(rigs))).toBeCloseTo(1, 9);
  });

  it('fly where they look with W, to the right with D and up with E', () => {
    const rigs = new CameraRigs();
    const input = new CameraInput();
    rigs.update(1 / 60, input, sim, 1);
    rigs.setMode('fly', sim);
    for (const [key, axis] of [['KeyW', (): Vector3 => forward(rigs)], ['KeyD', (): Vector3 => new Vector3(1, 0, 0).applyQuaternion(rigs.camera.quaternion)], ['KeyE', (): Vector3 => new Vector3(0, 1, 0)]] as const) {
      for (let k = 0; k < 90; k++) rigs.update(1 / 60, input, sim, 1);
      const from = rigs.camera.position.clone();
      input.keys.add(key);
      for (let k = 0; k < 60; k++) rigs.update(1 / 60, input, sim, 1);
      input.keys.clear();
      const moved = rigs.camera.position.clone().sub(from);
      expect(moved.length()).toBeGreaterThan(20);
      expect(moved.normalize().dot(axis())).toBeGreaterThan(0.999);
    }
  });

  it('change between all modes without a jump into nowhere', () => {
    const rigs = new CameraRigs();
    const input = new CameraInput();
    const rng = new Rng(9);
    for (let k = 0; k < 60; k++) {
      const before = rigs.camera.position.clone();
      const mode = rng.pick(CAMERA_MODES);
      const free = (mode === 'orbit' || mode === 'fly') && mode !== rigs.mode && k > 0;
      rigs.setMode(mode, sim);
      rigs.update(1 / 60, input, sim, 1);
      // From any view the free cameras take over where the last one was.
      if (free && forward(rigs).y < -0.03 && before.y > 1) expect(rigs.camera.position.distanceTo(before)).toBeLessThan(12);
      expect(Number.isFinite(rigs.camera.position.length())).toBe(true);
      sim.step();
    }
  });

  it('sit in the nose of the drone, or behind it but not inside a wall', () => {
    const i = until(sim, (d) => sim.c.nav.state[d] === NavState.CRUISE);
    const rigs = new CameraRigs();
    const input = new CameraInput();
    rigs.subject = i;
    rigs.setMode('fpv', sim);
    const q = new Quat();
    const p = new Vec3();
    for (let k = 0; k < 600; k++) {
      sim.step();
      rigs.update(1 / 60, input, sim, 1);
      sim.history.sample(i, 1, p, q);
      const nose = q.rotate(new Vec3(0, 0, 1), new Vec3());
      const f = forward(rigs);
      expect(f.x * nose.x + f.y * nose.y + f.z * nose.z).toBeCloseTo(Math.cos((12 * Math.PI) / 180), 6);
      expect(rigs.camera.position.distanceTo(new Vector3(p.x, p.y, p.z))).toBeLessThan(0.4);
    }
    rigs.setMode('follow', sim);
    let close = 0;
    for (let k = 0; k < 2500; k++) {
      sim.step();
      // Far out and turning all the time, so that walls keep getting in the way.
      input.turnX = 9;
      input.turnY = 40 * Math.sin(k / 50);
      input.wheel = k < 60 ? 1 : 0;
      rigs.update(1 / 60, input, sim, 1);
      const c = rigs.camera.position;
      if (at(sim, i).distanceTo(new Vec3(c.x, c.y, c.z)) < 100) close++;
      expect(sim.statics.corridorBlocked(at(sim, i), new Vec3(c.x, c.y, c.z), 0.02, SOLID)).toBe(false);
    }
    expect(close).toBeGreaterThan(100);
  });

  it('let go of a drone that is gone', () => {
    const rigs = new CameraRigs();
    const input = new CameraInput();
    rigs.setMode('follow', sim);
    rigs.update(1 / 60, input, sim, 1);
    const first = rigs.subject;
    expect(first).toBeGreaterThanOrEqual(0);
    sim.remove(sim.world.entityAt(first));
    rigs.update(1 / 60, input, sim, 1);
    expect(rigs.subject).not.toBe(first);
    const empty = new Simulation({ city: CITY, drones: 0, vehicles: 0 });
    rigs.update(1 / 60, input, empty, 1);
    expect(rigs.subject).toBe(-1);
  });
});

describe('moving things and debug views', () => {
  const sim = run(new Simulation({ city: CITY, drones: 12, vehicles: 60 }), 900);

  it('draw every vehicle and every drone once, and leave nothing behind', () => {
    const stage = new Stage();
    const fleet = new FleetLayer(sim, stage, new Materials(new SharedUniforms()));
    const count = (names: readonly string[]): number => stage.main.children.reduce((sum, m) => {
      const g = (m as unknown as { geometry: { instanceCount: number; attributes: Record<string, unknown> } }).geometry;
      return names.every((n) => n in g.attributes) ? sum + g.instanceCount : sum;
    }, 0);
    fleet.update(1, 0, new Vec3(0, 50, 0), 1);
    expect(count(['aPart']) - count(['iRotor'])).toBe(sim.drones.count + sim.traffic.vehicles.count);
    fleet.hidden = list(sim.drones)[0];
    fleet.update(1, 0, new Vec3(0, 50, 0), 1);
    expect(count(['aPart']) - count(['iRotor'])).toBe(sim.drones.count + sim.traffic.vehicles.count - 1);
    fleet.dispose();
    for (const s of [stage.main, stage.mirror, stage.casters]) expect(s.children.length).toBe(0);
  });

  it('show each layer on its own with finite numbers and take their meshes away again', () => {
    const stage = new Stage();
    const show = Object.fromEntries(DEBUG_LAYERS.map((l) => [l, false])) as Record<DebugLayer, boolean>;
    const debug = new DebugVisualizer(sim, stage, new Materials(new SharedUniforms()), show);
    const meshes = (): { visible: boolean; geometry: BufferGeometry & { instanceCount: number } }[] => stage.main.children as never;
    const drawn = (): number => meshes().filter((m) => m.visible).reduce((sum, m) => sum + m.geometry.instanceCount, 0);
    const focus = new Vec3(20, 40, 10);
    debug.update(focus, -1, 1);
    expect(drawn()).toBe(0);
    for (const layer of DEBUG_LAYERS) {
      show[layer] = true;
      debug.update(focus, -1, 0.5);
      expect(drawn(), layer).toBeGreaterThan(10);
      expect(meshes().filter((m) => m.visible).length).toBeLessThanOrEqual(4);
      for (const m of meshes()) {
        if (!m.visible) continue;
        const a = m.geometry.getAttribute('iColor') as unknown as { data: { array: Float32Array; stride: number } };
        expect(a.data.array.subarray(0, m.geometry.instanceCount * a.data.stride).every(Number.isFinite), layer).toBe(true);
      }
      show[layer] = false;
    }
    debug.update(focus, -1, 1);
    expect(drawn()).toBe(0);
    debug.dispose();
    expect(stage.main.children.length).toBe(0);
  });
});
