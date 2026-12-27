import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import type { Page } from '@playwright/test';
import { expect, frames, heap, SOFTWARE, test } from './studio';

/** Measurements for README and PROGRESS, one file per run. */
const results: Record<string, unknown> = {};
test.afterAll(() => {
  mkdirSync('artifacts', { recursive: true });
  writeFileSync(`artifacts/benchmark-${test.info().workerIndex}.json`, JSON.stringify(results, null, 2));
});

const LAYERS = ['BVH boxes', 'Octree: occupied', 'Octree: free', 'Flight paths', 'LiDAR fan', 'Forces and velocity', 'Lanes and signals', 'Wind field'];

/** Centre of something in the city on the page, or null if the camera does not see it. */
async function onScreen(page: Page, x: number, y: number, z: number): Promise<{ x: number; y: number } | null> {
  const box = await page.getByLabel('City', { exact: true }).boundingBox();
  if (!box) throw new Error('no canvas');
  const p = await page.evaluate(([px, py, pz]) => {
    const engine = window.__VECTRA__;
    if (!engine) throw new Error('no engine');
    const { camera } = engine.rigs;
    const v = camera.position.clone().set(px, py, pz).project(camera);
    return [(v.x + 1) / 2, (1 - v.y) / 2, v.z];
  }, [x, y, z] as const);
  if (p[2] > 1 || p[0] < 0 || p[0] > 1 || p[1] < 0 || p[1] > 1) return null;
  return { x: box.x + p[0] * box.width, y: box.y + p[1] * box.height };
}

test('a living city: within budget, and everything moves without jumps', async ({ studio }) => {
  const r = await studio.evaluate(async (count) => {
    const engine = window.__VECTRA__;
    if (!engine) throw new Error('no engine');
    const { sim, view } = engine;
    const { transform: t, body, vehicle } = sim.c;
    const gl = view.renderer.getContext();
    const info = gl.getExtension('WEBGL_debug_renderer_info');
    const start = new Map<number, [number, number]>();
    const last = new Map<number, { tick: number; x: number; y: number; z: number }>();
    const first = sim.tick;
    let [calls, jump, broken] = [0, 0, 0];
    for (let k = 0; k < count; k++) {
      await new Promise(requestAnimationFrame);
      calls = Math.max(calls, view.stats.calls);
      const { indices, count: movers } = sim.movers.refresh();
      for (let m = 0; m < movers; m++) {
        const i = indices[m];
        const e = sim.world.entityAt(i);
        const now = { tick: sim.tick, x: t.px[i], y: t.py[i], z: t.pz[i] };
        if (!Number.isFinite(now.x + now.y + now.z)) broken++;
        const before = last.get(e);
        const speed = Math.max(15, vehicle.present[i] === 1 ? 1.5 * vehicle.v[i] : 1.5 * Math.hypot(body.vx[i], body.vy[i], body.vz[i]));
        // How much farther something went than it can.
        if (before) jump = Math.max(jump, Math.hypot(now.x - before.x, now.y - before.y, now.z - before.z) - ((now.tick - before.tick) * speed) / 60);
        else start.set(e, [now.x, now.z]);
        last.set(e, now);
      }
    }
    let moved = 0;
    for (const [e, p] of start) {
      const q = last.get(e);
      if (q && Math.hypot(q.x - p[0], q.z - p[1]) > 2) moved++;
    }
    return {
      calls, jump, broken, moved, ticks: sim.tick - first,
      buildings: sim.buildings.refresh().count, drones: sim.drones.refresh().count, vehicles: sim.traffic.vehicles.refresh().count,
      gpu: info ? String(gl.getParameter(info.UNMASKED_RENDERER_WEBGL)) : 'unknown', error: gl.getError(),
    };
  }, SOFTWARE ? 60 : 300);
  results['city'] = r;
  expect(r.calls).toBeGreaterThan(10);
  expect(r.calls).toBeLessThan(150);
  expect(r.buildings).toBeGreaterThanOrEqual(500);
  expect(r.vehicles).toBeGreaterThanOrEqual(100);
  expect(r.drones).toBeGreaterThanOrEqual(30);
  expect(r.broken).toBe(0);
  expect(r.jump).toBeLessThanOrEqual(1e-6);
  expect(r.ticks).toBeGreaterThan(SOFTWARE ? 20 : 240);
  expect(r.moved).toBeGreaterThan(50);
  expect(r.error).toBe(0);
});

test('sixty frames per second, little garbage', async ({ studio }) => {
  test.skip(SOFTWARE, 'means nothing without a GPU');
  await frames(studio, 120);
  const cdp = await studio.context().newCDPSession(studio);
  const run = (): Promise<{ median: number; p95: number; p99: number; worst: number; slow: number; tick: number; calls: number; triangles: number }> => studio.evaluate(async () => {
    const engine = window.__VECTRA__;
    if (!engine) throw new Error('no engine');
    const ms: number[] = [];
    const tick: number[] = [];
    let last = await new Promise<number>(requestAnimationFrame);
    for (let k = 0; k < 480; k++) {
      const now = await new Promise<number>(requestAnimationFrame);
      ms.push(now - last);
      last = now;
      if (engine.timing.ticks > 0) tick.push(engine.timing.simulation / engine.timing.ticks);
    }
    const sorted = [...ms].sort((a, b) => a - b);
    return {
      median: sorted[240], p95: sorted[456], p99: sorted[475], worst: sorted[479], slow: ms.filter((v) => v > 25).length,
      tick: tick.reduce((a, b) => a + b, 0) / tick.length, calls: engine.view.stats.calls, triangles: engine.view.stats.triangles,
    };
  });
  const plain = await run();
  await cdp.send('HeapProfiler.startSampling', { samplingInterval: 4096, includeObjectsCollectedByMajorGC: true, includeObjectsCollectedByMinorGC: true });
  await frames(studio, 240);
  const { profile } = await cdp.send('HeapProfiler.stopSampling');
  const garbage = profile.samples.reduce((sum, s) => sum + s.size, 0) / 240;
  results['frames'] = { ...plain, garbagePerFrame: Math.round(garbage) };
  expect(plain.median).toBeLessThan(17.5);
  expect(plain.p95).toBeLessThan(18.5);
  expect(plain.tick).toBeLessThan(4);
  expect(garbage).toBeLessThan(150_000);
});

test('the sky on the GPU is the sky that lights the city', async ({ studio }) => {
  const r = await studio.evaluate(async () => {
    const engine = window.__VECTRA__;
    if (!engine) throw new Error('no engine');
    const { view, sim } = engine;
    const { target } = view.sky;
    const half = (h: number): number => {
      const e = (h >> 10) & 31;
      const m = h & 1023;
      return (h & 0x8000 ? -1 : 1) * (e === 0 ? m * 2 ** -24 : e === 31 ? NaN : (1 + m / 1024) * 2 ** (e - 15));
    };
    const out: { time: number; mean: number; worst: number; brightest: number }[] = [];
    for (const time of [12, 7, 18.6, 19.4, 0]) {
      Object.assign(sim.environment, { time, cycle: false, rain: false });
      for (let k = 0; k < 4; k++) await new Promise(requestAnimationFrame);
      const texels = new Uint16Array(4 * target.width * target.height);
      view.renderer.readRenderTargetPixels(target, 0, 0, target.width, target.height, texels);
      const { sun, sunlight, moonlight, air } = view.daylight;
      const flat = Math.hypot(sun.x, sun.z);
      const [sx, sz] = flat > 1e-9 ? [sun.x / flat, sun.z / flat] : [1, 0];
      const c = sun.clone();
      const v = sun.clone();
      let [sum, n, worst, brightest] = [0, 0, 0, 0];
      const pairs: [number, number][] = [];
      for (let j = 68; j < 128; j += 5) {
        for (let i = 0; i < 128; i += 7) {
          const e = (j / 127) * 2 - 1;
          const elevation = e * e * 0.5 * Math.PI;
          const azimuth = (i / 127) ** 2 * Math.PI;
          const [ch, cv] = [Math.cos(elevation), Math.sin(elevation)];
          v.set(ch * (Math.cos(azimuth) * sx - Math.sin(azimuth) * sz), cv, ch * (Math.cos(azimuth) * sz + Math.sin(azimuth) * sx));
          air.radiance(v, sun, sunlight, moonlight, 32, c);
          const o = 4 * (j * 128 + i);
          pairs.push([half(texels[o]), c.x], [half(texels[o + 1]), c.y], [half(texels[o + 2]), c.z]);
          brightest = Math.max(brightest, c.x, c.y, c.z);
        }
      }
      for (const [a, b] of pairs) {
        const off = Math.abs(a - b) / (Math.abs(b) + 0.02 * brightest);
        sum += off;
        n++;
        worst = Math.max(worst, Number.isFinite(off) ? off : Infinity);
      }
      out.push({ time, mean: sum / n, worst, brightest });
    }
    return out;
  });
  results['sky'] = r;
  for (const s of r) {
    expect(s.brightest).toBeGreaterThan(0);
    expect(s.mean, `mean error at ${s.time} h`).toBeLessThan(0.003);
    // SwiftShader filters textures more coarsely than a graphics card: 1.2 % there, 0.2 % here.
    expect(s.worst, `largest error at ${s.time} h`).toBeLessThan(0.02);
  }
});

test('cameras, overlays, weather', async ({ studio }) => {
  const mode = (): Promise<string | undefined> => studio.evaluate(() => window.__VECTRA__?.rigs.mode);
  for (const [name, key] of [['Free flight', 'fly'], ['Follow drone', 'follow'], ['Cockpit', 'fpv'], ['Orbit', 'orbit']] as const) {
    await studio.getByRole('toolbar', { name: 'Camera' }).getByRole('button', { name }).click();
    expect(await mode()).toBe(key);
    await frames(studio, 20);
  }
  await studio.getByRole('tab', { name: 'Environment' }).click();
  for (const name of LAYERS) {
    await studio.getByRole('checkbox', { name, exact: true }).check();
    await frames(studio, 3);
  }
  // Follows a drone, so that the views of a single drone have something to show.
  await studio.keyboard.press('3');
  await frames(studio, 30);
  const calls = await studio.evaluate(() => window.__VECTRA__?.view.stats.calls ?? Infinity);
  results['allOverlays'] = { calls };
  expect(calls).toBeLessThan(150);
  expect(await studio.evaluate(() => Object.values(window.__VECTRA__?.view.debug ?? {}))).toEqual(LAYERS.map(() => true));
  for (const name of ['Night', 'Rain', 'Clear day']) {
    await studio.getByRole('button', { name, exact: true }).click();
    await frames(studio, 30);
    // The picture is no single colour.
    const spread = await studio.evaluate(async () => {
      const engine = window.__VECTRA__;
      if (!engine) throw new Error('no engine');
      const small = new OffscreenCanvas(64, 36).getContext('2d', { willReadFrequently: true });
      if (!small) throw new Error('no 2D canvas');
      const old = engine.onDraw;
      await new Promise<void>((done) => {
        requestAnimationFrame(() => {
          engine.advance(1 / 60);
          small.drawImage(engine.view.renderer.domElement, 0, 0, 64, 36);
          done();
        });
      });
      engine.onDraw = old;
      const { data } = small.getImageData(0, 0, 64, 36);
      const l: number[] = [];
      for (let k = 0; k < data.length; k += 4) l.push(0.3 * data[k] + 0.6 * data[k + 1] + 0.1 * data[k + 2]);
      const mean = l.reduce((a, b) => a + b, 0) / l.length;
      return Math.sqrt(l.reduce((a, b) => a + (b - mean) ** 2, 0) / l.length);
    });
    expect(spread, name).toBeGreaterThan(6);
  }
  for (const name of LAYERS) await studio.getByRole('checkbox', { name, exact: true }).uncheck();
});

test('a no-fly zone in the way of a drone: placed by mouse, avoided, undone, redone', async ({ studio }) => {
  // A drone that has a long straight way ahead of it.
  const at = await studio.evaluate(() => {
    const s = window.__STUDIO__;
    if (!s) throw new Error('no studio');
    for (let k = 0; k < 4000; k++) {
      const { sim } = s;
      const { indices, count } = sim.drones.refresh();
      for (let d = 0; d < count; d++) {
        const i = indices[d];
        const path = sim.c.path.get(i);
        const { leg, state } = sim.c.nav;
        if (state[i] !== 2 || !path) continue;
        const o = 3 * leg[i];
        const [dx, dz] = [path[o + 3] - sim.c.transform.px[i], path[o + 5] - sim.c.transform.pz[i]];
        const l = Math.hypot(dx, dz);
        if (l < 160) continue;
        s.setPaused(true);
        const [x, z] = [sim.c.transform.px[i] + (dx / l) * 110, sim.c.transform.pz[i] + (dz / l) * 110];
        s.engine.setCamera('orbit');
        s.engine.rigs.pitch = 1.45;
        s.engine.rigs.lookAt(x, 0, z, 500);
        s.engine.rigs.snap();
        return { i, x, z, zones: sim.zones.refresh().count };
      }
      sim.step();
    }
    throw new Error('no drone is on its way');
  });
  await frames(studio, 3);
  const before = await studio.evaluate(() => window.__STUDIO__?.exportScene());
  await studio.getByRole('button', { name: 'No-fly zone' }).click();
  const p = await onScreen(studio, at.x, 0, at.z);
  if (!p) throw new Error('out of sight');
  await studio.mouse.move(p.x, p.y);
  await studio.mouse.down();
  await studio.mouse.up();
  const zones = (): Promise<number | undefined> => studio.evaluate(() => window.__STUDIO__?.sim.zones.refresh().count);
  expect(await zones()).toBe(at.zones + 1);
  const after = await studio.evaluate(() => window.__STUDIO__?.exportScene());
  await studio.keyboard.press('Control+z');
  expect(await zones()).toBe(at.zones);
  expect(await studio.evaluate(() => window.__STUDIO__?.exportScene())).toBe(before);
  await studio.keyboard.press('Control+Shift+Z');
  expect(await studio.evaluate(() => window.__STUDIO__?.exportScene())).toBe(after);

  const flight = await studio.evaluate(async (i) => {
    const s = window.__STUDIO__;
    if (!s) throw new Error('no studio');
    const { sim } = s;
    const zone = sim.zones.refresh().indices[sim.zones.count - 1];
    const z = sim.c.zone;
    const e = sim.world.entityAt(i);
    const { transform: t } = sim.c;
    let [inside, nearest] = [0, Infinity];
    s.setPaused(false);
    const end = sim.tick + 720;
    while (sim.tick < end && sim.world.isAlive(e)) {
      await new Promise(requestAnimationFrame);
      const [dx, dz] = [t.px[i] - z.x[zone], t.pz[i] - z.z[zone]];
      const [c, n] = [Math.cos(z.yaw[zone]), Math.sin(z.yaw[zone])];
      const out = Math.max(Math.abs(dx * c - dz * n) - z.w[zone] / 2, Math.abs(dx * n + dz * c) - z.d[zone] / 2, t.py[i] - z.y[zone] - z.h[zone]);
      nearest = Math.min(nearest, out);
      if (out < 0) inside++;
    }
    return { inside, nearest, alive: sim.world.isAlive(e) };
  }, at.i);
  results['noFlyZone'] = flight;
  expect(flight.alive).toBe(true);
  expect(flight.inside).toBe(0);
});

test('save to a file and open it again', async ({ studio }) => {
  await frames(studio, 60);
  await studio.keyboard.press('Space');
  await studio.evaluate(() => window.__STUDIO__?.run((c) => c.zone({ x: 20, y: 0, z: 30, yaw: 0.4, w: 30, h: 90, d: 20 })));
  const waiting = studio.waitForEvent('download');
  await studio.getByRole('button', { name: 'Save scene' }).click();
  const file = await (await waiting).path();
  const text = readFileSync(file, 'utf8');
  expect(text).toBe(await studio.evaluate(() => window.__STUDIO__?.exportScene()));

  await studio.evaluate(() => window.__STUDIO__?.generate({ seed: 99, blocksX: 8, blocksZ: 8 }));
  await studio.getByLabel('Scene file').setInputFiles(file);
  await expect.poll(() => studio.evaluate(() => window.__STUDIO__?.sim.city.params.seed)).toBe(1337);
  // Still paused, so nothing has happened since.
  expect(await studio.evaluate(() => window.__STUDIO__?.exportScene())).toBe(text);
  await studio.keyboard.press('Space');
  await frames(studio, 60);

  await studio.getByLabel('Scene file').setInputFiles({ name: 'broken.json', mimeType: 'application/json', buffer: Buffer.from(text.slice(0, 5000)) });
  await expect(studio.getByText('This file is not valid JSON.').first()).toBeVisible();
  expect(await studio.evaluate(() => window.__STUDIO__?.sim.city.params.seed)).toBe(1337);
});

test('five cities in a row leave nothing behind', async ({ studio }) => {
  await studio.getByRole('tab', { name: 'Environment' }).click();
  for (const name of LAYERS) await studio.getByRole('checkbox', { name, exact: true }).check();
  const seed = studio.getByRole('spinbutton', { name: 'Seed' });
  const log: { seed: number; geometries: number; textures: number; programs: number; heap: number }[] = [];
  for (const s of [1, 2, 3, 4, 5, 6]) {
    await seed.fill(String(s));
    await seed.press('Enter');
    await expect.poll(() => studio.evaluate(() => window.__STUDIO__?.sim.city.params.seed)).toBe(s);
    await frames(studio, SOFTWARE ? 10 : 60);
    const n = await studio.evaluate(() => {
      const stats = window.__VECTRA__?.view.stats;
      return { geometries: stats?.geometries ?? NaN, textures: stats?.textures ?? NaN, programs: stats?.programs ?? NaN };
    });
    log.push({ seed: s, ...n, heap: await heap(studio) });
  }
  results['regeneration'] = log;
  const [first] = log;
  for (const n of log) {
    expect([n.geometries, n.textures, n.programs]).toEqual([first.geometries, first.textures, first.programs]);
    // Cities differ in size; a leaked one would add tens of megabytes each time.
    expect(n.heap).toBeLessThan(first.heap + 15e6);
  }
});

test('a lost graphics context comes back', async ({ studio, complaints }) => {
  const r = await studio.evaluate(async () => {
    const engine = window.__VECTRA__;
    if (!engine) throw new Error('no engine');
    const wait = (ms: number): Promise<void> => new Promise((done) => setTimeout(done, ms));
    const ext = engine.view.renderer.getContext().getExtension('WEBGL_lose_context');
    if (!ext) return null;
    const before = { ...engine.view.stats };
    ext.loseContext();
    await wait(400);
    const tick = engine.sim.tick;
    ext.restoreContext();
    await wait(500);
    for (let k = 0; k < 30; k++) await new Promise(requestAnimationFrame);
    return { before, after: { ...engine.view.stats }, ticks: engine.sim.tick - tick, lost: engine.view.renderer.getContext().isContextLost() };
  });
  test.skip(r === null, 'the browser cannot do it');
  expect(r?.lost).toBe(false);
  expect(r?.ticks).toBeGreaterThan(10);
  expect(r?.after.programs).toBe(r?.before.programs);
  expect(r?.after.calls).toBeGreaterThan(10);
  // The browser itself reports the loss, and three.js deletes objects of the old context.
  const rest = complaints.filter((c) => !/context lost|does not belong to this context|object from a different context|CONTEXT_LOST|attempt to delete/i.test(c));
  expect(rest).toEqual([]);
  complaints.length = 0;
});
