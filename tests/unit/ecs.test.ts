import { describe, expect, it } from 'vitest';
import type { System } from '../../src/engine/core/ecs';
import { decodeNumber, encodeNumber, indexOf, Scheduler, World } from '../../src/engine/core/ecs';
import { FIXED_DT, FixedTimestepLoop } from '../../src/engine/core/loop';
import { Rng } from '../../src/engine/core/math';

const makeWorld = (capacity = 4) => {
  const world = new World(capacity);
  const pos = world.defineStore('pos', { x: 'f64', y: 'f64' });
  const tag = world.defineStore('tag', { id: 'i32', on: 'u8' });
  const path = world.defineMap<number[]>('path', { encode: (v) => v, decode: (d) => d as number[] });
  return { world, pos, tag, path };
};

describe('World', () => {
  it('reuses the lowest free index and invalidates stale handles', () => {
    const { world } = makeWorld();
    const [a, b, c] = [world.create(), world.create(), world.create()];
    world.destroy(b);
    world.destroy(a);
    expect(world.isAlive(a)).toBe(false);
    const d = world.create();
    expect(indexOf(d)).toBe(indexOf(a));
    expect(d).not.toBe(a);
    expect(world.isAlive(c)).toBe(true);
    expect(world.destroy(a)).toBe(false);
  });

  it('grows without losing data and keeps queries ascending', () => {
    const { world, pos, tag } = makeWorld(2);
    const q = world.query(pos, tag);
    const ids: number[] = [];
    for (let i = 0; i < 300; i++) {
      const e = world.create();
      pos.x[world.add(pos, e)] = i;
      if (i % 3 === 0) tag.id[world.add(tag, e)] = i;
      ids.push(e);
    }
    world.destroy(ids[3]);
    q.refresh();
    const got = [...q.indices.subarray(0, q.count)];
    expect(got.length).toBe(99);
    expect(got).toEqual([...got].sort((x, y) => x - y));
    for (const i of got) expect(pos.x[i]).toBe(tag.id[i]);
    const before = q.indices;
    expect(q.refresh().indices).toBe(before);
  });

  it('restores a deleted entity bit for bit', () => {
    const { world, pos, path } = makeWorld();
    const e = world.create();
    const i = world.add(pos, e);
    pos.x[i] = Math.PI;
    pos.y[i] = -0;
    path.set(i, [1, 2, 3]);
    const h = world.hash();
    const snap = world.snapshot(e);
    world.destroy(e);
    expect(world.hash()).not.toBe(h);
    world.restore(snap);
    expect(world.hash()).toBe(h);
    expect(world.isAlive(e)).toBe(true);
    expect(Object.is(pos.y[i], -0)).toBe(true);
    world.destroy(e);
    world.create();
    expect(() => world.restore(snap)).toThrow(/in use/);
  });

  it('revertCreate leaves no trace', () => {
    const { world, pos } = makeWorld();
    world.add(pos, world.create());
    const before = JSON.stringify(world.serialize());
    const e = world.create();
    world.add(pos, e);
    world.revertCreate(e);
    expect(JSON.stringify(world.serialize())).toBe(before);
  });

  it('survives a JSON round trip including −0, infinities and free-slot generations', () => {
    const { world, pos, tag, path } = makeWorld();
    const rng = new Rng(5);
    const all: number[] = [];
    for (let k = 0; k < 40; k++) {
      const e = world.create();
      const i = world.add(pos, e);
      pos.x[i] = rng.range(-1e9, 1e9);
      pos.y[i] = k === 3 ? -0 : k === 4 ? Infinity : k === 5 ? NaN : 1 / 3;
      if (k % 2) tag.id[world.add(tag, e)] = k;
      if (k % 5 === 0) path.set(i, [k, 0.1 + k]);
      all.push(e);
    }
    world.destroy(all[7]);
    world.destroy(all[8]);
    const text = JSON.stringify(world.serialize());
    const other = makeWorld();
    other.world.deserialize(JSON.parse(text) as ReturnType<World['serialize']>);
    expect(other.world.hash()).toBe(world.hash());
    expect(JSON.stringify(other.world.serialize())).toBe(text);
    expect(other.world.create()).toBe(world.create());
    expect(encodeNumber(-0)).toBe('-0');
    expect(decodeNumber('NaN')).toBeNaN();
    expect(() => decodeNumber('abc')).toThrow();
    expect(() => decodeNumber(null)).toThrow();
  });
});

describe('Scheduler', () => {
  it('runs stages in the contract order regardless of registration order', () => {
    const log: string[] = [];
    const sys = (name: string, stage: System['stage']): System => ({ name, stage, run: () => void log.push(name) });
    const s = new Scheduler();
    s.add(sys('telemetry', 'TELEMETRY')).add(sys('physics', 'PHYSICS')).add(sys('ai', 'INPUT_AI'));
    s.add(sys('render', 'RENDER_SYNC')).add(sys('control', 'CONTROL')).add(sys('nav', 'NAVIGATION')).add(sys('physics2', 'PHYSICS'));
    s.run(FIXED_DT, 0);
    expect(log).toEqual(['ai', 'control', 'physics', 'physics2', 'nav', 'render', 'telemetry']);
  });
});

describe('FixedTimestepLoop', () => {
  it('runs the same number of ticks for any frame rate', () => {
    for (const fps of [30, 60, 75, 144, 240]) {
      let ticks = 0;
      const loop = new FixedTimestepLoop(() => ticks++);
      for (let i = 0; i < fps * 10; i++) {
        loop.advance(1 / fps);
        expect(loop.alpha).toBeGreaterThanOrEqual(0);
        expect(loop.alpha).toBeLessThanOrEqual(1);
      }
      expect(Math.abs(ticks - 600)).toBeLessThanOrEqual(1);
    }
  });

  it('honours the time scale, pause and single step', () => {
    let ticks = 0;
    const loop = new FixedTimestepLoop(() => ticks++);
    loop.timeScale = 4;
    for (let i = 0; i < 60; i++) loop.advance(1 / 60);
    expect(Math.abs(ticks - 240)).toBeLessThanOrEqual(1);
    ticks = 0;
    loop.reset();
    loop.timeScale = 0.25;
    for (let i = 0; i < 240; i++) loop.advance(1 / 60);
    expect(Math.abs(ticks - 60)).toBeLessThanOrEqual(1);
    ticks = 0;
    loop.paused = true;
    expect(loop.advance(1)).toBe(0);
    loop.stepOnce();
    expect(ticks).toBe(1);
    expect(loop.alpha).toBe(1);
  });

  it('clamps long frames, ignores bad deltas and cannot spiral', () => {
    let ticks = 0;
    let now = 0;
    const loop = new FixedTimestepLoop(() => { ticks++; now += 40; }, () => now, 14);
    loop.timeScale = 4;
    for (let i = 0; i < 50; i++) loop.advance(10);
    // Each tick costs 40 ms of a 14 ms budget: exactly one per frame, the rest is dropped and reported.
    expect(ticks).toBe(50);
    expect(loop.droppedTime).toBeGreaterThan(15);
    ticks = 0;
    loop.reset();
    for (const bad of [NaN, -1, 0]) loop.advance(bad);
    expect(ticks).toBe(0);
    const free = new FixedTimestepLoop(() => ticks++);
    free.advance(3600);
    expect(ticks).toBe(6);
  });
});
