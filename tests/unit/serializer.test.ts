import { describe, expect, it } from 'vitest';
import { Commands, History } from '../../src/editor/commands';
import { loadScene, parseScene, SceneError, serializeScene } from '../../src/editor/serializer';
import { NavState } from '../../src/engine/ai/missionManager';
import { Rng, Vec3 } from '../../src/engine/core/math';
import { Simulation } from '../../src/engine/simulation';
import { list, run, until } from '../helpers/sim';

/** A city in full swing with edits of every kind in it. */
function busy(): Simulation {
  const sim = new Simulation({ city: { seed: 77, blocksX: 6, blocksZ: 7 }, drones: 14, vehicles: 60 });
  const i = until(sim, (k) => sim.c.nav.state[k] === NavState.CRUISE);
  const c = new Commands(sim);
  const history = new History();
  history.run(c.zone({ x: 40, y: 0, z: -30, yaw: 0.4, w: 50, h: 120, d: 30 }));
  history.run(c.building({ x: -60, y: 0, z: 20, yaw: 0, w: 25, h: 90, d: 25, style: 3, seed: 9, district: 0 }));
  history.run(c.remove(sim.world.entityAt(list(sim.buildings)[7])));
  history.run(c.waypoint(sim.world.entityAt(i), new Vec3(0, 180, 0)));
  history.run(c.settings('Weather', { rain: true, windSpeed: 6.5, cycle: true }));
  return run(sim, 700);
}

const sim = busy();
const text = serializeScene(sim);

describe('scene files', () => {
  it('text, scene and text again are the same, and both simulations go on identically', () => {
    const copy = loadScene(text);
    expect(copy.hash()).toBe(sim.hash());
    expect(serializeScene(copy) === text).toBe(true);
    const original = loadScene(text);
    for (let k = 0; k < 6; k++) expect(run(copy, 200).hash()).toBe(run(original, 200).hash());
    expect(copy.missions.fleetTarget).toBe(14);
    expect(copy.environment.rain).toBe(true);
  });

  it('a loaded scene goes on exactly like the running one', () => {
    const live = busy();
    const copy = loadScene(serializeScene(live));
    expect(run(copy, 900).hash()).toBe(run(live, 900).hash());
  });

  it('is laid out in lines, one per column', () => {
    expect(text.split('\n').length).toBeGreaterThan(100);
    expect(JSON.parse(text)).toEqual(JSON.parse(JSON.stringify(sim.serialize())));
  });

  type Loose = Record<string, never>;
  const broken = (change: (o: Loose) => void): string => {
    const o = JSON.parse(text) as Loose;
    change(o);
    return JSON.stringify(o);
  };
  const set = (path: string, value: unknown) => (o: Loose): void => {
    const keys = path.split('.');
    let at = o as Record<string, unknown>;
    for (const k of keys.slice(0, -1)) at = at[k] as Record<string, unknown>;
    if (value === undefined) delete at[keys.at(-1)!];
    else at[keys.at(-1)!] = value;
  };
  it.each<[string, string, unknown]>([
    ['another format', 'format', 'something'],
    ['a newer version', 'version', 2],
    ['a huge city', 'city.blocksX', 4000],
    ['half a block', 'city.blocksX', 6.5],
    ['no wind', 'wind', undefined],
    ['text as wind', 'wind.speed', 'strong'],
    ['infinite wind', 'wind.speed', 'Infinity'],
    ['a 30th hour', 'environment.time', 30],
    ['weather as a number', 'environment.rain', 1],
    ['a negative tick', 'tick', -1],
    ['no entities', 'world.entities', undefined],
    ['one entity twice', 'world.entities.1', 0],
    ['a missing store', 'world.stores.nav', undefined],
    ['a missing column', 'world.stores.body.fields.vx', undefined],
    ['a short column', 'world.stores.body.fields.vx', [0]],
    ['a building without a place', 'world.stores.building.fields.x.0', 'NaN'],
    ['a flat building', 'world.stores.building.fields.h.0', 0],
    ['an unknown style', 'world.stores.building.fields.style.0', 99],
    ['an unknown vehicle', 'world.stores.vehicle.fields.kind.0', 9],
    ['an unknown state', 'world.stores.nav.fields.state.0', 44],
    ['a drone nowhere', 'world.stores.transform.fields.px.0', null],
    ['a rotation of length zero', 'world.stores.transform.fields.qw.0', 0.123],
    ['a lane that does not exist', 'world.stores.vehicle.fields.seg.0', 99999],
    ['a turn that the lane does not have', 'world.stores.vehicle.fields.next.0', 0],
    ['a route over nothing', 'world.maps.route.0.1', [123456]],
    ['a path of two and a half points', 'world.maps.path.0.1', [1, 2, 3, 4]],
    ['a path without an owner', 'world.maps.path.0.0', 1],
    ['a leg beyond the path', 'world.stores.nav.fields.leg', list(sim.drones).map(() => 5000)],
  ])('refuses %s', (_, path, value) => {
    expect(() => loadScene(broken(set(path, value)))).toThrow(SceneError);
  });

  it('refuses text that is no JSON, and JSON that is no scene', () => {
    for (const t of ['', '{', 'null', '[]', '3', '"scene"', '{}', text.slice(0, 5000)]) expect(() => parseScene(t)).toThrow(SceneError);
  });

  it('never crashes in any other way on damaged files, and what it accepts runs', () => {
    const rng = new Rng(5);
    let accepted = 0;
    for (let n = 0; n < 60; n++) {
      const o = JSON.parse(text) as Record<string, unknown>;
      // Walk down to a random leaf and put something else there.
      let at: Record<string, unknown> = o;
      let key: string;
      for (;;) {
        key = rng.pick(Object.keys(at));
        const next = at[key];
        if (typeof next !== 'object' || next === null || Object.keys(next).length === 0) break;
        at = next as Record<string, unknown>;
      }
      at[key] = rng.pick([null, -1, 0, 1, 7, 1e9, -1e9, 0.5, 'x', '-0', 'NaN', [], {}, true]);
      try {
        const loaded = loadScene(JSON.stringify(o));
        run(loaded, 30);
        accepted++;
      } catch (e) {
        if (!(e instanceof SceneError)) throw new Error(`${key}: ${String(e)}`, { cause: e });
      }
    }
    expect(accepted).toBeGreaterThan(3);
  });
});
