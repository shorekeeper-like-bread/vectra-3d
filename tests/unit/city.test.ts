import { describe, expect, it } from 'vitest';
import { Rng } from '../../src/engine/core/math';
import { obbOverlap } from '../../src/engine/physics/collision';
import { OBB } from '../../src/engine/core/math';
import { BoxList, BoxRole, BuildingStyle, District, expandBuilding, MIN_FOOTPRINT, MIN_HEIGHT } from '../../src/engine/procedural/building';
import { generateCity, SIDEWALK_WIDTH } from '../../src/engine/procedural/cityGenerator';
import { RoadGraph } from '../../src/engine/procedural/roadGraph';
import { cityWorld } from '../helpers/city';

const SIZES = [6, 9, 12, 14, 17, 20];

describe('expandBuilding', () => {
  it('fills the footprint with supported boxes, whatever the user scales the building to', () => {
    const rng = new Rng(5);
    const list = new BoxList();
    for (let n = 0; n < 4000; n++) {
      const spec = {
        x: 3, y: 0, z: 4, yaw: 1, w: rng.range(MIN_FOOTPRINT, 130), h: rng.range(MIN_HEIGHT, 320), d: rng.range(MIN_FOOTPRINT, 130),
        style: n % 7, seed: rng.int(0, 1e9), district: rng.int(0, 4),
      };
      expandBuilding(spec, list);
      expect(list.count).toBeGreaterThan(0);
      expect(list.count).toBeLessThanOrEqual(16);
      let top = 0;
      for (let k = 0; k < list.count; k++) {
        const [cx, cy, cz, hx, hy, hz] = list.data.subarray(k * 6, k * 6 + 6);
        expect(Math.min(hx, hy, hz)).toBeGreaterThan(0.05);
        expect(Math.abs(cx) + hx).toBeLessThanOrEqual(spec.w / 2 + 1e-9);
        expect(Math.abs(cz) + hz).toBeLessThanOrEqual(spec.d / 2 + 1e-9);
        const role = list.role[k];
        if (role === BoxRole.PODIUM || role === BoxRole.BODY || role === BoxRole.DECK) top = Math.max(top, cy + hy);
        // Stands on the ground or touches a box below or beside it.
        let held = Math.abs(cy - hy) < 1e-9;
        for (let j = 0; j < list.count && !held; j++) {
          if (j === k) continue;
          const [x, y, z, a, b, c] = list.data.subarray(j * 6, j * 6 + 6);
          const gx = Math.abs(cx - x) - hx - a;
          const gy = Math.abs(cy - y) - hy - b;
          const gz = Math.abs(cz - z) - hz - c;
          held = Math.max(gx, gy, gz) <= 1e-9 && (gy < -1 || cy > y);
        }
        expect(held, `box ${k} (role ${role}) of ${JSON.stringify(spec)} floats`).toBe(true);
      }
      if (spec.style !== BuildingStyle.VERTIPORT) expect(top).toBeCloseTo(spec.h, 9);
    }
  });

  it('never puts machinery or a mast into the approach of a landing pad on the same roof', () => {
    const rng = new Rng(8);
    const list = new BoxList();
    let pads = 0;
    for (let n = 0; n < 4000; n++) {
      expandBuilding({
        x: 0, y: 0, z: 0, yaw: 0, w: rng.range(10, 60), h: rng.range(8, 250), d: rng.range(10, 60),
        style: n % 7, seed: rng.int(0, 1e9), district: rng.int(0, 2),
      }, list);
      for (let k = 0; k < list.count; k++) {
        if (list.role[k] !== BoxRole.HELIPAD) continue;
        pads++;
        const [cx, cy, cz, , hy] = list.data.subarray(k * 6, k * 6 + 6);
        for (let j = 0; j < list.count; j++) {
          const [x, y, z, a, b, c] = list.data.subarray(j * 6, j * 6 + 6);
          if (j === k || y + b <= cy + hy) continue;
          const gap = Math.hypot(Math.max(0, Math.abs(cx - x) - a), Math.max(0, Math.abs(cz - z) - c));
          expect(gap).toBeGreaterThan(2.6);
        }
      }
    }
    expect(pads).toBeGreaterThan(400);
  });
});

describe('generateCity', () => {
  it('depends on the seed alone', () => {
    const p = { seed: 42, blocksX: 14, blocksZ: 12 };
    const strip = (c: ReturnType<typeof generateCity>) => ({ ...c, grid: { ...c.grid, closed: null } });
    expect(strip(generateCity(p))).toEqual(strip(generateCity(p)));
    expect(strip(generateCity({ ...p, seed: 43 })).buildings).not.toEqual(strip(generateCity(p)).buildings);
    expect(() => generateCity({ ...p, blocksX: 21 })).toThrow('blocks');
    expect(() => generateCity({ ...p, blocksZ: 5.5 })).toThrow('blocks');
  });

  it.each(SIZES)('lays out %i × n blocks with every district, buildings clear of the streets and of each other', (n) => {
    for (let seed = 1; seed <= 6; seed++) {
      const city = generateCity({ seed, blocksX: n, blocksZ: Math.min(20, Math.max(6, n + (seed % 3) - 1)) });
      const { xs, zs, lanesAtX, lanesAtZ, closed } = city.grid;
      expect(city.blocks.length).toBe((xs.length - 1) * (zs.length - 1));
      const districts = new Set(city.blocks.map((b) => b.district));
      expect(districts.size).toBe(Object.keys(District).length);
      if (n >= 12) expect(city.buildings.length).toBeGreaterThan(500);
      if (n >= 14) expect(Math.min(city.halfX, city.halfZ)).toBeGreaterThan(430);

      // Every building stays inside the sidewalks of one block, also when it is rotated.
      const rows = new Map<number, OBB[]>();
      for (const b of city.buildings) {
        const box = new OBB().setYaw(b.x, b.h / 2, b.z, b.w / 2, b.h / 2, b.d / 2, Math.cos(b.yaw), Math.sin(b.yaw));
        const k = city.blocks.findIndex((q) => b.x > q.x0 && b.x < q.x1 && b.z > q.z0 && b.z < q.z1);
        const q = city.blocks[k];
        const ex = Math.abs(box.ax.x) * b.w / 2 + Math.abs(box.az.x) * b.d / 2;
        const ez = Math.abs(box.ax.z) * b.w / 2 + Math.abs(box.az.z) * b.d / 2;
        expect(b.x - ex).toBeGreaterThanOrEqual(q.x0 + SIDEWALK_WIDTH - 1e-9);
        expect(b.x + ex).toBeLessThanOrEqual(q.x1 - SIDEWALK_WIDTH + 1e-9);
        expect(b.z - ez).toBeGreaterThanOrEqual(q.z0 + SIDEWALK_WIDTH - 1e-9);
        expect(b.z + ez).toBeLessThanOrEqual(q.z1 - SIDEWALK_WIDTH + 1e-9);
        expect(q.district).not.toBe(District.PARK);
        expect(b.district).toBe(q.district);
        for (const other of rows.get(k) ?? []) expect(obbOverlap(box, other)).toBe(false);
        rows.set(k, [...(rows.get(k) ?? []), box]);
      }

      // Only side streets end at the park, and all of it is one block range.
      const { park } = city;
      for (let ix = park.x0 + 1; ix < park.x1; ix++) expect(lanesAtX[ix]).toBe(1);
      for (let iz = park.z0 + 1; iz < park.z1; iz++) expect(lanesAtZ[iz]).toBe(1);
      let gaps = 0;
      for (let ix = 0; ix < xs.length; ix++) for (let iz = 0; iz < zs.length; iz++) for (const dir of [0, 1] as const) gaps += Number(closed?.(ix, iz, dir) ?? false);
      const [w, d] = [park.x1 - park.x0, park.z1 - park.z0];
      expect(gaps).toBe((w - 1) * d + (d - 1) * w);
      const graph = new RoadGraph(city.grid);
      expect(graph.segments.length).toBeGreaterThan(100);

      // Trees and lamps stand on a block, off the carriageway.
      for (let k = 0; k < city.trees.length; k += 4) {
        const [x, z, h] = city.trees.subarray(k, k + 3);
        expect(city.blocks.some((q) => x > q.x0 && x < q.x1 && z > q.z0 && z < q.z1)).toBe(true);
        expect(h).toBeLessThan(8);
      }
      for (let k = 0; k < city.lamps.length; k += 3) {
        const [x, z] = city.lamps.subarray(k, k + 2);
        expect(city.blocks.some((q) => x > q.x0 && x < q.x1 && z > q.z0 && z < q.z1)).toBe(true);
      }
    }
  });

  it('offers a home pad for at least forty drones and more roof pads than that', () => {
    for (let seed = 1; seed <= 10; seed++) {
      const city = generateCity({ seed, blocksX: 14, blocksZ: 14 });
      const world = cityWorld(city);
      let home = 0;
      let drop = 0;
      for (let id = 0; id < world.highWater; id++) {
        if (world.alive[id] === 0 || world.tag[id] !== BoxRole.HELIPAD) continue;
        if (city.buildings[world.owner[id]].style === BuildingStyle.VERTIPORT) home++;
        else drop++;
      }
      expect(home).toBeGreaterThanOrEqual(40);
      expect(drop).toBeGreaterThanOrEqual(100);
    }
  });
});
