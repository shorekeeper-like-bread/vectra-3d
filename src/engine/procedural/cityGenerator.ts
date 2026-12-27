import { hash32, Rng } from '../core/math/rng';
import { clamp, lerp } from '../core/math/scalar';
import type { BuildingSpec } from './building';
import { BuildingStyle, District } from './building';
import type { StreetGrid } from './roadGraph';
import { LANE_WIDTH } from './roadGraph';

export interface CityParams {
  readonly seed: number;
  /** City blocks along X and along Z, 6 to 20 each. */
  readonly blocksX: number;
  readonly blocksZ: number;
}

export const DEFAULT_CITY: CityParams = { seed: 1337, blocksX: 14, blocksZ: 14 };
export const MIN_BLOCKS = 6;
export const MAX_BLOCKS = 20;
export const SIDEWALK_WIDTH = 4;

/** A city block: the rectangle inside its four kerbs. */
export interface Block {
  readonly ix: number;
  readonly iz: number;
  readonly x0: number;
  readonly z0: number;
  readonly x1: number;
  readonly z1: number;
  readonly district: District;
}

/** Everything about a city that follows from its parameters alone. */
export interface CityPlan {
  readonly params: CityParams;
  readonly grid: StreetGrid;
  readonly blocks: readonly Block[];
  /** Block ranges [x0, x1) × [z0, z1) of the central park, whose inner streets are missing. */
  readonly park: { readonly x0: number; readonly x1: number; readonly z0: number; readonly z1: number };
  readonly buildings: readonly BuildingSpec[];
  /** Half extents of the city, outer sidewalks included. */
  readonly halfX: number;
  readonly halfZ: number;
  /** x, z, height, variant per tree. None is taller than the lowest flight level. */
  readonly trees: Float32Array;
  /** x, z, heading towards the street per lamp. */
  readonly lamps: Float32Array;
}

interface Rect {
  x0: number;
  z0: number;
  x1: number;
  z1: number;
}

/** Block side for which twenty blocks are about a kilometre, kept between what a street crossing and a tower need. */
function layoutStreets(blocks: number, rng: Rng): { at: number[]; lanes: number[] } {
  const pitch = clamp(1000 / blocks, 54, 74);
  const at = [0];
  for (let i = 0; i < blocks; i++) at.push(at[i] + Math.round(pitch * rng.range(0.94, 1.06) * 2) / 2);
  const shift = at[blocks] / 2;
  const mid = Math.floor(blocks / 2);
  const lanes = at.map((_, i) => {
    if (i === 0 || i === blocks) return 2;
    return i > 1 && i < blocks - 1 && (i - mid) % 4 === 0 ? 2 : 1;
  });
  return { at: at.map((x) => x - shift), lanes };
}

/** Largest park whose inner streets are all side streets, at about the wanted distance from the centre of the CBD. */
function placePark(lanesX: number[], lanesZ: number[], cx: number, cz: number, want: number, rng: Rng): CityPlan['park'] {
  const nx = lanesX.length - 1;
  const nz = lanesZ.length - 1;
  const quiet = (lanes: number[], from: number, to: number): boolean => {
    for (let i = from + 1; i < to; i++) if (lanes[i] > 1) return false;
    return true;
  };
  const wide = rng.chance(0.5);
  for (const [w, d] of wide ? [[3, 2], [2, 3], [2, 2], [1, 1]] : [[2, 3], [3, 2], [2, 2], [1, 1]]) {
    let best = Infinity;
    let park = { x0: 1, x1: 1 + w, z0: 1, z1: 1 + d };
    for (let x = 1; x + w <= nx - 1; x++) {
      for (let z = 1; z + d <= nz - 1; z++) {
        if (!quiet(lanesX, x, x + w) || !quiet(lanesZ, z, z + d)) continue;
        const score = Math.abs(Math.hypot(x + w / 2 - cx, z + d / 2 - cz) - want) + rng.next() * 0.8;
        if (score < best) {
          best = score;
          park = { x0: x, x1: x + w, z0: z, z1: z + d };
        }
      }
    }
    if (best < Infinity) return park;
  }
  throw new Error('City: no room for a park');
}

/** Splits a rectangle into nx × nz lots with a gap between them. */
function lots(r: Rect, nx: number, nz: number, gap: number): Rect[] {
  const w = (r.x1 - r.x0 - gap * (nx - 1)) / nx;
  const d = (r.z1 - r.z0 - gap * (nz - 1)) / nz;
  const out: Rect[] = [];
  for (let k = 0; k < nz; k++) {
    for (let i = 0; i < nx; i++) {
      const x0 = r.x0 + i * (w + gap);
      const z0 = r.z0 + k * (d + gap);
      out.push({ x0, z0, x1: x0 + w, z1: z0 + d });
    }
  }
  return out;
}

export function generateCity(params: CityParams): CityPlan {
  const { seed, blocksX, blocksZ } = params;
  for (const n of [blocksX, blocksZ]) {
    if (!Number.isInteger(n) || n < MIN_BLOCKS || n > MAX_BLOCKS) throw new Error(`City: ${n} blocks, expected ${MIN_BLOCKS} to ${MAX_BLOCKS}`);
  }
  const rng = new Rng(hash32(seed, 0xc17));
  const streetsX = layoutStreets(blocksX, rng);
  const streetsZ = layoutStreets(blocksZ, rng);
  const size = (blocksX + blocksZ) / 2;
  const cx = blocksX / 2 + rng.range(-0.8, 0.8);
  const cz = blocksZ / 2 + rng.range(-0.8, 0.8);
  const cbd = 0.17 * size;
  const midrise = 0.34 * size;
  const park = placePark(streetsX.lanes, streetsZ.lanes, cx, cz, cbd + 1.2, rng);
  const inPark = (ix: number, iz: number): boolean => ix >= park.x0 && ix < park.x1 && iz >= park.z0 && iz < park.z1;

  const blocks: { -readonly [K in keyof Block]: Block[K] }[] = [];
  for (let iz = 0; iz < blocksZ; iz++) {
    for (let ix = 0; ix < blocksX; ix++) {
      const distance = Math.hypot(ix + 0.5 - cx, iz + 0.5 - cz) + rng.range(-0.45, 0.45);
      blocks.push({
        ix, iz,
        x0: streetsX.at[ix] + streetsX.lanes[ix] * LANE_WIDTH,
        x1: streetsX.at[ix + 1] - streetsX.lanes[ix + 1] * LANE_WIDTH,
        z0: streetsZ.at[iz] + streetsZ.lanes[iz] * LANE_WIDTH,
        z1: streetsZ.at[iz + 1] - streetsZ.lanes[iz + 1] * LANE_WIDTH,
        district: inPark(ix, iz) ? District.PARK : distance < cbd ? District.CBD : distance < midrise ? District.MIDRISE : District.RESIDENTIAL,
      });
    }
  }
  for (const b of chooseVertiports(blocks, blocksX, blocksZ, cx, cz, rng)) b.district = District.VERTIPORT;

  const buildings: BuildingSpec[] = [];
  const trees: number[] = [];
  const lamps: number[] = [];
  for (const b of blocks) {
    const local = new Rng(hash32(seed, 0x1000 + b.iz * MAX_BLOCKS + b.ix));
    const centrality = clamp(1 - Math.hypot(b.ix + 0.5 - cx, b.iz + 0.5 - cz) / (cbd + 0.5), 0, 1);
    fillBlock(b, centrality, local, buildings);
    plant(b, local, trees, lamps);
  }

  const { x0, x1, z0, z1 } = park;
  return {
    params,
    grid: {
      xs: streetsX.at, zs: streetsZ.at, lanesAtX: streetsX.lanes, lanesAtZ: streetsZ.lanes,
      closed: (ix, iz, dir) => (dir === 0 ? ix > x0 && ix < x1 && iz >= z0 && iz < z1 : iz > z0 && iz < z1 && ix >= x0 && ix < x1),
    },
    blocks,
    park,
    buildings,
    halfX: streetsX.at[blocksX] + 2 * LANE_WIDTH + SIDEWALK_WIDTH,
    halfZ: streetsZ.at[blocksZ] + 2 * LANE_WIDTH + SIDEWALK_WIDTH,
    trees: Float32Array.from(trees),
    lamps: Float32Array.from(lamps),
  };
}

/** Spreads the vertiports: the first next to the CBD, every further one as far as possible from the others. */
function chooseVertiports<T extends Block>(blocks: T[], nx: number, nz: number, cx: number, cz: number, rng: Rng): T[] {
  const wanted = clamp(Math.round((nx * nz) / 33), 5, 10);
  const room = (b: Block): number => Math.min(b.x1 - b.x0, b.z1 - b.z0);
  const pool = blocks.filter((b) => (b.district === District.MIDRISE || b.district === District.RESIDENTIAL)
    && b.ix > 0 && b.iz > 0 && b.ix < nx - 1 && b.iz < nz - 1);
  const large = pool.filter((b) => room(b) >= 33 + 2 * SIDEWALK_WIDTH);
  const candidates = large.length >= wanted * 2 ? large : pool;
  const chosen: T[] = [];
  while (chosen.length < Math.min(wanted, candidates.length)) {
    let best = -Infinity;
    let pick = candidates[0];
    for (const b of candidates) {
      if (chosen.includes(b)) continue;
      let score = -Math.hypot(b.ix + 0.5 - cx, b.iz + 0.5 - cz);
      if (chosen.length > 0) score = Math.min(...chosen.map((c) => Math.hypot(c.ix - b.ix, c.iz - b.iz)));
      score += rng.next() * 0.9;
      if (score > best) {
        best = score;
        pick = b;
      }
    }
    chosen.push(pick);
  }
  return chosen;
}

function fillBlock(b: Block, centrality: number, rng: Rng, out: BuildingSpec[]): void {
  if (b.district === District.PARK) return;
  const inner: Rect = { x0: b.x0 + SIDEWALK_WIDTH, z0: b.z0 + SIDEWALK_WIDTH, x1: b.x1 - SIDEWALK_WIDTH, z1: b.z1 - SIDEWALK_WIDTH };
  const W = inner.x1 - inner.x0;
  const D = inner.z1 - inner.z0;
  const place = (r: Rect, fill: number, h: number, style: number, yaw = 0): void => {
    let w = (r.x1 - r.x0) * fill;
    let d = (r.z1 - r.z0) * fill;
    if (yaw !== 0) w = d = Math.min(w, d) / (Math.abs(Math.cos(yaw)) + Math.abs(Math.sin(yaw)));
    out.push({ x: (r.x0 + r.x1) / 2, y: 0, z: (r.z0 + r.z1) / 2, yaw, w, h, d, style, seed: Math.floor(rng.next() * 4294967296) | 0, district: b.district });
  };
  const choose = (weights: readonly (readonly [number, number])[]): number => {
    let u = rng.next();
    for (const [style, share] of weights) if ((u -= share) < 0) return style;
    return weights[weights.length - 1][0];
  };

  if (b.district === District.VERTIPORT) {
    const side = Math.min(W, D, 36);
    const x = (inner.x0 + inner.x1) / 2;
    const z = (inner.z0 + inner.z1) / 2;
    place({ x0: x - side / 2, x1: x + side / 2, z0: z - side / 2, z1: z + side / 2 }, 1, rng.range(9, 13), BuildingStyle.VERTIPORT);
    return;
  }
  if (b.district === District.CBD) {
    const height = (): number => 90 + 180 * Math.pow(centrality, 0.8) * rng.range(0.55, 1) + rng.range(0, 14);
    const kind = rng.next();
    if (kind < 0.36) {
      const yaw = rng.chance(0.3) ? (rng.chance(0.5) ? Math.PI / 4 : rng.range(0.15, 0.6)) : 0;
      const style = choose([[BuildingStyle.TOWER, 0.35], [BuildingStyle.SETBACK, 0.4], [BuildingStyle.TWIN, 0.25]]);
      place(inner, yaw === 0 ? rng.range(0.78, 0.92) : 1, height(), style, yaw);
    } else {
      const along = W > D;
      const pieces = kind < 0.82 ? lots(inner, along ? 2 : 1, along ? 1 : 2, 6) : lots(inner, 2, 2, 6);
      for (const r of pieces) {
        const style = choose([[BuildingStyle.TOWER, 0.45], [BuildingStyle.SETBACK, 0.3], [BuildingStyle.SLAB, 0.25]]);
        place(r, rng.range(0.9, 1), height() * (pieces.length > 2 ? 0.75 : 1), style);
      }
    }
    return;
  }
  if (b.district === District.MIDRISE) {
    for (const r of lots(inner, W > 40 && rng.chance(0.5) ? 3 : 2, D > 40 && rng.chance(0.35) ? 3 : 2, 3)) {
      const style = choose([[BuildingStyle.SLAB, 0.5], [BuildingStyle.TOWER, 0.22], [BuildingStyle.COURT, 0.2], [BuildingStyle.SETBACK, 0.08]]);
      place(r, rng.range(0.88, 1), lerp(20, 62, rng.next() * rng.range(0.5, 1)), style);
    }
    return;
  }
  const nx = W > 40 ? rng.int(2, 3) : 2;
  const nz = D > 40 ? rng.int(2, 3) : 2;
  lots(inner, nx, nz, 4).forEach((r, k) => {
    if (nx * nz === 9 && k === 4) return; // courtyard garden
    const style = choose([[BuildingStyle.SLAB, 0.42], [BuildingStyle.HOUSE, 0.4], [BuildingStyle.COURT, 0.18]]);
    place(r, rng.range(0.78, 0.95), style === BuildingStyle.HOUSE ? rng.range(6, 12) : rng.range(9, 25), style);
  });
}

/** Street trees and lamps along the kerb, and the trees of the park. */
function plant(b: Block, rng: Rng, trees: number[], lamps: number[]): void {
  const tree = (x: number, z: number, h: number): void => {
    trees.push(x, z, h, rng.next());
  };
  const share = [0.25, 0.6, 0.85, 0.9, 0.5][b.district];
  for (let side = 0; side < 4; side++) {
    const alongX = side < 2;
    const from = (alongX ? b.x0 : b.z0) + 9;
    const to = (alongX ? b.x1 : b.z1) - 9;
    const kerb = side === 0 ? b.z0 : side === 1 ? b.z1 : side === 2 ? b.x0 : b.x1;
    const inward = side % 2 === 0 ? 1 : -1;
    const n = Math.max(1, Math.floor((to - from) / 8));
    for (let k = 0; k <= n; k++) {
      const u = from + ((to - from) * k) / n;
      if (k % 4 === 1) {
        const v = kerb + inward * 0.7;
        lamps.push(alongX ? u : v, alongX ? v : u, alongX ? (inward > 0 ? Math.PI : 0) : inward > 0 ? -Math.PI / 2 : Math.PI / 2);
      } else if (rng.chance(share)) {
        const v = kerb + inward * 1.3;
        tree(alongX ? u : v, alongX ? v : u, rng.range(4, 6.5));
      }
    }
  }
  if (b.district === District.PARK) {
    // One tree per jittered grid cell, thinned out to clearings.
    const step = 7;
    for (let x = b.x0 + 6; x < b.x1 - 6; x += step) {
      for (let z = b.z0 + 6; z < b.z1 - 6; z += step) {
        if (rng.chance(0.62)) tree(x + rng.range(0, step - 2), z + rng.range(0, step - 2), rng.range(4.5, 7.8));
      }
    }
  }
}
