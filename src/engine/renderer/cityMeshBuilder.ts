import {
  BoxGeometry, BufferAttribute, BufferGeometry, DynamicDrawUsage, InstancedBufferAttribute, InstancedBufferGeometry,
} from 'three';
import type { Components } from '../components';
import type { StaticWorld } from '../physics/staticWorld';
import { BOXES_PER_OWNER, SOLID } from '../physics/staticWorld';
import { District } from '../procedural/building';
import type { CityPlan } from '../procedural/cityGenerator';
import { SIDEWALK_WIDTH } from '../procedural/cityGenerator';
import type { RoadGraph } from '../procedural/roadGraph';
import { LANE_WIDTH } from '../procedural/roadGraph';
import { GroundKind } from './urbanShader';

/** Height of the kerb: blocks are that much above the streets. The physics treats the ground as flat. */
export const KERB_HEIGHT = 0.12;
/** Radius of the kerb at street corners. */
export const CORNER_RADIUS = 7;
export const WATER_LEVEL = -0.6;
const CORNER_STEPS = 6;
/** Distance to which the water reaches. */
const SHORE = 24000;

/** All boxes of all buildings as one instanced mesh, copied from the colliders. */
export class BuildingBoxes {
  readonly geometry = new InstancedBufferGeometry();
  private capacity = 0;
  private version = -1;

  constructor() {
    const box = new BoxGeometry(2, 2, 2);
    // Without the face underneath, which nobody ever sees.
    const index: number[] = [];
    const source = box.getIndex();
    const normals = box.getAttribute('normal');
    if (source) for (let i = 0; i < source.count; i++) if (normals.getY(source.getX(i)) > -0.5) index.push(source.getX(i));
    this.geometry.setIndex(index);
    this.geometry.setAttribute('position', box.getAttribute('position').clone());
    this.geometry.setAttribute('normal', normals.clone());
    this.geometry.instanceCount = 0;
    box.dispose();
  }

  /** Returns false if the city has not been edited since the last call. */
  update(statics: StaticWorld, c: Components): boolean {
    if (this.version === statics.version) return false;
    this.version = statics.version;
    const { alive, flags, owner, tag, highWater } = statics;
    let count = 0;
    for (let i = 0; i < highWater; i++) if (alive[i] === 1 && owner[i] >= 0 && (flags[i] & SOLID) !== 0) count++;
    if (count > this.capacity) this.grow(Math.ceil(count * 1.3) + 64);
    const [center, half, look, seed] = ['iCenter', 'iHalf', 'iLook', 'iSeed'].map((n) => this.geometry.getAttribute(n) as InstancedBufferAttribute);
    const { building: b } = c;
    let n = 0;
    for (let i = 0; i < highWater; i++) {
      if (alive[i] === 0 || owner[i] < 0 || (flags[i] & SOLID) === 0) continue;
      const o = owner[i];
      center.setXYZW(n, statics.cx[i], statics.cy[i], statics.cz[i], statics.cy[i] - statics.hy[i] - b.y[o]);
      half.setXYZW(n, statics.hx[i], statics.hy[i], statics.hz[i], i % BOXES_PER_OWNER);
      look.setXYZ(n, statics.sin[i], statics.cos[i], tag[i] + 8 * b.style[o] + 64 * b.district[o]);
      seed.setX(n, b.seed[o]);
      n++;
    }
    for (const a of [center, half, look, seed]) {
      a.clearUpdateRanges();
      a.addUpdateRange(0, n * a.itemSize);
      a.needsUpdate = true;
    }
    this.geometry.instanceCount = n;
    return true;
  }

  private grow(capacity: number): void {
    // Frees the buffers of the previous size; the geometry itself is uploaded again on its next use.
    if (this.capacity > 0) this.geometry.dispose();
    this.capacity = capacity;
    const attribute = (name: string, size: number): void => {
      const a = new InstancedBufferAttribute(new Float32Array(capacity * size), size);
      a.setUsage(DynamicDrawUsage);
      this.geometry.setAttribute(name, a);
    };
    attribute('iCenter', 4);
    attribute('iHalf', 4);
    attribute('iLook', 3);
    const seed = new InstancedBufferAttribute(new Int32Array(capacity), 1);
    seed.setUsage(DynamicDrawUsage);
    this.geometry.setAttribute('iSeed', seed);
  }

  dispose(): void {
    this.geometry.dispose();
  }
}

/** Collects the vertices of the ground: position, normal, place on its piece, facts about the piece, kind. */
class GroundBuilder {
  readonly position: number[] = [];
  readonly normal: number[] = [];
  readonly place: number[] = [];
  readonly info: number[] = [];
  readonly kind: number[] = [];
  readonly index: number[] = [];

  vertex(x: number, y: number, z: number, nx: number, ny: number, nz: number, u: number, v: number, info: readonly number[], kind: number): number {
    this.position.push(x, y, z);
    this.normal.push(nx, ny, nz);
    this.place.push(u, v);
    this.info.push(...info);
    this.kind.push(kind);
    return this.kind.length - 1;
  }

  /** Flat rectangle; `at` gives its place coordinates. */
  flat(x0: number, z0: number, x1: number, z1: number, y: number, at: (x: number, z: number) => readonly [number, number], info: readonly number[], kind: number): void {
    const v = [[x0, z0], [x0, z1], [x1, z1], [x1, z0]].map(([x, z]) => this.vertex(x, y, z, 0, 1, 0, ...at(x, z), info, kind));
    this.index.push(v[0], v[1], v[2], v[0], v[2], v[3]);
  }

  /** Vertical strip below the line from a to b, seen from its left side. */
  wall(ax: number, az: number, bx: number, bz: number, top: number, bottom: number, kind: number): void {
    const l = Math.hypot(bx - ax, bz - az);
    const nx = (bz - az) / l;
    const nz = -(bx - ax) / l;
    const none = [0, 0, 0, 0];
    const v = [[ax, az, top], [bx, bz, top], [bx, bz, bottom], [ax, az, bottom]].map(([x, z, y]) => this.vertex(x, y, z, nx, 0, nz, 0, 0, none, kind));
    this.index.push(v[0], v[1], v[2], v[0], v[2], v[3]);
  }

  geometry(): BufferGeometry {
    const g = new BufferGeometry();
    const f32 = (name: string, data: number[], size: number): void => {
      g.setAttribute(name, new BufferAttribute(new Float32Array(data), size));
    };
    f32('position', this.position, 3);
    f32('normal', this.normal, 3);
    f32('aPlace', this.place, 2);
    f32('aInfo', this.info, 4);
    f32('aKind', this.kind, 1);
    g.setIndex(this.index);
    return g;
  }
}

/** Streets, blocks and the sidewalk along the shore as one mesh without gaps or overlaps. */
export function buildGround(city: CityPlan, graph: RoadGraph): BufferGeometry {
  const b = new GroundBuilder();
  const R = CORNER_RADIUS;

  for (const j of graph.junctions) {
    if (j.arms === 0) continue;
    const hx = j.lanesZ * LANE_WIDTH;
    const hz = j.lanesX * LANE_WIDTH;
    let arms = 0;
    for (let d = 0; d < 4; d++) arms += (j.arms >> d) & 1;
    const info = [hx, hz, j.arms, arms > 2 ? 1 : 0];
    const at = (x: number, z: number): readonly [number, number] => [x - j.x, z - j.z];
    b.flat(j.x - hx, j.z - hz, j.x + hx, j.z + hz, 0, at, info, GroundKind.JUNCTION);
    if (j.arms & 1) b.flat(j.x - hx, j.z + hz, j.x + hx, j.z + hz + R, 0, at, info, GroundKind.JUNCTION);
    if (j.arms & 2) b.flat(j.x + hx, j.z - hz, j.x + hx + R, j.z + hz, 0, at, info, GroundKind.JUNCTION);
    if (j.arms & 4) b.flat(j.x - hx, j.z - hz - R, j.x + hx, j.z - hz, 0, at, info, GroundKind.JUNCTION);
    if (j.arms & 8) b.flat(j.x - hx - R, j.z - hz, j.x - hx, j.z + hz, 0, at, info, GroundKind.JUNCTION);
    // The street between two arms reaches up to the round kerb.
    for (const [sx, sz, a1, a2] of [[1, 1, 1, 2], [1, -1, 4, 2], [-1, 1, 1, 8], [-1, -1, 4, 8]]) {
      if ((j.arms & a1) === 0 || (j.arms & a2) === 0) continue;
      const vertex = (x: number, z: number): number => b.vertex(j.x + sx * (hx + x), 0, j.z + sz * (hz + z), 0, 1, 0, sx * (hx + x), sz * (hz + z), info, GroundKind.JUNCTION);
      const corner = vertex(0, 0);
      let last = vertex(R, 0);
      for (let k = 1; k <= CORNER_STEPS; k++) {
        const t = (k / CORNER_STEPS) * (Math.PI / 2);
        const next = vertex(R - R * Math.sin(t), R - R * Math.cos(t));
        if (sx * sz > 0) b.index.push(corner, next, last);
        else b.index.push(corner, last, next);
        last = next;
      }
    }
  }

  // Each street piece once: from the junction with the lower coordinate.
  for (const road of graph.roads) {
    if (road.dir > 1) continue;
    const from = graph.junctions[road.from];
    const to = graph.junctions[road.to];
    const hw = road.lanes.length * LANE_WIDTH;
    const signals = (to.signalled ? 1 : 0) + (from.signalled ? 2 : 0);
    if (road.dir === 0) {
      const z0 = from.z + from.lanesX * LANE_WIDTH + R;
      const z1 = to.z - to.lanesX * LANE_WIDTH - R;
      b.flat(from.x - hw, z0, from.x + hw, z1, 0, (x, z) => [from.x - x, z - z0], [hw, z1 - z0, road.lanes.length, signals], GroundKind.ROAD);
    } else {
      const x0 = from.x + from.lanesZ * LANE_WIDTH + R;
      const x1 = to.x - to.lanesZ * LANE_WIDTH - R;
      b.flat(x0, from.z - hw, x1, from.z + hw, 0, (x, z) => [z - from.z, x - x0], [hw, x1 - x0, road.lanes.length, signals], GroundKind.ROAD);
    }
  }

  const { park } = city;
  let corner = { x0: Infinity, z0: Infinity, x1: -Infinity, z1: -Infinity };
  for (const k of city.blocks) {
    if (k.district === District.PARK) {
      corner = { x0: Math.min(corner.x0, k.x0), z0: Math.min(corner.z0, k.z0), x1: Math.max(corner.x1, k.x1), z1: Math.max(corner.z1, k.z1) };
    } else addBlock(b, k.x0, k.z0, k.x1, k.z1, k.district, (k.ix * 0.37 + k.iz * 0.61) % 1);
  }
  if (park.x1 > park.x0) addBlock(b, corner.x0, corner.z0, corner.x1, corner.z1, District.PARK, 0);

  // Sidewalk and quay all around.
  const { halfX: X, halfZ: Z } = city;
  const S = SIDEWALK_WIDTH;
  const strip = (x0: number, z0: number, x1: number, z1: number): void => {
    const cx = (x0 + x1) / 2;
    const cz = (z0 + z1) / 2;
    b.flat(x0, z0, x1, z1, KERB_HEIGHT, (x, z) => [x - cx, z - cz], [(x1 - x0) / 2, (z1 - z0) / 2, District.MIDRISE, 0], GroundKind.BLOCK);
  };
  strip(-X, -Z, X, -Z + S);
  strip(-X, Z - S, X, Z);
  strip(-X, -Z + S, -X + S, Z - S);
  strip(X - S, -Z + S, X, Z - S);
  const ring = (x: number, z: number, outside: boolean, bottom: number, kind: number): void => {
    const p = [[-x, -z], [-x, z], [x, z], [x, -z]];
    if (!outside) p.reverse();
    for (let i = 0; i < 4; i++) b.wall(p[(i + 1) % 4][0], p[(i + 1) % 4][1], p[i][0], p[i][1], KERB_HEIGHT, bottom, kind);
  };
  ring(X, Z, true, WATER_LEVEL - 1, GroundKind.QUAY);
  ring(X - S, Z - S, false, 0, GroundKind.KERB);
  return b.geometry();
}

function addBlock(b: GroundBuilder, x0: number, z0: number, x1: number, z1: number, district: number, variant: number): void {
  const cx = (x0 + x1) / 2;
  const cz = (z0 + z1) / 2;
  const hx = (x1 - x0) / 2;
  const hz = (z1 - z0) / 2;
  const R = CORNER_RADIUS;
  const info = [hx, hz, district, variant];
  // Outline, counter-clockwise when seen from above: from +Z over +X.
  const outline: number[][] = [];
  for (const [sx, sz, from] of [[1, 1, 0], [1, -1, 1], [-1, -1, 2], [-1, 1, 3]]) {
    for (let k = 0; k <= CORNER_STEPS; k++) {
      const t = (from + k / CORNER_STEPS) * (Math.PI / 2);
      outline.push([cx + sx * (hx - R) + R * Math.sin(t), cz + sz * (hz - R) + R * Math.cos(t), Math.sin(t), Math.cos(t)]);
    }
  }
  const middle = b.vertex(cx, KERB_HEIGHT, cz, 0, 1, 0, 0, 0, info, GroundKind.BLOCK);
  const rim = outline.map(([x, z]) => b.vertex(x, KERB_HEIGHT, z, 0, 1, 0, x - cx, z - cz, info, GroundKind.BLOCK));
  const top = outline.map(([x, z, nx, nz]) => b.vertex(x, KERB_HEIGHT, z, nx, 0, nz, 0, 0, info, GroundKind.KERB));
  const foot = outline.map(([x, z, nx, nz]) => b.vertex(x, 0, z, nx, 0, nz, 0, 0, info, GroundKind.KERB));
  for (let i = 0; i < outline.length; i++) {
    const j = (i + 1) % outline.length;
    b.index.push(middle, rim[i], rim[j], top[i], foot[i], foot[j], top[i], foot[j], top[j]);
  }
}

/** Water from the quay to the horizon. */
export function buildWater(city: CityPlan): BufferGeometry {
  const { halfX: X, halfZ: Z } = city;
  const F = SHORE;
  const g = new BufferGeometry();
  const p: number[] = [];
  for (const [x, z] of [[-X, -Z], [-X, Z], [X, Z], [X, -Z], [-F, -F], [-F, F], [F, F], [F, -F]]) p.push(x, WATER_LEVEL, z);
  g.setAttribute('position', new BufferAttribute(new Float32Array(p), 3));
  const index: number[] = [];
  for (let i = 0; i < 4; i++) {
    const j = (i + 1) % 4;
    index.push(i, j + 4, j, i, i + 4, j + 4);
  }
  g.setIndex(new BufferAttribute(new Uint16Array(index), 1));
  return g;
}

/** Centre lines of the streets that the park has replaced, for the shader: two along Z, two along X. Far away if none. */
export function parkPaths(city: CityPlan): [number, number, number, number] {
  const { park, grid } = city;
  const inner = (at: readonly number[], from: number, to: number): [number, number] => {
    const lines = at.slice(from + 1, to);
    return [lines[0] ?? 1e6, lines[1] ?? 1e6];
  };
  return [...inner(grid.xs, park.x0, park.x1), ...inner(grid.zs, park.z0, park.z1)];
}
