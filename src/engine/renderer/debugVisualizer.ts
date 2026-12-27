import { FREE, OCCUPIED } from '../ai/octree';
import { NavState } from '../ai/missionManager';
import { AABB, Quat, Vec3 } from '../core/math';
import { DRONE, GRAVITY } from '../physics/droneSpec';
import { SOLID } from '../physics/staticWorld';
import { PathPoint, SegmentKind } from '../procedural/roadGraph';
import { Light } from '../procedural/trafficLightSystem';
import type { Simulation } from '../simulation';
import type { Stage } from './stage';
import { NAV_COLORS } from './fleetLayer';
import type { Materials } from './materials';
import type { Rgba } from './overlay';
import { BoxShapes, LineShapes } from './overlay';

export const DEBUG_LAYERS = ['bvh', 'octreeOccupied', 'octreeFree', 'paths', 'lidar', 'vectors', 'roads', 'wind'] as const;
export type DebugLayer = (typeof DEBUG_LAYERS)[number];

/** Nodes of the tree down to this depth are shown everywhere, the rest only near the focus. */
const BVH_FAR_DEPTH = 6;
const BVH_NEAR = 170;
const OCTREE_NEAR = 95;
/** The boxes near the focus are gathered again after it has moved this far. */
const REGATHER = 14;
const VECTORS_NEAR = 450;
const SIGNALS_NEAR = 220;

const LIDAR_RANGE = 60;
const LIDAR_RAYS = 72;
/** Elevation of each ring of rays. */
const LIDAR_RINGS = [0, -0.32, 0.32] as const;

const WIND_SIDE = 13;
const WIND_LEVELS = [6, 34, 80] as const;
const WIND_STEP = 20;
const WIND_POINTS = WIND_SIDE * WIND_SIDE * WIND_LEVELS.length;
/** The wind field is sampled a part per picture. */
const WIND_SHARE = 4;

const ROAD: Rgba = [0.1, 0.55, 0.9, 0.7];
const CONNECTOR: Rgba = [0.55, 0.35, 0.95, 0.55];
const CLOSED: Rgba = [1, 0.12, 0.05, 0.9];
const LIGHTS: Readonly<Record<Light, Rgba>> = { [Light.RED]: [1.6, 0.08, 0.04, 1], [Light.YELLOW]: [1.5, 0.85, 0.05, 1], [Light.GREEN]: [0.05, 1.3, 0.3, 1] };
const OCCUPIED_COLOR: Rgba = [1, 0.22, 0.08, 0.35];
const FREE_COLOR: Rgba = [0.1, 0.75, 0.5, 0.22];
const THRUST: Rgba = [1.5, 0.6, 0.05, 1];
const VELOCITY: Rgba = [0.1, 1.2, 0.35, 1];
const FORCE: Rgba = [1.3, 0.15, 0.9, 1];

/** Draws what the engine thinks. Every layer can be switched on its own and costs one or two draw calls. */
export class DebugVisualizer {
  private readonly bvh: BoxShapes;
  private readonly occupied: BoxShapes;
  private readonly free: BoxShapes;
  private readonly roads: LineShapes;
  /** Everything that is drawn anew for every picture. */
  private readonly lines: LineShapes;
  private readonly boxes: BoxShapes;
  private readonly gathered = { bvh: new Gathered(), octree: new Gathered(), roads: -1 };
  private readonly wind = { data: new Float32Array(WIND_POINTS * 6), next: 0, valid: 0 };
  private readonly stopLines: { x: number; z: number; tx: number; tz: number; junction: number; axis: 0 | 1 }[] = [];

  constructor(private readonly sim: Simulation, stage: Stage, materials: Materials, readonly show: Record<DebugLayer, boolean>) {
    this.bvh = new BoxShapes(stage, materials, 1024);
    this.occupied = new BoxShapes(stage, materials, 1024);
    this.free = new BoxShapes(stage, materials, 1024);
    this.roads = new LineShapes(stage, materials, 4096);
    this.lines = new LineShapes(stage, materials, 1024, 'faint');
    this.boxes = new BoxShapes(stage, materials, 256, 'faint');
    for (const s of sim.graph.segments) {
      if (s.kind !== SegmentKind.LANE || !sim.graph.junctions[s.junction].signalled) continue;
      s.sample(s.length, AT);
      this.stopLines.push({ x: AT.x, z: AT.z, tx: AT.tx, tz: AT.tz, junction: s.junction, axis: (sim.graph.roads[s.road].dir & 1) as 0 | 1 });
    }
  }

  /**
   * @param focus   point around which the dense layers are drawn
   * @param subject entity index of the drone whose LiDAR is shown, or -1 for the one nearest to the focus
   */
  update(focus: Vec3, subject: number, alpha: number): void {
    const { show, sim, gathered } = this;
    if (show.bvh && gathered.bvh.stale(sim.statics.version, focus)) this.gatherBvh(focus);
    this.bvh.visible = show.bvh;
    if ((show.octreeOccupied || show.octreeFree) && gathered.octree.stale(sim.tree.version, focus)) this.gatherOctree(focus);
    this.occupied.visible = show.octreeOccupied;
    this.free.visible = show.octreeFree;
    if (show.roads && gathered.roads !== sim.statics.version) {
      gathered.roads = sim.statics.version;
      this.gatherRoads();
    }
    this.roads.visible = show.roads;

    this.lines.begin();
    this.boxes.begin();
    if (show.paths) this.drawPaths(alpha);
    if (show.vectors) this.drawVectors(focus, alpha);
    if (show.lidar) this.drawLidar(focus, subject, alpha);
    if (show.roads) this.drawSignals(focus);
    if (show.wind) this.drawWind(focus);
    this.lines.end();
    this.boxes.end();
  }

  private gatherBvh(focus: Vec3): void {
    const { bvh } = this.sim.statics;
    this.bvh.begin();
    bvh.visit((node, leaf, depth) => {
      const o = node * 6;
      const b = bvh.bounds;
      const dx = Math.max(b[o] - focus.x, 0, focus.x - b[o + 3]);
      const dz = Math.max(b[o + 2] - focus.z, 0, focus.z - b[o + 5]);
      const near = Math.hypot(dx, dz) < BVH_NEAR;
      // The slab under the city would only frame the whole picture.
      if ((depth > BVH_FAR_DEPTH && !near) || b[o + 3] - b[o] > 3000) return;
      const hue = leaf ? 0.33 : (depth * 0.11) % 1;
      this.bvh.box(
        (b[o] + b[o + 3]) / 2, (b[o + 1] + b[o + 4]) / 2, (b[o + 2] + b[o + 5]) / 2, 0,
        (b[o + 3] - b[o]) / 2 + 0.05, (b[o + 4] - b[o + 1]) / 2 + 0.05, (b[o + 5] - b[o + 2]) / 2 + 0.05,
        rainbow(hue), leaf ? 1.2 : 1.8, leaf ? 0.8 : 0.65,
      );
    });
    this.bvh.end();
  }

  private gatherOctree(focus: Vec3): void {
    const octree = this.sim.tree;
    this.occupied.begin();
    this.free.begin();
    REGION.set(focus.x - OCTREE_NEAR, focus.y - OCTREE_NEAR, focus.z - OCTREE_NEAR, focus.x + OCTREE_NEAR, focus.y + OCTREE_NEAR, focus.z + OCTREE_NEAR);
    octree.forEachLeaf(REGION, (node, state) => {
      octree.boundsOf(node, CELL);
      const into = state === OCCUPIED ? this.occupied : state === FREE ? this.free : null;
      const h = (CELL.maxX - CELL.minX) / 2;
      into?.box(CELL.minX + h, CELL.minY + h, CELL.minZ + h, 0, h - 0.12, h - 0.12, h - 0.12, state === OCCUPIED ? OCCUPIED_COLOR : FREE_COLOR, 1.1);
    });
    this.occupied.end();
    this.free.end();
  }

  private gatherRoads(): void {
    const { graph } = this.sim;
    this.roads.begin();
    for (const s of graph.segments) {
      const lane = s.kind === SegmentKind.LANE;
      const color = graph.closed[s.id] !== 0 ? CLOSED : lane ? ROAD : CONNECTOR;
      const n = lane ? 1 : 7;
      s.sample(0, AT);
      let { x, z } = AT;
      for (let k = 1; k <= n; k++) {
        s.sample((s.length * k) / n, AT);
        this.roads.line(x, 0.25, z, AT.x, 0.25, AT.z, color, lane ? 2.2 : 1.4, k === n ? (lane ? 12 : 7) : 0);
        ({ x, z } = AT);
      }
    }
    this.roads.end();
  }

  private drawSignals(focus: Vec3): void {
    const { traffic, tick } = this.sim;
    for (const l of this.stopLines) {
      if (Math.abs(l.x - focus.x) > SIGNALS_NEAR || Math.abs(l.z - focus.z) > SIGNALS_NEAR) continue;
      const color = LIGHTS[traffic.lights.light(l.junction, l.axis, tick)];
      this.lines.line(l.x - l.tz * 1.5, 0.3, l.z + l.tx * 1.5, l.x + l.tz * 1.5, 0.3, l.z - l.tx * 1.5, color, 4);
    }
  }

  private drawPaths(alpha: number): void {
    const { sim } = this;
    const { nav, path } = sim.c;
    const { indices, count } = sim.drones.refresh();
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      const p = path.get(i);
      if (!p || p.length < 6) continue;
      const [r, g, b] = NAV_COLORS[nav.state[i] as NavState];
      const color: Rgba = [r, g, b, 0.95];
      sim.history.sample(i, alpha, P, Q);
      let { x, y, z } = P;
      const last = p.length / 3 - 1;
      for (let w = Math.min(nav.leg[i], last - 1) + 1; w <= last; w++) {
        this.lines.line(x, y, z, p[w * 3], p[w * 3 + 1], p[w * 3 + 2], color, 2.2);
        x = p[w * 3];
        y = p[w * 3 + 1];
        z = p[w * 3 + 2];
        const size = w === last ? 1.1 : 0.45;
        this.boxes.box(x, y, z, Math.PI / 4, size, size, size, color, 1.8);
      }
    }
  }

  private drawVectors(focus: Vec3, alpha: number): void {
    const { sim } = this;
    const { rotor, body, control } = sim.c;
    const { indices, count } = sim.drones.refresh();
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      sim.history.sample(i, alpha, P, Q);
      if (P.distanceTo(focus) > VECTORS_NEAR) continue;
      const thrust = DRONE.kf * (rotor.w0[i] ** 2 + rotor.w1[i] ** 2 + rotor.w2[i] ** 2 + rotor.w3[i] ** 2);
      const weight = DRONE.mass * GRAVITY;
      this.lines.arrow(P, Q.rotate(UP, V), (3 * thrust) / weight, THRUST);
      if (Math.hypot(body.vx[i], body.vy[i], body.vz[i]) > 0.3) this.lines.arrow(P, V.set(body.vx[i], body.vy[i], body.vz[i]), 0.35, VELOCITY);
      this.lines.arrow(P, V.set(control.fx[i], control.fy[i] - weight, control.fz[i]), 3 / weight, FORCE, 2, 9);
    }
  }

  private drawLidar(focus: Vec3, subject: number, alpha: number): void {
    const { sim } = this;
    const i = subject >= 0 && sim.c.nav.present[subject] === 1 ? subject : this.nearest(focus);
    if (i < 0) return;
    sim.history.sample(i, alpha, P, Q);
    for (const elevation of LIDAR_RINGS) {
      const y = Math.sin(elevation);
      const c = Math.cos(elevation);
      for (let k = 0; k < LIDAR_RAYS; k++) {
        const a = (k * 2 * Math.PI) / LIDAR_RAYS;
        Q.rotate(V.set(Math.sin(a) * c, y, Math.cos(a) * c), D);
        const hit = sim.statics.raycast(P, D, LIDAR_RANGE, SOLID);
        const t = hit ? sim.statics.hit.t : LIDAR_RANGE;
        const u = t / LIDAR_RANGE;
        const color: Rgba = hit ? [1.4 * (1 - u) + 0.1, 0.9 * u + 0.1, 0.12, 0.85] : [0.1, 0.45, 0.7, 0.14];
        this.lines.line(P.x, P.y, P.z, P.x + D.x * t, P.y + D.y * t, P.z + D.z * t, color, 1.1);
        if (hit) this.boxes.box(P.x + D.x * t, P.y + D.y * t, P.z + D.z * t, 0, 0.13, 0.13, 0.13, color, 2.4);
      }
    }
  }

  private nearest(focus: Vec3): number {
    const { sim } = this;
    const { px, py, pz } = sim.c.transform;
    const { indices, count } = sim.drones.refresh();
    let best = -1;
    let least = Infinity;
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      const d = Math.hypot(px[i] - focus.x, py[i] - focus.y, pz[i] - focus.z) + (sim.c.nav.state[i] === NavState.IDLE ? 500 : 0);
      if (d < least) {
        least = d;
        best = i;
      }
    }
    return best;
  }

  private drawWind(focus: Vec3): void {
    const { sim, wind } = this;
    const { data } = wind;
    const n = Math.ceil(WIND_POINTS / WIND_SHARE);
    // The grid stays where it is while the focus moves by less than a step.
    const x0 = (Math.round(focus.x / WIND_STEP) - (WIND_SIDE - 1) / 2) * WIND_STEP;
    const z0 = (Math.round(focus.z / WIND_STEP) - (WIND_SIDE - 1) / 2) * WIND_STEP;
    for (let k = 0; k < n; k++) {
      const p = wind.next;
      wind.next = (wind.next + 1) % WIND_POINTS;
      wind.valid = Math.min(WIND_POINTS, wind.valid + 1);
      const cell = p % (WIND_SIDE * WIND_SIDE);
      P.set(x0 + (cell % WIND_SIDE) * WIND_STEP, WIND_LEVELS[(p - cell) / (WIND_SIDE * WIND_SIDE)], z0 + Math.floor(cell / WIND_SIDE) * WIND_STEP);
      sim.wind.sample(P, sim.wind.wakeAt(sim.statics, P), V);
      data.set([P.x, P.y, P.z, V.x, V.y, V.z], p * 6);
    }
    for (let p = 0; p < wind.valid; p++) {
      const o = p * 6;
      P.set(data[o], data[o + 1], data[o + 2]);
      V.set(data[o + 3], data[o + 4], data[o + 5]);
      const speed = V.length();
      if (speed > 0.05) this.lines.arrow(P, V, 1.1, rainbow(0.55 - Math.min(0.55, speed / 28)), 1.8, 8);
    }
  }

  dispose(): void {
    for (const s of [this.bvh, this.occupied, this.free, this.roads, this.lines, this.boxes]) s.dispose();
  }
}

/** Remembers from where and from which state of the world a layer was gathered. */
class Gathered {
  private version = -1;
  private readonly at = new Vec3(Infinity, 0, 0);

  stale(version: number, focus: Vec3): boolean {
    if (version === this.version && this.at.distanceTo(focus) < REGATHER) return false;
    this.version = version;
    this.at.copy(focus);
    return true;
  }
}

function rainbow(h: number): Rgba {
  return [0.55 + 0.5 * Math.cos(6.283 * h), 0.55 + 0.5 * Math.cos(6.283 * (h - 0.333)), 0.55 + 0.5 * Math.cos(6.283 * (h - 0.667)), 1];
}

const AT = new PathPoint();
const REGION = new AABB();
const CELL = new AABB();
const P = new Vec3();
const V = new Vec3();
const D = new Vec3();
const Q = new Quat();
const UP = new Vec3(0, 1, 0);
