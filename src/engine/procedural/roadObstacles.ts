import { IntList } from '../core/intList';
import { AABB } from '../core/math/aabb';
import { VEHICLES } from '../physics/vehiclePhysics';
import { rectOverlap } from '../physics/collision';
import type { StaticWorld } from '../physics/staticWorld';
import { GROUND, SOLID } from '../physics/staticWorld';
import type { RoadGraph } from './roadGraph';
import { PathPoint, SegmentKind } from './roadGraph';

/** Boxes that reach into this range of heights are in the way of vehicles. */
const LOW = 0.1;
const HIGH = Math.max(...VEHICLES.map((v) => v.height)) + 0.2;
/** Distance between the slices that are tested along a segment. */
const STEP = 0.5;
/** Half width kept free: the widest vehicle, and more on connectors, where long vehicles cut the corner. */
const LANE_HALF = 1.5;
const CONNECTOR_HALF = 2;

/** Closes lanes and connectors on which something solid stands. */
export class RoadObstacles {
  /** x0, z0, x1, z1 of the corridor of every segment. */
  private readonly bounds: Float64Array;
  private readonly found = new IntList(32);

  constructor(private readonly graph: RoadGraph, private readonly statics: StaticWorld) {
    const { segments } = graph;
    this.bounds = new Float64Array(segments.length * 4);
    for (const seg of segments) {
      const half = seg.kind === SegmentKind.LANE ? LANE_HALF : CONNECTOR_HALF;
      let x0 = Infinity;
      let z0 = Infinity;
      let x1 = -Infinity;
      let z1 = -Infinity;
      for (let k = 0; k < seg.samples.length; k += 4) {
        x0 = Math.min(x0, seg.samples[k]);
        x1 = Math.max(x1, seg.samples[k]);
        z0 = Math.min(z0, seg.samples[k + 1]);
        z1 = Math.max(z1, seg.samples[k + 1]);
      }
      this.bounds.set([x0 - half, z0 - half, x1 + half, z1 + half], seg.id * 4);
    }
    this.update(new AABB().set(-Infinity, -Infinity, -Infinity, Infinity, Infinity, Infinity));
  }

  /** Looks again at every segment that passes through `region`. Call it with the union of the old and the new bounds. */
  update(region: AABB): void {
    if (region.minY > HIGH || region.maxY < LOW) return;
    const { bounds: b, graph } = this;
    for (const seg of graph.segments) {
      const o = seg.id * 4;
      if (b[o] > region.maxX || b[o + 2] < region.minX || b[o + 1] > region.maxZ || b[o + 3] < region.minZ) continue;
      graph.setObstacles(seg.id, this.scan(seg.id));
    }
  }

  /** Arc lengths at which obstacles begin on a segment. */
  private scan(segment: number): number[] {
    const { statics: w, bounds: b, found } = this;
    const o = segment * 4;
    REGION.set(b[o], LOW, b[o + 1], b[o + 2], HIGH, b[o + 3]);
    w.queryRegion(REGION, SOLID, found.clear());
    const starts: number[] = [];
    if (found.length === 0) return starts;
    const seg = this.graph.segments[segment];
    const half = seg.kind === SegmentKind.LANE ? LANE_HALF : CONNECTOR_HALF;
    const slices = Math.ceil(seg.length / STEP);
    const depth = seg.length / slices / 2;
    let blocked = false;
    for (let k = 0; k < slices; k++) {
      seg.sample((2 * k + 1) * depth, AT);
      let hit = false;
      for (let f = 0; f < found.length && !hit; f++) {
        const id = found.data[f];
        if ((w.flags[id] & GROUND) !== 0) continue;
        hit = rectOverlap(w.cx[id] - AT.x, w.cz[id] - AT.z, AT.tx, AT.tz, half, depth, w.sin[id], w.cos[id], w.hx[id], w.hz[id]);
      }
      // Never exactly 0: "beyond arc length 0" has to include an obstacle at the very beginning.
      if (hit && !blocked) starts.push(Math.max(2 * k * depth, 1e-3));
      blocked = hit;
    }
    return starts;
  }
}

const REGION = new AABB();
const AT = new PathPoint();
