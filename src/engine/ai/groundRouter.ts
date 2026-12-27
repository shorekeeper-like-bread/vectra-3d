import { IndexedHeap } from '../core/heap';
import type { RoadGraph } from '../procedural/roadGraph';
import { ARTERIAL_SPEED, Turn } from '../procedural/roadGraph';

/** Expected delay of a junction and extra cost of its turns, in seconds. */
const SIGNAL_DELAY = 7;
const LEFT_PENALTY = 5;
const RIGHT_PENALTY = 1.5;
/** Travel time multiplies by up to 1 + this as a road fills up. */
const CONGESTION_WEIGHT = 4;

/** A* over directed roads. Costs are travel times weighted with the live occupancy of each road. */
export class GroundRouter {
  /** Share of each road's storage in use, 0..1. Updated by the traffic system. */
  readonly occupancy: Float64Array;
  private readonly g: Float64Array;
  private readonly parent: Int32Array;
  /** Search in which a road was reached (even) or expanded (odd). */
  private readonly stamp: Int32Array;
  private epoch = 0;
  private readonly open: IndexedHeap;

  constructor(private readonly graph: RoadGraph) {
    const n = graph.roads.length;
    this.occupancy = new Float64Array(n);
    this.g = new Float64Array(n);
    this.parent = new Int32Array(n);
    this.stamp = new Int32Array(n);
    this.open = new IndexedHeap(n);
  }

  /** Is any lane of the road open? */
  isOpen(road: number): boolean {
    for (const l of this.graph.roads[road].lanes) if (this.graph.closed[l] === 0) return true;
    return false;
  }

  /**
   * Roads to drive after `from` to reach `goal`, both ends included, or null if there is no way.
   * @param lane restricts the first turn to what this lane allows (the driver can no longer change lanes), or -1
   * @param banned connector that must not be the first turn, or -1
   */
  route(from: number, goal: number, lane = -1, banned = -1): number[] | null {
    const { graph, g, parent, stamp, open } = this;
    const { segments, roads, closed } = graph;
    this.epoch += 2;
    const reached = this.epoch;
    const expanded = this.epoch + 1;
    open.clear();
    g[from] = 0;
    parent[from] = -1;
    stamp[from] = reached;
    open.key[from] = 0;
    open.update(from);
    for (let r = open.pop(); r >= 0; r = open.pop()) {
      stamp[r] = expanded;
      if (r === goal && r !== from) {
        const path: number[] = [];
        for (let k = r; k >= 0; k = parent[k]) path.push(k);
        return path.reverse();
      }
      const { lanes } = roads[r];
      for (let l = 0; l < lanes.length; l++) {
        // Whoever is on a closed lane already and can still drive is past the obstacle.
        if (r === from ? lane >= 0 && lanes[l] !== lane : closed[lanes[l]] === 1) continue;
        const { next } = segments[lanes[l]];
        for (let k = 0; k < next.length; k++) {
          const c = segments[next[k]];
          if (closed[c.id] === 1 || closed[c.next[0]] === 1 || (r === from && c.id === banned)) continue;
          const to = c.road;
          if (stamp[to] === expanded) continue;
          const crowd = this.occupancy[to];
          const cost =
            g[r] +
            (c.length + roads[to].length * (1 + CONGESTION_WEIGHT * crowd * crowd)) / roads[to].speed +
            (graph.junctions[c.junction].signalled ? SIGNAL_DELAY : 0) +
            (c.turn === Turn.LEFT ? LEFT_PENALTY : c.turn === Turn.RIGHT ? RIGHT_PENALTY : 0);
          if (stamp[to] === reached && g[to] <= cost) continue;
          stamp[to] = reached;
          g[to] = cost;
          parent[to] = r;
          open.key[to] = cost + this.estimate(to, goal);
          open.update(to);
        }
      }
    }
    return null;
  }

  /** Lower bound of the remaining travel time: Manhattan distance between road ends at the highest speed limit. */
  private estimate(road: number, goal: number): number {
    const { roads, junctions } = this.graph;
    const a = junctions[roads[road].to];
    const b = junctions[roads[goal].to];
    return (Math.abs(a.x - b.x) + Math.abs(a.z - b.z)) / ARTERIAL_SPEED;
  }
}
