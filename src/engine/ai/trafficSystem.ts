import type { Components } from '../components';
import type { Entity, Query, World } from '../core/ecs/world';
import { NULL_ENTITY } from '../core/ecs/world';
import type { EventRing } from '../core/events';
import { EventType } from '../core/events';
import { IntList } from '../core/intList';
import { FIXED_DT } from '../core/loop';
import { AABB } from '../core/math/aabb';
import { OBB } from '../core/math/obb';
import { hash32 } from '../core/math/rng';
import { wrapAngle } from '../core/math/scalar';
import { Vec3 } from '../core/math/vec3';
import { obbOverlap, rectOverlap } from '../physics/collision';
import type { KinematicBodies } from '../physics/dronePhysics';
import { SpatialHash3D } from '../physics/spatialHash';
import type { StaticWorld } from '../physics/staticWorld';
import { GROUND, SOLID } from '../physics/staticWorld';
import type { VehicleSpec } from '../physics/vehiclePhysics';
import {
  driveBicycle, idmFollow, idmFree, MAX_BRAKE, MIN_GAP, mobilGain, safeSpeed, VehiclePose, VEHICLES,
} from '../physics/vehiclePhysics';
import type { RoadGraph, Segment } from '../procedural/roadGraph';
import { JUNCTION_TAIL, LANE_WIDTH, PathPoint, SegmentKind, Turn } from '../procedural/roadGraph';
import { IntersectionControl, Light, TrafficLightSystem } from '../procedural/trafficLightSystem';
import { GroundRouter } from './groundRouter';

/** Room a waiting vehicle takes up beyond its own length. A little more than the standstill gap, because IDM creeps. */
const QUEUE_GAP = MIN_GAP + 0.5;
/** Distance between the front bumper of the first waiting vehicle and the stop line. */
const STOP_GAP = 1;
/** Deceleration at which a driver starts to slow down for a bend, m/s². */
const BEND_BRAKE = 1.5;
/** Clearance the hard speed limiter keeps whatever IDM says. */
const HARD_GAP = 0.6;

const LANE_CHANGE_TIME = 2.8;
/** Shortest lane change in vehicle lengths. Sharper ones swing a corner of the vehicle out of its two lanes. */
const LANE_CHANGE_LENGTHS = 3;
/** A lane change must end this far before the stop line. */
const LANE_CHANGE_END = 3;
const LANE_CHANGE_SAFE_BRAKE = 3;
const LANE_CHANGE_THRESHOLD = 0.3;
const LANE_CHANGE_COOLDOWN = 240;
/** Lateral clearance when a lane changer pulls out from behind a standing vehicle. */
const PASSING_CLEARANCE = 0.3;

/** Seconds a standing vehicle needs to get its front bumper across the stop line. */
const CROSS_TIME = 1.4;
/** Seconds a vehicle waits for room behind a green light before it looks for another way. */
const BLOCKED_PATIENCE = 6;
/**
 * Largest share of the lanes' storage that vehicles may take up. Throughput per vehicle halves between 40 % and 70 % and
 * a closed network that is nearly full locks up for good: every exit lane is full of vehicles waiting for a full one.
 */
const MAX_FILL = 0.5;
/** Speed that a vehicle loses beyond what its brakes can do before that counts as a collision with an obstacle. */
const CRASH_MARGIN = 1;
/** Seconds a vehicle stands in front of an obstacle before it is towed away. */
const TOW_TIME = 20;
/** Ticks between two attempts to add a missing vehicle. */
const SPAWN_INTERVAL = 12;

/**
 * Ground traffic. Every tick decides from the state at its start and then moves all vehicles:
 * order per lane → junction arbitration → IDM accelerations → lane changes → bicycle kinematics.
 */
export class TrafficSystem implements KinematicBodies {
  readonly lights: TrafficLightSystem;
  readonly control: IntersectionControl;
  readonly router: GroundRouter;
  readonly vehicles: Query;
  /** Vehicles removed because of an obstacle. */
  towed = 0;
  /** Most vehicles the network takes. */
  readonly capacity: number;

  /** Vehicles per segment, front to rear: `list[start[seg] .. start[seg + 1])`. Lane changers appear in both lanes. */
  private readonly start: Int32Array;
  private readonly cursor: Int32Array;
  private list = new Int32Array(256);
  /** Per entity: position in the list of its segment and in the list of the lane it is leaving. */
  private slot = new Int32Array(0);
  private slotFrom = new Int32Array(0);
  /** Per entity: highest speed allowed after this tick. */
  private cap = new Float64Array(0);
  /** Per entity: last tick in which it overlapped another vehicle. */
  private hitTick = new Int32Array(0);

  private readonly hash = new SpatialHash3D(8);
  private readonly near = new IntList(64);

  // Working set of `accelerate`: own speed, distance to what it reacts to, and the results so far. Doubles kept in
  // fields are not boxed, arguments of calls that are not inlined are.
  private speed = 0;
  private distance = 0;
  private accel = 0;
  private limit = 0;
  /** Speed that something solid on the road still allows. */
  private solid = 0;
  /** Lane change being judged: distance covered so far and in total. */
  private covered = 0;
  private span = 0;

  private readonly grant: (vehicle: number) => void;

  constructor(
    private readonly world: World,
    private readonly c: Components,
    readonly graph: RoadGraph,
    private readonly events: EventRing,
    private readonly seed: number,
  ) {
    this.lights = new TrafficLightSystem(graph);
    this.control = new IntersectionControl(graph);
    this.router = new GroundRouter(graph);
    this.vehicles = world.query(c.transform, c.vehicle);
    this.start = new Int32Array(graph.segments.length + 1);
    this.cursor = new Int32Array(graph.segments.length);
    let storage = 0;
    for (const s of graph.segments) if (s.kind === SegmentKind.LANE) storage += this.control.storage[s.id];
    this.capacity = Math.floor((MAX_FILL * storage) / VEHICLES.reduce((sum, t) => sum + t.share * (t.length + QUEUE_GAP), 0));
    this.grant = (i) => {
      const { vehicle: a } = this.c;
      a.resv[i] = a.next[i];
      a.since[i] = -1;
      a.blockT[i] = 0;
      this.control.load[graph.segments[a.next[i]].next[0]] += VEHICLES[a.kind[i]].length + QUEUE_GAP;
    };
  }

  step(tick: number): void {
    this.rank();
    const { indices, count } = this.vehicles;
    this.reportHeld(tick);
    this.requestTurns(tick);
    this.control.resolve(this.grant);
    for (let k = 0; k < count; k++) this.accelerate(indices[k], tick);
    for (let k = 0; k < count; k++) this.maneuver(indices[k], tick);
    for (let k = 0; k < count; k++) this.drive(indices[k], tick);
    this.detectCollisions(tick);
  }

  // ── Population ────────────────────────────────────────────────────────────────────────────────────────────────────

  /**
   * Adds a vehicle with its centre at arc length `at` of a lane. Returns `NULL_ENTITY` if it would touch or cut off
   * another vehicle, if vehicles already on their way need the room, or if the network has reached its capacity.
   */
  spawn(kind: number, lane: number, at: number, speed: number, tick: number): Entity {
    const { graph, c } = this;
    const { vehicle: a, transform: t } = c;
    const seg = graph.segments[lane];
    const spec = VEHICLES[kind];
    const half = spec.length / 2;
    if (seg.kind !== SegmentKind.LANE || graph.closed[lane] === 1) return NULL_ENTITY;
    if (at < JUNCTION_TAIL || at + half + STOP_GAP > seg.length) return NULL_ENTITY;
    let v = Math.min(speed, seg.speed, safeSpeed(0, seg.length - at - half - STOP_GAP, FIXED_DT));
    let load = spec.length + QUEUE_GAP;
    const { indices, count } = this.vehicles.refresh();
    if (count >= this.capacity) return NULL_ENTITY;
    for (let k = 0; k < count; k++) {
      const j = indices[k];
      const other = VEHICLES[a.kind[j]];
      const on = graph.segments[a.seg[j]];
      const crossing = on.kind === SegmentKind.CONNECTOR;
      const heading = crossing ? on.next[0] : a.resv[j] === a.next[j] ? graph.segments[a.next[j]].next[0] : -1;
      const here = on.id === lane || a.lcFrom[j] === lane;
      // The tail of a vehicle that has just entered the junction is still in this lane.
      const leaving = crossing && on.prev[0] === lane;
      if (!here && !leaving && heading !== lane) continue;
      if (here || heading === lane) load += other.length + QUEUE_GAP;
      if (load > this.control.storage[lane]) return NULL_ENTITY;
      if (heading === lane) {
        // Coming out of the junction: must be able to stop comfortably behind the newcomer.
        const way = (crossing ? on.length : on.length + graph.segments[a.next[j]].length) - a.s[j] + at;
        if (way - half - other.length / 2 < MIN_GAP + (a.v[j] * a.v[j]) / (2 * other.brake)) return NULL_ENTITY;
      } else {
        const where = leaving ? seg.length + a.s[j] : a.s[j];
        const gap = Math.abs(where - at) - half - other.length / 2;
        const behind = where < at;
        if (gap < MIN_GAP + (behind ? (a.v[j] * a.v[j]) / (2 * other.brake) : 0)) return NULL_ENTITY;
        if (!behind) v = Math.min(v, safeSpeed(a.v[j], gap - MIN_GAP, FIXED_DT));
      }
    }

    const e = this.world.create();
    const i = this.world.add(t, e);
    this.world.add(a, e);
    a.kind[i] = kind;
    a.color[i] = hash32(this.seed ^ 0x51ed, e);
    a.eager[i] = 0.9 + 0.16 * (hash32(this.seed ^ 0x2b7, e) / 4294967296);
    a.seg[i] = lane;
    a.s[i] = at;
    a.v[i] = Math.max(0, v);
    a.resv[i] = a.since[i] = a.lcFrom[i] = -1;
    a.lcTick[i] = tick - LANE_CHANGE_COOLDOWN;
    seg.sample(at, POINT);
    t.px[i] = POINT.x;
    t.py[i] = spec.height / 2;
    t.pz[i] = POINT.z;
    a.yaw[i] = Math.atan2(POINT.tx, POINT.tz);
    this.writeRotation(i);
    // Routing weighs roads by their traffic. Counting it here keeps a freshly loaded scene identical to a running one.
    this.rank();
    this.newDestination(i, tick);
    return e;
  }

  /** Tries random places until `count` more vehicles are on the road; returns how many were added. */
  populate(count: number, tick: number): number {
    const { segments } = this.graph;
    let added = 0;
    for (let n = 0; n < count * 30 && added < count; n++) {
      const h = hash32(hash32(this.seed, tick), n);
      const lane = h % segments.length;
      let share = hash32(h, 1) / 4294967296;
      let kind = 0;
      while (kind < VEHICLES.length - 1 && share >= VEHICLES[kind].share) share -= VEHICLES[kind++].share;
      const at = JUNCTION_TAIL + (hash32(h, 2) / 4294967296) * (segments[lane].length - JUNCTION_TAIL);
      if (this.spawn(kind, lane, at, segments[lane].speed * 0.7, tick) !== NULL_ENTITY) added++;
    }
    return added;
  }

  /**
   * Keeps the number of vehicles near `target`: another one now and then, or one less per tick. Tows away vehicles that
   * an obstacle keeps from ever moving again.
   */
  manage(target: number, tick: number): void {
    const { indices, count } = this.vehicles.refresh();
    const { stopT } = this.c.vehicle;
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      if (stopT[i] < TOW_TIME || !this.walledIn(i)) continue;
      this.world.destroy(this.world.entityAt(i));
      this.towed++;
      return;
    }
    if (count > target) this.world.destroy(this.world.entityAt(indices[count - 1]));
    else if (count < target && tick % SPAWN_INTERVAL === 0) this.populate(1, tick);
  }

  /** Is there something solid ahead on the segment of a vehicle, or on the way through a junction it is committed to? */
  private walledIn(i: number): boolean {
    const { graph } = this;
    const { segments, closed } = graph;
    const { seg, s, next, resv } = this.c.vehicle;
    const on = segments[seg[i]];
    if (closed[on.id] === 1 && graph.obstacleAhead(on.id, s[i]) < Infinity) return true;
    if (on.kind === SegmentKind.CONNECTOR) return closed[on.next[0]] === 1;
    return resv[i] === next[i] && (closed[next[i]] === 1 || closed[segments[next[i]].next[0]] === 1);
  }

  /** Removes every vehicle that something solid has been placed on. */
  clearFootprints(statics: StaticWorld, tick: number): void {
    const { indices, count } = this.vehicles.refresh();
    const { transform: t } = this.c;
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      this.load(k, HULL, CENTER);
      statics.queryRegion(HULL.toAABB(REGION), SOLID, this.near.clear());
      for (let n = 0; n < this.near.length; n++) {
        const id = this.near.data[n];
        if ((statics.flags[id] & GROUND) !== 0 || !obbOverlap(HULL, statics.getOBB(id, WALL))) continue;
        this.events.push(EventType.VEHICLE_STATIC, tick, i, statics.owner[id], t.px[i], t.py[i], t.pz[i], 0);
        this.world.destroy(this.world.entityAt(i));
        this.towed++;
        break;
      }
    }
  }

  // ── KinematicBodies: what drones can bump into ────────────────────────────────────────────────────────────────────

  get count(): number {
    return this.vehicles.count;
  }

  entity(k: number): number {
    return this.vehicles.indices[k];
  }

  radius(k: number): number {
    return RADII[this.c.vehicle.kind[this.vehicles.indices[k]]];
  }

  position(k: number, out: Vec3): void {
    const i = this.vehicles.indices[k];
    const { transform: t } = this.c;
    out.set(t.px[i], t.py[i], t.pz[i]);
  }

  load(k: number, box: OBB, velocity: Vec3): void {
    const i = this.vehicles.indices[k];
    const { transform: t, vehicle: a } = this.c;
    const spec = VEHICLES[a.kind[i]];
    const cos = Math.cos(a.yaw[i]);
    const sin = Math.sin(a.yaw[i]);
    box.setYaw(t.px[i], t.py[i], t.pz[i], spec.width / 2, spec.height / 2, spec.length / 2, cos, sin);
    velocity.set(sin * a.v[i], 0, cos * a.v[i]);
  }

  // ── Order on every lane ───────────────────────────────────────────────────────────────────────────────────────────

  private rank(): void {
    const { start, cursor, world, graph, router } = this;
    const { indices, count } = this.vehicles.refresh();
    const { vehicle: a } = this.c;
    if (this.slot.length < world.capacity) {
      this.slot = new Int32Array(world.capacity);
      this.slotFrom = new Int32Array(world.capacity);
      this.cap = new Float64Array(world.capacity);
      const hits = new Int32Array(world.capacity).fill(-2);
      hits.set(this.hitTick);
      this.hitTick = hits;
    }
    if (this.list.length < count * 2) this.list = new Int32Array(count * 4);
    const { list, slot, slotFrom } = this;
    const { seg, lcFrom, s, kind } = a;
    const { roads, segments } = graph;
    start.fill(0);
    router.occupancy.fill(0);
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      start[seg[i] + 1]++;
      if (lcFrom[i] >= 0) start[lcFrom[i] + 1]++;
      const road = roads[segments[seg[i]].road];
      router.occupancy[road.id] += (VEHICLES[kind[i]].length + QUEUE_GAP) / (road.length * road.lanes.length);
    }
    for (let q = 0; q < cursor.length; q++) {
      cursor[q] = start[q];
      start[q + 1] += start[q];
    }
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      for (let lane = seg[i]; lane >= 0; lane = lane === seg[i] ? lcFrom[i] : -1) {
        // Insertion keeps descending arc length; equal positions stay in index order.
        let p = cursor[lane]++;
        while (p > start[lane] && s[list[p - 1]] < s[i]) {
          list[p] = list[p - 1];
          p--;
        }
        list[p] = i;
      }
    }
    for (let q = 0; q < cursor.length; q++) {
      for (let p = start[q]; p < start[q + 1]; p++) {
        const i = list[p];
        if (seg[i] === q) slot[i] = p;
        else slotFrom[i] = p;
      }
    }
  }

  // ── Junctions ─────────────────────────────────────────────────────────────────────────────────────────────────────

  /** Tells the junctions which connectors are taken and how full the lanes are. */
  private reportHeld(tick: number): void {
    const { control, graph } = this;
    const { segments, closed } = graph;
    const { indices, count } = this.vehicles;
    const { seg, s, v, kind, next, resv, lcFrom } = this.c.vehicle;
    control.begin();
    const { load } = control;
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      const on = segments[seg[i]];
      const spec = VEHICLES[kind[i]];
      const room = spec.length + QUEUE_GAP;
      if (on.kind === SegmentKind.CONNECTOR) {
        control.hold(on.id, s[i]);
        load[on.next[0]] += room;
        continue;
      }
      load[on.id] += room;
      if (lcFrom[i] >= 0) load[lcFrom[i]] += room;
      const r = resv[i];
      if (r < 0) continue;
      if (r !== next[i]) {
        // The junction behind: keep it until the tail is out.
        if (s[i] > JUNCTION_TAIL) resv[i] = -1;
        else control.hold(r, segments[r].length + s[i]);
        continue;
      }
      const toLine = on.length - s[i] - spec.length / 2;
      const go = this.mayGo(on, segments[r], toLine < 3, 0, tick) && closed[r] === 0 && closed[segments[r].next[0]] === 0;
      if (!go && (v[i] * v[i]) / (2 * spec.brake) < toLine - STOP_GAP / 2) {
        resv[i] = -1;
      } else {
        control.hold(r, s[i] - on.length);
        load[segments[r].next[0]] += room;
      }
    }
  }

  /** Lets the first vehicle of every lane that may go and has room ahead ask for its connector. */
  private requestTurns(tick: number): void {
    const { control, graph, lights, list, start, slot } = this;
    const { segments, roads, closed } = graph;
    const { indices, count } = this.vehicles;
    const { seg, s, v, kind, next, resv, since, lcFrom, blockT } = this.c.vehicle;
    const { load, storage } = control;
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      const on = segments[seg[i]];
      if (on.kind !== SegmentKind.LANE || resv[i] === next[i] || lcFrom[i] >= 0) continue;
      const spec = VEHICLES[kind[i]];
      const speed = v[i];
      const toLine = on.length - s[i] - spec.length / 2;
      if (toLine > MIN_GAP + 2 + speed * spec.headway + (speed * speed) / (2 * Math.sqrt(spec.accel * spec.brake))) continue;
      if (slot[i] > start[on.id]) {
        // First come, first served: whoever is ahead in this lane must already be cleared to go.
        const j = list[slot[i] - 1];
        if (seg[j] !== on.id || resv[j] !== next[j] || lcFrom[j] >= 0) continue;
      }
      if (since[i] < 0) since[i] = tick;
      if (!this.mayGo(on, segments[next[i]], toLine < 3, CROSS_TIME, tick)) continue;
      const exit = segments[next[i]].next[0];
      if (load[exit] + spec.length + QUEUE_GAP > storage[exit] || closed[next[i]] === 1 || closed[exit] === 1) {
        blockT[i] += FIXED_DT;
        continue;
      }
      // Time spent at a red light gives no right of way.
      control.request(i, next[i], Math.max(since[i], tick - lights.sinceGreen(on.junction, roads[on.road].dir, tick)));
    }
  }

  /**
   * Does the light allow a vehicle to go? A left turn waiting at the stop line may still use the yellow phase if at least
   * `margin` seconds of it are left.
   */
  private mayGo(on: Segment, turn: Segment, atLine: boolean, margin: number, tick: number): boolean {
    const { lights, graph } = this;
    const { dir } = graph.roads[on.road];
    const light = lights.light(on.junction, dir, tick);
    if (light !== Light.YELLOW) return light === Light.GREEN;
    return turn.turn === Turn.LEFT && atLine && lights.remaining(on.junction, dir, tick) >= margin;
  }

  // ── Longitudinal control ──────────────────────────────────────────────────────────────────────────────────────────

  private accelerate(i: number, tick: number): void {
    const { graph, list, start } = this;
    const { segments, closed } = graph;
    const { seg, s, v, kind, next, resv, lcFrom, eager, acc } = this.c.vehicle;
    const on = segments[seg[i]];
    const spec = VEHICLES[kind[i]];
    const half = spec.length / 2;
    const speed = v[i];
    const toEnd = on.length - s[i];
    this.speed = speed;
    this.accel = MAX_BRAKE;
    this.limit = this.solid = Infinity;

    this.ahead(i, spec, on.id, this.slot[i]);
    if (on.kind === SegmentKind.LANE) {
      if (lcFrom[i] >= 0) this.leaving(i, spec);
      this.accel = Math.min(this.accel, idmFree(speed, on.speed * eager[i], spec));
      const turn = segments[next[i]];
      const bend = turn.speed * Math.min(eager[i], 1);
      if (speed > bend) {
        const need = (bend * bend - speed * speed) / (2 * Math.max(toEnd, 0.5));
        if (need < -BEND_BRAKE) this.accel = Math.min(this.accel, Math.max(need, -MAX_BRAKE));
      }
      // Whoever left this lane last may still have its tail in it, whichever way it goes.
      this.distance = toEnd;
      if (start[turn.id + 1] > start[turn.id]) this.follow(i, spec, list[start[turn.id + 1] - 1]);
      for (let n = 0; n < turn.siblings.length; n++) {
        const other = turn.siblings[n];
        if (start[other + 1] === start[other]) continue;
        const j = list[start[other + 1] - 1];
        if (s[j] < turn.siblingClearAt[n]) this.follow(i, spec, j);
      }
      if (resv[i] === next[i]) {
        const exit = turn.next[0];
        this.distance = toEnd + turn.length;
        if (start[exit + 1] > start[exit]) this.follow(i, spec, list[start[exit + 1] - 1]);
        // Too late to give the junction back when something has just been put there. From here it is far to the exit.
        if (closed[turn.id] === 1) this.obstacle(spec, turn.id, 0, toEnd - half);
      } else {
        this.distance = toEnd - half;
        this.stop(spec);
      }
    } else {
      this.accel = Math.min(this.accel, idmFree(speed, on.speed * Math.min(eager[i], 1), spec));
      for (let n = 0; n < on.siblings.length; n++) {
        const other = on.siblings[n];
        for (let p = start[other + 1] - 1; p >= start[other]; p--) {
          const j = list[p];
          if (s[j] <= s[i]) continue;
          this.distance = -s[i];
          if (s[j] < on.siblingClearAt[n]) this.follow(i, spec, j);
          break;
        }
      }
      const exit = on.next[0];
      this.distance = toEnd;
      if (start[exit + 1] > start[exit]) this.follow(i, spec, list[start[exit + 1] - 1]);
      if (closed[exit] === 1) this.obstacle(spec, exit, 0, toEnd - half);
      this.distance = toEnd + segments[exit].length - half;
      this.stop(spec);
    }
    acc[i] = this.accel;
    this.cap[i] = this.limit;
    if (this.solid === this.limit && speed - this.limit > MAX_BRAKE * FIXED_DT + CRASH_MARGIN) {
      // It appeared within the braking distance. What the brakes cannot take away the impact does.
      const { transform: t } = this.c;
      this.events.push(EventType.VEHICLE_STATIC, tick, i, -1, t.px[i], t.py[i], t.pz[i], speed - this.limit);
    }
  }

  /** Reacts to the vehicle directly in front in one lane list and to an obstacle on that lane. */
  private ahead(i: number, spec: VehicleSpec, lane: number, slot: number): void {
    const { s } = this.c.vehicle;
    this.distance = -s[i];
    if (slot > this.start[lane]) this.follow(i, spec, this.list[slot - 1]);
    if (this.graph.closed[lane] === 1) this.obstacle(spec, lane, s[i], -s[i] - spec.length / 2);
  }

  /** Reacts to what is in front in the lane being left, unless the way around it is free already. */
  private leaving(i: number, spec: VehicleSpec): void {
    const { s, kind, lcFrom, lcS, lcLen } = this.c.vehicle;
    const lane = lcFrom[i];
    const slot = this.slotFrom[i];
    this.covered = lcS[i];
    this.span = lcLen[i];
    if (slot > this.start[lane]) {
      const j = this.list[slot - 1];
      const other = VEHICLES[kind[j]];
      this.distance = s[j] - s[i] - (spec.length + other.length) / 2;
      if (!this.passes(spec, other)) {
        this.distance = -s[i];
        this.follow(i, spec, j);
      }
    }
    if (this.graph.closed[lane] === 0) return;
    this.distance = this.graph.obstacleAhead(lane, s[i]) - s[i] - spec.length / 2;
    if (!this.passes(spec, null)) this.obstacle(spec, lane, s[i], -s[i] - spec.length / 2);
  }

  /**
   * Does the lane change (`covered`, `span`) lead past something standing `distance` metres in front of the bumper in the
   * lane being left: a vehicle, or an obstacle as wide as the lane? The front corner has to clear it. The rest of the
   * vehicle follows that corner to within 0.21 m, which the clearance covers.
   */
  private passes(spec: VehicleSpec, other: VehicleSpec | null): boolean {
    const { covered, distance, span } = this;
    const u = Math.min((covered + distance) / span, 1);
    // The centre follows the smoothstep, the heading lags behind its tangent like in any bend.
    const slope = (6 * LANE_WIDTH * u * (1 - u)) / span;
    const lag = u < 1 ? (3 * LANE_WIDTH * (1 - 2 * u) * spec.wheelbase) / (span * span) : 0;
    const yaw = Math.atan(slope) - lag;
    const side = LANE_WIDTH * u * u * (3 - 2 * u) + (spec.length * Math.sin(yaw) - spec.width * Math.cos(yaw)) / 2;
    return side >= (other === null ? LANE_WIDTH : other.width) / 2 + PASSING_CLEARANCE;
  }

  /** Reacts to vehicle `j`, whose arc length counts from a point `distance` metres ahead of vehicle `i`. */
  private follow(i: number, spec: VehicleSpec, j: number): void {
    const { s, v, kind } = this.c.vehicle;
    const gap = this.distance + s[j] - (spec.length + VEHICLES[kind[j]].length) / 2;
    this.accel = Math.min(this.accel, idmFollow(v[i], v[j], gap, spec));
    this.limit = Math.min(this.limit, safeSpeed(v[j], gap - HARD_GAP, FIXED_DT));
  }

  /**
   * Reacts to the first obstacle beyond arc length `from` of a segment. `offset` is the distance from the front bumper to
   * the beginning of that segment.
   */
  private obstacle(spec: VehicleSpec, segment: number, from: number, offset: number): void {
    this.distance = this.graph.obstacleAhead(segment, from) + offset;
    this.stop(spec);
    this.solid = Math.min(this.solid, safeSpeed(0, this.distance - STOP_GAP / 2, FIXED_DT));
  }

  /** Reacts to a line `distance` metres ahead of the front bumper that must not be crossed. */
  private stop(spec: VehicleSpec): void {
    this.accel = Math.min(this.accel, idmFollow(this.speed, 0, this.distance + MIN_GAP - STOP_GAP, spec));
    this.limit = Math.min(this.limit, safeSpeed(0, this.distance - STOP_GAP / 2, FIXED_DT));
  }

  // ── Route following and lane changes ──────────────────────────────────────────────────────────────────────────────

  private maneuver(i: number, tick: number): void {
    const { graph } = this;
    const { seg, s, v, kind, next, resv, leg, lcFrom, blockT } = this.c.vehicle;
    const on = graph.segments[seg[i]];
    if (on.kind !== SegmentKind.LANE || lcFrom[i] >= 0 || resv[i] === next[i]) return;
    const route = this.c.route.get(i);
    if (!route) throw new Error(`Vehicle ${i} has no route`);
    const goal = route[route.length - 1];
    if (blockT[i] > BLOCKED_PATIENCE) {
      blockT[i] = 0;
      const detour = this.router.route(on.road, goal, on.id, next[i]) ?? this.router.route(on.road, goal, on.id);
      if (detour) this.setRoute(i, detour);
      else this.newDestination(i, tick);
      return;
    }
    const wanted = route[leg[i] + 1];
    const correct = graph.segments[next[i]].road === wanted;
    if ((tick + i) % (correct ? 30 : 6) !== 0) return;
    const side = on.left >= 0 ? on.left : on.right;
    if (side >= 0 && graph.connectorTo(side, wanted) >= 0 && this.changeLane(i, side, !correct, tick)) return;
    if (correct) return;
    const { length } = VEHICLES[kind[i]];
    if (side >= 0 && s[i] + length / 2 + Math.max(LANE_CHANGE_LENGTHS * length, LANE_CHANGE_TIME * v[i] * 0.5) < on.length - LANE_CHANGE_END) return;
    // Too late to change lanes: accept the turn this lane offers and plan again from there.
    const detour = this.router.route(on.road, goal, on.id);
    if (detour) this.setRoute(i, detour);
    else this.newDestination(i, tick);
  }

  /** Starts a lane change if it is safe and either needed for the route or worth it (MOBIL). */
  private changeLane(i: number, target: number, needed: boolean, tick: number): boolean {
    const { graph, control, list, start, slot } = this;
    const { segments } = graph;
    const a = this.c.vehicle;
    const { seg, s, v, kind } = a;
    if (graph.closed[target] === 1) return false;
    if (!needed && tick - a.lcTick[i] < LANE_CHANGE_COOLDOWN) return false;
    const spec = VEHICLES[kind[i]];
    const half = spec.length / 2;
    const speed = v[i];
    const to = segments[target];
    const distance = Math.max(LANE_CHANGE_LENGTHS * spec.length, LANE_CHANGE_TIME * speed);
    if (s[i] + half + distance > to.length - LANE_CHANGE_END) return false;
    // It must also be able to pull out from behind whatever stands, or brakes to a stop, in its own lane.
    this.covered = 0;
    this.span = distance;
    this.distance = graph.obstacleAhead(seg[i], s[i]) - s[i] - half;
    if (!this.passes(spec, null)) return false;
    if (slot[i] > start[seg[i]]) {
      const j = list[slot[i] - 1];
      const other = VEHICLES[kind[j]];
      this.distance = s[j] - s[i] - half - other.length / 2 + (v[j] * v[j]) / (2 * other.brake);
      if (!this.passes(spec, other)) return false;
    }
    const room = spec.length + QUEUE_GAP;
    if (control.load[target] + room > control.storage[target]) return false;

    // Neighbours in the target lane; a vehicle level with this one has a negative gap to it and fails the test below.
    let p = start[target];
    while (p < start[target + 1] && s[list[p]] > s[i]) p++;
    let mine = idmFree(speed, to.speed * a.eager[i], spec);
    if (p > start[target]) {
      const j = list[p - 1];
      const gap = s[j] - s[i] - half - VEHICLES[kind[j]].length / 2;
      // Room to finish the manoeuvre even if the vehicle in front brakes to a stop: whoever stops halfway blocks two lanes.
      if (gap - MIN_GAP + (v[j] * v[j]) / (2 * VEHICLES[kind[j]].brake) < distance) return false;
      mine = Math.min(mine, idmFollow(speed, v[j], gap, spec));
    }
    if (mine < -LANE_CHANGE_SAFE_BRAKE * 0.7) return false;
    let follower = -1;
    let back = Infinity;
    if (p < start[target + 1]) {
      follower = list[p];
      back = s[i] - s[follower];
    } else {
      for (let n = 0; n < to.prev.length; n++) {
        const c = to.prev[n];
        if (start[c + 1] === start[c]) continue;
        const j = list[start[c]];
        const d = segments[c].length - s[j] + s[i];
        if (d < back) {
          back = d;
          follower = j;
        }
      }
    }
    let theirs = 0;
    let theirsNow = 0;
    if (follower >= 0) {
      const other = VEHICLES[kind[follower]];
      theirs = idmFollow(v[follower], speed, back - half - other.length / 2, other);
      if (theirs < -LANE_CHANGE_SAFE_BRAKE) return false;
      theirsNow = Math.max(a.acc[follower], -MAX_BRAKE);
    }
    if (!needed) {
      let old = 0;
      let oldNow = 0;
      const q = slot[i] + 1;
      if (q < start[seg[i] + 1]) {
        const j = list[q];
        oldNow = a.acc[j];
        old = idmFree(v[j], segments[seg[i]].speed, VEHICLES[kind[j]]);
        if (slot[i] > start[seg[i]]) {
          const f = list[slot[i] - 1];
          old = Math.min(old, idmFollow(v[j], v[f], s[f] - s[j] - (VEHICLES[kind[f]].length + VEHICLES[kind[j]].length) / 2, VEHICLES[kind[j]]));
        }
      }
      if (mobilGain(a.acc[i], mine, theirsNow, theirs, oldNow, old) < LANE_CHANGE_THRESHOLD) return false;
    }

    control.load[target] += room;
    a.lcFrom[i] = seg[i];
    a.lcS[i] = 0;
    a.lcLen[i] = distance;
    a.lcOff[i] = segments[seg[i]].right === target ? LANE_WIDTH : -LANE_WIDTH;
    a.lcTick[i] = tick;
    a.since[i] = -1;
    seg[i] = target;
    this.chooseTurn(i);
    return true;
  }

  private setRoute(i: number, roads: readonly number[]): void {
    this.c.route.set(i, roads);
    this.c.vehicle.leg[i] = 0;
    this.chooseTurn(i);
  }

  /** Picks the connector for the end of the current lane: the one the route needs if this lane has it. */
  private chooseTurn(i: number): void {
    const { graph } = this;
    const { seg, next, leg } = this.c.vehicle;
    const route = this.c.route.get(i) ?? [];
    const on = graph.segments[seg[i]];
    const c = leg[i] + 1 < route.length ? graph.connectorTo(on.id, route[leg[i] + 1]) : -1;
    next[i] = c >= 0 ? c : on.next[0];
  }

  /** Sends a vehicle to a random road it can reach. */
  private newDestination(i: number, tick: number): void {
    const { graph, router } = this;
    const { seg } = this.c.vehicle;
    const from = graph.segments[seg[i]].road;
    const h = hash32(hash32(this.seed, i), tick);
    for (let n = 0; n < 8; n++) {
      const goal = hash32(h, n) % graph.roads.length;
      if (goal === from || !router.isOpen(goal)) continue;
      const route = router.route(from, goal);
      if (route && route.length > 2) {
        this.setRoute(i, route);
        return;
      }
    }
    // Hemmed in: take any open turn and try again from the next road.
    const { next } = graph.segments[seg[i]];
    const open = next.find((c) => graph.closed[c] === 0 && graph.closed[graph.segments[c].next[0]] === 0);
    this.setRoute(i, [from, graph.segments[open ?? next[0]].road]);
  }

  // ── Motion ────────────────────────────────────────────────────────────────────────────────────────────────────────

  private drive(i: number, tick: number): void {
    const { transform: t, vehicle: a } = this.c;
    const { segments } = this.graph;
    let speed = Math.min(a.v[i] + a.acc[i] * FIXED_DT, this.cap[i]);
    if (speed < 0 || (a.acc[i] <= 0 && speed < 0.02)) speed = 0;
    a.acc[i] = (speed - a.v[i]) / FIXED_DT;
    a.v[i] = speed;
    if (speed < 0.1) a.stopT[i] += FIXED_DT;
    else a.stopT[i] = 0;
    if (speed === 0) return;

    POSE.x = t.px[i];
    POSE.z = t.pz[i];
    POSE.yaw = a.yaw[i];
    POSE.steer = a.steer[i];
    POSE.v = speed;
    this.locate(i);
    driveBicycle(POSE, VEHICLES[a.kind[i]], FIXED_DT);
    t.px[i] = POSE.x;
    t.pz[i] = POSE.z;
    a.yaw[i] = POSE.yaw;
    a.steer[i] = POSE.steer;
    this.writeRotation(i);

    // Arc length follows the real position: predict, then project onto the centre line.
    const on = segments[a.seg[i]];
    a.s[i] += speed * FIXED_DT;
    on.sample(a.s[i], POINT);
    a.s[i] += (POSE.x - POINT.x) * POINT.tx + (POSE.z - POINT.z) * POINT.tz;
    if (a.lcFrom[i] >= 0) {
      a.lcS[i] += speed * FIXED_DT;
      if (a.lcS[i] >= a.lcLen[i]) a.lcFrom[i] = -1;
    }
    if (a.s[i] < on.length) return;
    a.s[i] -= on.length;
    a.seg[i] = a.next[i];
    if (on.kind === SegmentKind.LANE) {
      a.next[i] = segments[a.next[i]].next[0];
      return;
    }
    const route = this.c.route.get(i) ?? [];
    a.leg[i]++;
    a.since[i] = -1;
    a.blockT[i] = 0;
    if (a.leg[i] >= route.length - 1) this.newDestination(i, tick);
    else this.chooseTurn(i);
  }

  /** Measures the pose against the path, lane change included. */
  private locate(i: number): void {
    const a = this.c.vehicle;
    this.graph.segments[a.seg[i]].sample(a.s[i], POINT);
    POSE.offset = (POSE.x - POINT.x) * POINT.tz - (POSE.z - POINT.z) * POINT.tx;
    let tangent = Math.atan2(POINT.tx, POINT.tz);
    if (a.lcFrom[i] >= 0) {
      // The reference slides from the old lane to the new one along a smoothstep.
      const u = Math.min(a.lcS[i] / a.lcLen[i], 1);
      POSE.offset -= a.lcOff[i] * (1 - u * u * (3 - 2 * u));
      tangent += Math.atan((-6 * a.lcOff[i] * u * (1 - u)) / a.lcLen[i]);
    }
    POSE.heading = wrapAngle(POSE.yaw - tangent);
  }

  private writeRotation(i: number): void {
    const { transform: t, vehicle: a } = this.c;
    t.qx[i] = t.qz[i] = 0;
    t.qy[i] = Math.sin(a.yaw[i] / 2);
    t.qw[i] = Math.cos(a.yaw[i] / 2);
  }

  /** Watches for overlapping vehicles. The rules above keep them apart; this is the alarm that would prove otherwise. */
  private detectCollisions(tick: number): void {
    const { hash, near, hitTick, events, vehicles } = this;
    const { indices, count } = vehicles;
    const { transform: t, vehicle: a } = this.c;
    hash.begin(count);
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      hash.add(CENTER.set(t.px[i], 0, t.pz[i]), RADII[a.kind[i]]);
    }
    hash.end();
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      near.clear();
      hash.query(CENTER.set(t.px[i], 0, t.pz[i]), RADII[a.kind[i]], near);
      const one = VEHICLES[a.kind[i]];
      for (let n = 0; n < near.length; n++) {
        if (near.data[n] <= k) continue;
        const j = indices[near.data[n]];
        const two = VEHICLES[a.kind[j]];
        if (!rectOverlap(
          t.px[j] - t.px[i], t.pz[j] - t.pz[i],
          Math.sin(a.yaw[i]), Math.cos(a.yaw[i]), one.width / 2, one.length / 2,
          Math.sin(a.yaw[j]), Math.cos(a.yaw[j]), two.width / 2, two.length / 2,
        )) continue;
        if (hitTick[i] < tick - 1 || hitTick[j] < tick - 1) {
          events.push(EventType.VEHICLE_VEHICLE, tick, i, j, t.px[i], t.py[i], t.pz[i], Math.abs(a.v[i] - a.v[j]));
        }
        hitTick[i] = hitTick[j] = tick;
      }
    }
  }
}

/** Bounding radii, rounded up to integers, which can be passed around without being boxed. */
const RADII = VEHICLES.map((s) => Math.ceil(Math.hypot(s.length, s.width, s.height) / 2));
const POINT = new PathPoint();
const POSE = new VehiclePose();
const CENTER = new Vec3();
const HULL = new OBB();
const WALL = new OBB();
const REGION = new AABB();
