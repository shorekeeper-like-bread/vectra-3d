import { describe, expect, it } from 'vitest';
import { rectOverlap } from '../../src/engine/physics/collision';
import { MAX_BRAKE, VEHICLES } from '../../src/engine/physics/vehiclePhysics';
import type { Junction, RoadGraph } from '../../src/engine/procedural/roadGraph';
import { JUNCTION_TAIL, LANE_WIDTH, SegmentKind } from '../../src/engine/procedural/roadGraph';
import { CYCLE_TICKS, Light } from '../../src/engine/procedural/trafficLightSystem';
import { streetGrid, TrafficRig } from '../helpers/traffic';

// Single situations with one or two vehicles. Directions: 0 = +Z, 1 = +X, 2 = −Z, 3 = −X; left turn = +1, right turn = +3.
const SEDAN = 0;
const TRUCK = 3;
const HALF = VEHICLES[SEDAN].length / 2;
/** IDM closes the last centimetres of a gap ever more slowly instead of stopping dead, m/s. */
const CREEP = 0.1;

/** Moves the clock to the tick at which `axis` of junction `j` changes to `light`. */
function waitFor(rig: TrafficRig, j: Junction, axis: number, light: Light): void {
  const { lights } = rig.traffic;
  do rig.tick++;
  while (lights.light(j.id, axis, rig.tick) !== light || lights.light(j.id, axis, rig.tick - 1) === light);
}

const inside = (rig: TrafficRig, i: number): boolean => rig.graph.segments[rig.c.vehicle.seg[i]].kind === SegmentKind.CONNECTOR;

function closeRoad(graph: RoadGraph, road: number, at = 20): void {
  for (const lane of graph.roads[road].lanes) graph.setObstacles(lane, [at]);
}

describe('Right of way', () => {
  it('lets oncoming traffic go first on green, however long a left turn has been waiting at the red light', () => {
    const rig = new TrafficRig(streetGrid(3, 3));
    const j = rig.graph.junctions[4];
    waitFor(rig, j, 0, Light.RED);
    const mine = rig.graph.roads[j.in[0]];
    const facing = rig.graph.roads[j.in[2]];
    const left = rig.place(SEDAN, mine.lanes[0], rig.atLine(SEDAN, mine.lanes[0]), 0, [mine.id, j.out[1]]);
    for (let k = 0; k < 600; k++) rig.step();
    const straight = rig.place(SEDAN, facing.lanes[0], rig.atLine(SEDAN, facing.lanes[0]), 0, [facing.id, j.out[2]]);
    const order: number[] = [];
    for (let k = 0; k < 1200; k++) {
      rig.step();
      for (const i of [left, straight]) if (inside(rig, i) && !order.includes(i)) order.push(i);
      expect(rig.overlaps()).toEqual([]);
    }
    expect(order).toEqual([straight, left]);
  });

  it('keeps a junction closed for crossing traffic until the tail of the last vehicle is out', () => {
    const rig = new TrafficRig(streetGrid(3, 3, 80, () => true));
    const { graph } = rig;
    const { vehicle: v } = rig.c;
    const j = graph.junctions[4];
    waitFor(rig, j, 0, Light.GREEN);
    // One goes straight on in the inner lane and has to stop right behind the junction ...
    const a = graph.roads[j.in[0]];
    const first = rig.place(SEDAN, a.lanes[0], rig.atLine(SEDAN, a.lanes[0]), 0, [a.id, j.out[0]]);
    const exit = graph.roads[j.out[0]].lanes[0];
    while (!inside(rig, first)) rig.step();
    graph.setObstacles(exit, [HALF + 2.2]);
    // ... while another one wants to turn right into the lane beside it.
    const b = graph.roads[j.in[1]];
    const second = rig.place(SEDAN, b.lanes[1], rig.atLine(SEDAN, b.lanes[1]), 0, [b.id, j.out[0]]);
    for (let k = 0; k < CYCLE_TICKS; k++) {
      rig.step();
      expect(inside(rig, second)).toBe(false);
    }
    expect(v.seg[first]).toBe(exit);
    expect(v.s[first]).toBeGreaterThan(0.6);
    expect(v.s[first]).toBeLessThan(JUNCTION_TAIL);
    graph.setObstacles(exit, []);
    let entered = false;
    for (let k = 0; k < CYCLE_TICKS; k++) {
      rig.step();
      entered ||= inside(rig, second);
    }
    expect(entered).toBe(true);
  });
});

describe('Following and stopping', () => {
  it('waits behind a vehicle that got stuck while turning off, whichever way it goes itself', () => {
    let waitedInside = 0;
    let waitedOutside = 0;
    for (let at = 5; at <= 13; at++) {
      const rig = new TrafficRig(streetGrid(3, 3));
      const { graph } = rig;
      const j = graph.junctions[4];
      waitFor(rig, j, 0, Light.GREEN);
      const road = graph.roads[j.in[0]];
      const lane = road.lanes[0];
      const line = rig.atLine(SEDAN, lane);
      const leader = rig.place(SEDAN, lane, line, 0, [road.id, j.out[3]]);
      const follower = rig.place(SEDAN, lane, line - 2 * HALF - 2.5, 0, [road.id, j.out[0]]);
      while (!inside(rig, leader)) rig.step();
      const bend = rig.c.vehicle.seg[leader];
      graph.setObstacles(bend, [at]);
      for (let k = 0; k < 480; k++) {
        rig.step();
        expect(rig.overlaps()).toEqual([]);
      }
      expect(rig.c.vehicle.v[leader]).toBeLessThan(CREEP);
      if (rig.c.vehicle.v[follower] < CREEP) {
        if (inside(rig, follower)) waitedInside++;
        else waitedOutside++;
      }
      graph.setObstacles(bend, []);
      const gone = new Set<number>();
      for (let k = 0; k < CYCLE_TICKS + 600; k++) {
        rig.step();
        expect(rig.overlaps()).toEqual([]);
        for (const i of [leader, follower]) if (graph.segments[rig.c.vehicle.seg[i]].junction !== j.id) gone.add(i);
      }
      expect(gone.size).toBe(2);
    }
    expect(waitedInside).toBeGreaterThan(0);
    expect(waitedOutside).toBeGreaterThan(0);
  });

  it('never drives through an obstacle that appears right in front of it, and goes on when it is gone', () => {
    for (const distance of [0.6, 1.5, 3, 5, 8, 15]) {
      const rig = new TrafficRig(streetGrid(3, 3, 90));
      const { graph } = rig;
      const { vehicle: v } = rig.c;
      const road = graph.roads[graph.junctions[4].in[0]];
      const lane = road.lanes[0];
      const i = rig.place(SEDAN, lane, 8, 11, [road.id, graph.junctions[4].out[0]]);
      for (let k = 0; k < 30; k++) rig.step();
      expect(v.v[i]).toBeGreaterThan(8);
      const at = v.s[i] + HALF + distance;
      graph.setObstacles(lane, [at]);
      for (let k = 0; k < 300; k++) {
        rig.step();
        expect(v.s[i] + HALF).toBeLessThan(at);
      }
      expect(v.v[i]).toBeLessThan(CREEP);
      graph.setObstacles(lane, []);
      for (let k = 0; k < 240; k++) rig.step();
      expect(v.s[i] + HALF).toBeGreaterThan(at);
    }
  });

  it('stops for an obstacle at the beginning of the lane behind the junction, within the limits of its brakes', () => {
    for (const at of [0.5, 3, 8]) {
      const rig = new TrafficRig(streetGrid(3, 3, 90));
      const { graph } = rig;
      const { vehicle: v } = rig.c;
      const j = graph.junctions[4];
      waitFor(rig, j, 0, Light.GREEN);
      const road = graph.roads[j.in[0]];
      const i = rig.place(SEDAN, road.lanes[0], 20, 11, [road.id, j.out[0]]);
      while (!inside(rig, i)) rig.step();
      expect(v.v[i]).toBeGreaterThan(8);
      const across = graph.segments[v.seg[i]];
      const exit = across.next[0];
      graph.setObstacles(exit, [at]);
      for (let k = 0; k < 400; k++) {
        rig.step();
        const front = v.s[i] + HALF - (v.seg[i] === exit ? 0 : across.length);
        expect(front).toBeLessThan(at);
        expect(v.acc[i]).toBeGreaterThanOrEqual(-MAX_BRAKE - 1e-9);
      }
      expect(v.v[i]).toBeLessThan(CREEP);
    }
  });

  it('heeds an obstacle on the lane it is leaving as long as its tail is still there', () => {
    const rig = new TrafficRig(streetGrid(3, 3, 140, () => true));
    const { graph } = rig;
    const { vehicle: v } = rig.c;
    const j = graph.junctions[4];
    const road = graph.roads[j.in[0]];
    // Only the inner lane turns left, so this vehicle has to change lanes.
    const i = rig.place(SEDAN, road.lanes[1], 10, 8, [road.id, j.out[1]]);
    while (v.lcFrom[i] < 0) rig.step();
    for (let k = 0; k < 30; k++) rig.step();
    const at = v.s[i] + HALF + 6;
    graph.setObstacles(road.lanes[1], [at]);
    let checked = 0;
    for (let k = 0; k < 300; k++) {
      rig.step();
      if (v.lcFrom[i] < 0) break;
      expect(v.s[i] + HALF).toBeLessThan(at);
      checked++;
    }
    expect(checked).toBeGreaterThan(30);
  });

  it('never brakes harder than its brakes allow when the light changes just as it starts to move', () => {
    const rig = new TrafficRig(streetGrid(3, 3));
    const { graph } = rig;
    const { vehicle: v } = rig.c;
    const j = graph.junctions[4];
    const road = graph.roads[j.in[0]];
    waitFor(rig, j, 0, Light.YELLOW);
    const yellow = rig.tick;
    let gone = 0;
    let stayed = 0;
    for (let lead = 1; lead <= 150; lead++) {
      rig.tick = yellow - lead;
      const i = rig.place(SEDAN, road.lanes[0], rig.atLine(SEDAN, road.lanes[0]), 0, [road.id, j.out[0]]);
      let hardest = 0;
      for (let k = 0; k < lead + 170; k++) {
        rig.step();
        hardest = Math.min(hardest, v.acc[i]);
      }
      expect(hardest).toBeGreaterThanOrEqual(-MAX_BRAKE - 1e-9);
      if (v.seg[i] === road.lanes[0]) stayed++;
      else gone++;
      rig.world.destroy(rig.world.entityAt(i));
    }
    expect(gone).toBeGreaterThan(0);
    expect(stayed).toBeGreaterThan(0);
  });
});

describe('Changing lanes', () => {
  it('leaves the room alone that vehicles coming out of the junction have been promised', () => {
    // A queue at a red light leaves room for two more vehicles, and two are about to enter from the junction behind it.
    const scene = (phase: number) => {
      const rig = new TrafficRig(streetGrid(3, 4, 100, () => true));
      const { graph } = rig;
      const { lights } = rig.traffic;
      const near = graph.junctions[4];
      const exit = graph.roads[near.out[0]];
      const far = graph.junctions[exit.to];
      do rig.tick++;
      while (
        rig.tick % 6 !== phase || lights.light(near.id, 0, rig.tick) !== Light.GREEN || lights.remaining(near.id, 0, rig.tick) < 5 ||
        lights.light(far.id, 0, rig.tick) !== Light.RED || lights.remaining(far.id, 0, rig.tick) < 5
      );
      const pitch = 2 * HALF + 2.2;
      const line = rig.atLine(SEDAN, exit.lanes[0]);
      for (let at = line; at - HALF > 23.5; at -= pitch) rig.place(SEDAN, exit.lanes[0], at, 0, [exit.id, far.out[0]]);
      const from = graph.roads[near.in[0]];
      const front = rig.atLine(SEDAN, from.lanes[0]);
      rig.place(SEDAN, from.lanes[0], front, 0, [from.id, exit.id, far.out[0]]);
      return { rig, exit, far, second: rig.place(SEDAN, from.lanes[0], front - pitch, 0, [from.id, exit.id, far.out[0]]) };
    };
    let waited = 0;
    let changed = 0;
    for (let phase = 0; phase < 6; phase++) {
      const { rig: dry, second } = scene(phase);
      let granted = 0;
      for (; dry.c.vehicle.resv[second] < 0; granted++) dry.step();
      // Now with a vehicle in the outer lane that has to change into the inner one to turn left. It looks for a gap every
      // six ticks: before, in the very same tick as, or after the second vehicle gets its turn.
      const { rig, exit, far } = scene(phase);
      for (let k = 0; k < granted - 3; k++) rig.step();
      const { vehicle: v } = rig.c;
      const beside = rig.place(SEDAN, exit.lanes[1], JUNCTION_TAIL, 0, [exit.id, far.out[1]]);
      for (let k = 0; k < 60; k++) {
        rig.step();
        expect(rig.overbooked()).toBe(0);
      }
      if (v.seg[beside] === exit.lanes[0]) changed++;
      else waited++;
      // Whoever waited may end up too close to the junction for a lane change and then takes another way.
      for (let k = 0; k < 2 * CYCLE_TICKS && rig.graph.segments[v.seg[beside]].road === exit.id; k++) rig.step();
      expect(rig.graph.segments[v.seg[beside]].road).not.toBe(exit.id);
    }
    expect(waited).toBeGreaterThan(0);
    expect(changed).toBeGreaterThan(0);
  });

  it('pulls out from behind whatever stands in its lane only if it can get past, and never touches it', () => {
    for (const kind of [SEDAN, TRUCK]) {
      for (const behindVehicle of [false, true]) {
        const half = VEHICLES[kind].length / 2;
        let tooClose = 0;
        for (let distance = 2.1; distance <= 20; distance++) {
          const rig = new TrafficRig(streetGrid(3, 3, 140, () => true));
          const { graph } = rig;
          const { transform: t, vehicle: v } = rig.c;
          const j = graph.junctions[4];
          const road = graph.roads[j.in[0]];
          // Only the inner lane turns left. Travel is along +Z.
          const lane = graph.segments[road.lanes[1]];
          const i = rig.place(kind, lane.id, 30, 0, [road.id, j.out[1]]);
          let end = 30 + half + distance;
          if (behindVehicle) {
            const { length } = VEHICLES[TRUCK];
            rig.place(TRUCK, lane.id, end + length / 2, 0, [road.id, j.out[0]]);
            end += length + 0.55;
          }
          graph.setObstacles(lane.id, [end]);
          const x = t.px[i];
          const z = t.pz[i] - 30 + end;
          for (let k = 0; k < 900; k++) {
            rig.step();
            expect(rig.overlaps()).toEqual([]);
            expect(rectOverlap(
              x - t.px[i], z + 20 - t.pz[i], Math.sin(v.yaw[i]), Math.cos(v.yaw[i]), VEHICLES[kind].width / 2, half,
              0, 1, LANE_WIDTH / 2, 20,
            )).toBe(false);
            if (k > 60 && v.lcFrom[i] >= 0) expect(v.v[i]).toBeGreaterThan(CREEP);
          }
          // Whoever is too close to steer around it waits until the way is free.
          if (v.seg[i] === lane.id) tooClose = distance;
        }
        const [least, most] = kind === SEDAN ? [5, 8] : [8, 12];
        expect(tooClose).toBeGreaterThanOrEqual(least);
        expect(tooClose).toBeLessThanOrEqual(most);
      }
    }
  });

  it('does not run into the vehicle it is about to overtake when that one has to stop dead', () => {
    let halfway = 0;
    for (const gap of [3, 5, 7, 10, 14]) {
      for (let delay = 0; delay <= 40; delay += 8) {
        const rig = new TrafficRig(streetGrid(3, 3, 200, () => true));
        const { graph } = rig;
        const { vehicle: v } = rig.c;
        const j = graph.junctions[4];
        const road = graph.roads[j.in[0]];
        const nose = VEHICLES[TRUCK].length / 2;
        const leader = rig.place(TRUCK, road.lanes[1], 40, 10, [road.id, j.out[0]]);
        // Or it would politely make way for the faster vehicle behind it.
        v.lcTick[leader] = rig.tick;
        const i = rig.place(SEDAN, road.lanes[1], 40 - nose - gap - HALF, 10, [road.id, j.out[1]]);
        while (v.lcFrom[i] < 0) rig.step();
        for (let k = 0; k < delay; k++) rig.step();
        graph.setObstacles(road.lanes[1], [v.s[leader] + nose + 0.6]);
        for (let k = 0; k < 400; k++) {
          rig.step();
          expect(rig.overlaps()).toEqual([]);
        }
        expect(v.v[leader]).toBeLessThan(CREEP);
        if (v.lcFrom[i] >= 0) halfway++;
      }
    }
    // Whoever is not far enough yet has to stop in the middle of the manoeuvre.
    expect(halfway).toBeGreaterThan(0);
    expect(halfway).toBeLessThan(30);
  });
});

describe('Closed roads', () => {
  it('sends a vehicle somewhere else when its destination is closed', () => {
    const rig = new TrafficRig(streetGrid(3, 3));
    const { graph } = rig;
    const { vehicle: v, route } = rig.c;
    const lane = graph.roads[graph.junctions[4].in[0]].lanes[0];
    const i = rig.place(SEDAN, lane, 20, 5, [graph.segments[lane].road, graph.junctions[4].out[0], graph.junctions[7].out[1]]);
    closeRoad(graph, graph.junctions[7].out[1]);
    let junctions = 0;
    let was = v.seg[i];
    for (let k = 0; k < 6000; k++) {
      rig.step();
      if (v.seg[i] !== was && inside(rig, i)) junctions++;
      was = v.seg[i];
    }
    expect(junctions).toBeGreaterThan(5);
    expect(route.get(i)?.includes(graph.junctions[7].out[1])).toBe(false);
  });

  it('takes the only open turn when there is nowhere to go', () => {
    const rig = new TrafficRig(streetGrid(3, 3));
    const { graph } = rig;
    const j = graph.junctions[4];
    const lane = graph.roads[j.in[0]].lanes[0];
    for (const turn of graph.segments[lane].next) {
      const way = graph.segments[turn].road;
      for (const r of graph.roads) closeRoad(graph, r.id);
      for (const l of [lane, ...graph.roads[way].lanes]) graph.setObstacles(l, []);
      const e = rig.traffic.spawn(SEDAN, lane, 20, 5, rig.tick);
      const i = rig.traffic.vehicles.refresh().indices[0];
      for (let k = 0; k < CYCLE_TICKS + 900; k++) rig.step();
      expect(graph.segments[rig.c.vehicle.seg[i]].road).toBe(way);
      rig.world.destroy(e);
    }
  });
});
