import type { BufferGeometry, Mesh, WebGLRenderer } from 'three';
import { BoxGeometry, InstancedBufferAttribute } from 'three';
import { hash32, Rng } from '../core/math/rng';
import type { Vec3 } from '../core/math/vec3';
import { SOLID } from '../physics/staticWorld';
import { BoxRole } from '../procedural/building';
import { LANE_WIDTH } from '../procedural/roadGraph';
import { CYCLE_TICKS, HALF_CYCLE } from '../procedural/trafficLightSystem';
import type { Simulation } from '../simulation';
import { BuildingBoxes, buildGround, buildWater, CORNER_RADIUS, KERB_HEIGHT, parkPaths } from './cityMeshBuilder';
import type { CityMaps } from './cityMaps';
import { square } from './cityMaps';
import { instanced, InstanceList } from './instances';
import type { Materials } from './materials';
import { LAMP_HEIGHT, LAMP_REACH, lampModel, signalModel, treeModel } from './models';
import type { Stage } from './stage';
import { Order } from './stage';

const TREE_NEAR = 140;
const LAMP_NEAR = 110;
/** The tiers are sorted again after the camera has moved this far. */
const RESORT = 5;
const RAIN_DROPS = 5000;

/** Everything of a city that does not move. Made anew for every city, updated in place by edits. */
export class CityLayers {
  private readonly boxes = new BuildingBoxes();
  private readonly geometries = new Set<BufferGeometry>();
  private readonly trees;
  private readonly lamps;
  private readonly glows;
  private readonly zones;
  private readonly glowMesh: Mesh;
  private readonly rainMesh: Mesh;
  private readonly sortedAt = { x: Infinity, y: 0, z: 0 };
  private version = -1;

  constructor(private readonly sim: Simulation, private readonly stage: Stage, materials: Materials, private readonly maps: CityMaps, renderer: WebGLRenderer) {
    const { city, graph } = sim;
    const m = materials;
    const own = <T extends BufferGeometry>(g: T): T => {
      this.geometries.add(g);
      return g;
    };
    const { main, mirror } = stage;
    m.park.value.set(...parkPaths(city));

    own(this.boxes.geometry);
    stage.add(main, this.boxes.geometry, m.building, 1);
    stage.add(mirror, this.boxes.geometry, m.building, 1);
    stage.cast(this.boxes.geometry, m.casters.building);
    stage.add(main, own(buildGround(city, graph)), m.ground, 5);
    stage.add(main, own(buildWater(city)), m.water, 6);

    this.trees = new InstanceTiers(city.trees, 4, own(instanced(treeModel(true))), own(instanced(treeModel(false))));
    stage.add(main, this.trees.near, m.tree, 3);
    stage.add(main, this.trees.far, m.tree, 3);
    stage.add(mirror, this.trees.far, m.tree, 3);
    stage.cast(this.trees.near, m.casters.tree, 2);
    stage.cast(this.trees.far, m.casters.tree);

    const lampCount = city.lamps.length / 3;
    const lampPlaces = new Float32Array(lampCount * 4);
    for (let i = 0; i < lampCount; i++) lampPlaces.set([city.lamps[i * 3], city.lamps[i * 3 + 1], city.lamps[i * 3 + 2], 0], i * 4);
    this.lamps = new InstanceTiers(lampPlaces, 4, own(instanced(lampModel(true))), own(instanced(lampModel(false))));
    stage.add(main, this.lamps.near, m.fixture, 2);
    stage.add(main, this.lamps.far, m.fixture, 2);
    stage.cast(this.lamps.near, m.casters.fixture, 1);

    const signals = this.placeSignals();
    const signal = own(instanced(signalModel()));
    signal.setAttribute('iPlace', signals);
    signal.instanceCount = signals.count;
    stage.add(main, signal, m.signal, 2);
    stage.cast(signal, m.casters.fixture, 1);
    const signalGlow = own(square());
    signalGlow.setAttribute('iPlace', signals);
    signalGlow.instanceCount = signals.count;
    stage.add(main, signalGlow, m.signalGlow, Order.GLOW);

    const glow = own(square());
    this.glows = new InstanceList([['iGlow', 4], ['iTint', 4], ['iFace', 4]], lampCount + 256, [glow]);
    this.glowMesh = stage.add(main, glow, m.glow, Order.GLOW);
    stage.add(mirror, glow, m.glow, Order.GLOW);

    const box = new BoxGeometry(2, 2, 2);
    const zone = own(instanced(box));
    this.zones = new InstanceList([['iCenter', 4], ['iHalf', 4]], 32, [zone]);
    stage.add(main, zone, m.zone, Order.ZONE);

    const rain = own(square());
    const rng = new Rng(hash32(7, 0x4a1));
    rain.setAttribute('iDrop', new InstancedBufferAttribute(Float32Array.from({ length: RAIN_DROPS * 4 }, () => rng.next()), 4));
    rain.instanceCount = RAIN_DROPS;
    this.rainMesh = stage.add(main, rain, m.rain, Order.RAIN);

    maps.drawLamps(renderer, city);
  }

  /** One signal per approach, at the right kerb in front of the crosswalk. */
  private placeSignals(): InstancedBufferAttribute {
    const { graph, traffic } = this.sim;
    const out: number[] = [];
    for (const j of graph.junctions) {
      if (!j.signalled) continue;
      for (let d = 0; d < 4; d++) {
        if (j.in[d] < 0) continue;
        const along = d % 2 === 0;
        const own = (along ? j.lanesZ : j.lanesX) * LANE_WIDTH + 0.75;
        const back = (along ? j.lanesX : j.lanesZ) * LANE_WIDTH + CORNER_RADIUS + 0.4;
        const [fx, fz] = [[0, 1], [1, 0], [0, -1], [-1, 0]][d];
        // Right of travel is (−fz, fx).
        out.push(j.x - fx * back - fz * own, j.z - fz * back + fx * own, (d * Math.PI) / 2, signalShift(traffic.lights.offset[j.id], d));
      }
    }
    return new InstancedBufferAttribute(new Float32Array(out), 4);
  }

  /** @param night 0 by day, 1 at night  @param rain is it raining? */
  update(renderer: WebGLRenderer, camera: Vec3, night: number, rain: boolean): void {
    const { sortedAt: at, sim } = this;
    if (this.version !== sim.statics.version) {
      this.version = sim.statics.version;
      this.boxes.update(sim.statics, sim.c);
      this.maps.drawBuildings(renderer, this.boxes.geometry);
      this.placeGlows();
      this.placeZones();
    }
    if (Math.hypot(camera.x - at.x, camera.y - at.y, camera.z - at.z) > RESORT) {
      at.x = camera.x;
      at.y = camera.y;
      at.z = camera.z;
      this.trees.sort(camera, TREE_NEAR);
      this.lamps.sort(camera, LAMP_NEAR);
    }
    this.glowMesh.visible = night > 0.01;
    this.rainMesh.visible = rain;
  }

  private placeGlows(): void {
    const { city, statics } = this.sim;
    const { glows } = this;
    const add = (x: number, y: number, z: number, radius: number, color: readonly [number, number, number], period: number): void => {
      const o = glows.next();
      glows.data.set([x, y, z, radius, ...color, period, 0, 0, 0, 0], o);
    };
    glows.begin();
    for (let i = 0; i < city.lamps.length; i += 3) {
      const a = city.lamps[i + 2];
      add(city.lamps[i] + Math.sin(a) * LAMP_REACH, LAMP_HEIGHT + KERB_HEIGHT - 0.15, city.lamps[i + 1] + Math.cos(a) * LAMP_REACH, 0.95, [0.95, 0.62, 0.33], 0);
    }
    for (let i = 0; i < statics.highWater; i++) {
      if (statics.alive[i] === 0 || (statics.flags[i] & SOLID) === 0 || statics.tag[i] !== BoxRole.ANTENNA) continue;
      add(statics.cx[i], statics.cy[i] + statics.hy[i], statics.cz[i], 2.4, [2.4, 0.12, 0.06], 1.6);
    }
    glows.end();
  }

  private placeZones(): void {
    const { zones, sim } = this;
    const { zone } = sim.c;
    zones.begin();
    sim.zones.refresh();
    for (let k = 0; k < sim.zones.count; k++) {
      const i = sim.zones.indices[k];
      const o = zones.next();
      zones.data.set([zone.x[i], zone.y[i] + zone.h[i] / 2, zone.z[i], zone.yaw[i], zone.w[i] / 2, zone.h[i] / 2, zone.d[i] / 2, 0], o);
    }
    zones.end();
  }

  dispose(): void {
    this.stage.remove(this.geometries);
    for (const g of this.geometries) g.dispose();
  }
}

/** Instances that never move, split into those near the camera and the rest. */
class InstanceTiers {
  private readonly lists: readonly [InstanceList, InstanceList];

  constructor(private readonly places: Float32Array, private readonly stride: number, readonly near: ReturnType<typeof instanced>, readonly far: ReturnType<typeof instanced>) {
    const n = Math.max(1, places.length / stride);
    this.lists = [new InstanceList([['iPlace', stride]], n, [near]), new InstanceList([['iPlace', stride]], n, [far])];
  }

  sort(camera: Vec3, radius: number): void {
    const { places, stride, lists: [near, far] } = this;
    near.begin();
    far.begin();
    const flat = Math.max(0, radius * radius - camera.y * camera.y);
    for (let i = 0; i < places.length; i += stride) {
      const dx = places[i] - camera.x;
      const dz = places[i + 1] - camera.z;
      const list = dx * dx + dz * dz < flat ? near : far;
      const o = list.next();
      for (let k = 0; k < stride; k++) list.data[o + k] = places[i + k];
    }
    near.end();
    far.end();
  }
}

/** Ticks that the shader adds to the clock to find the phase of the light for direction `d`. */
export function signalShift(offset: number, d: number): number {
  return CYCLE_TICKS - offset + (d % 2) * HALF_CYCLE;
}
