import type { BufferGeometry } from 'three';
import { NavState } from '../ai/missionManager';
import { Quat, Vec3 } from '../core/math';
import { clamp } from '../core/math/scalar';
import { DRONE } from '../physics/droneSpec';
import { VEHICLES } from '../physics/vehiclePhysics';
import { SegmentKind, Turn } from '../procedural/roadGraph';
import type { Simulation } from '../simulation';
import type { Stage } from './stage';
import { Order } from './stage';
import { square } from './cityMaps';
import { KERB_HEIGHT } from './cityMeshBuilder';
import { instanced, InstanceList } from './instances';
import type { Materials } from './materials';
import { droneModel, farDroneModel, farVehicleModel, rotorModel, VEHICLE_LAMPS, vehicleModel } from './models';

const VEHICLE_NEAR = 120;
const DRONE_NEAR = 90;
/** Distance up to which the rotors and the ground under the vehicles are drawn. */
const DETAIL = 260;

type Color = readonly [number, number, number];

/** Colour of the status light of a drone by `NavState`; the interface uses the same ones. */
export const NAV_COLORS: Readonly<Record<NavState, Color>> = {
  [NavState.IDLE]: [0.25, 0.32, 0.4],
  [NavState.CLIMB]: [0.15, 0.65, 1],
  [NavState.CRUISE]: [0.05, 0.85, 1],
  [NavState.DESCEND]: [0.45, 0.45, 1],
  [NavState.DELIVER]: [0.1, 1, 0.4],
  [NavState.LAND]: [0.55, 0.75, 1],
  [NavState.HOLD]: [1, 0.7, 0.08],
  [NavState.MANUAL]: [1, 0.25, 0.9],
  [NavState.EMERGENCY]: [1, 0.12, 0.05],
  [NavState.LOST]: [0.5, 0.05, 0.03],
};

/** Paint of cars, about as frequent as on real streets. */
const PAINTS: readonly Color[] = [
  [0.78, 0.78, 0.76], [0.8, 0.8, 0.8], [0.45, 0.46, 0.48], [0.4, 0.41, 0.42], [0.12, 0.125, 0.13], [0.09, 0.095, 0.1], [0.018, 0.018, 0.02],
  [0.02, 0.02, 0.022], [0.03, 0.08, 0.22], [0.05, 0.16, 0.36], [0.34, 0.025, 0.02], [0.42, 0.05, 0.03], [0.05, 0.13, 0.09], [0.36, 0.28, 0.18],
  [0.6, 0.2, 0.03], [0.55, 0.42, 0.05],
];
const VAN_PAINTS: readonly Color[] = [[0.8, 0.8, 0.79], [0.78, 0.78, 0.78], [0.55, 0.42, 0.06], [0.06, 0.17, 0.34], [0.32, 0.33, 0.34], [0.36, 0.05, 0.04]];
const SHUTTLE_PAINTS: readonly Color[] = [[0.03, 0.34, 0.38], [0.78, 0.8, 0.8], [0.62, 0.3, 0.03]];

const MOVER = [['iPos', 4], ['iRot', 4], ['iColor', 4], ['iState', 4]] as const;

/** Vehicles and drones between their last two ticks. Rewritten every frame. */
export class FleetLayer {
  private readonly geometries = new Set<BufferGeometry>();
  private readonly vehicles: readonly InstanceList[];
  private readonly farVehicles;
  private readonly drones;
  private readonly farDrones;
  private readonly rotors;
  private readonly glows;
  private readonly lights;
  private readonly lists: readonly InstanceList[];
  /** Distance rolled by the wheels, per entity index. */
  private rolled = new Float32Array(1024);
  /** Entity whose drone must not be drawn because the camera sits in it, or -1. */
  hidden = -1;

  constructor(private readonly sim: Simulation, private readonly stage: Stage, materials: Materials) {
    const m = materials;
    const own = <T extends BufferGeometry>(g: T): T => {
      this.geometries.add(g);
      return g;
    };
    const { main, mirror } = stage;
    this.vehicles = VEHICLES.map((spec, kind) => {
      const g = own(instanced(vehicleModel(kind, spec)));
      stage.add(main, g, m.vehicle);
      stage.cast(g, m.casters.mover, 1);
      return new InstanceList(MOVER, 64, [g]);
    });
    const farVehicle = own(instanced(farVehicleModel()));
    this.farVehicles = new InstanceList(MOVER, 512, [farVehicle]);
    stage.add(main, farVehicle, m.farVehicle);
    stage.add(mirror, farVehicle, m.farVehicle);
    stage.cast(farVehicle, m.casters.farVehicle);

    const drone = own(instanced(droneModel()));
    this.drones = new InstanceList(MOVER, 64, [drone]);
    stage.add(main, drone, m.drone);
    stage.cast(drone, m.casters.mover, 1);
    const farDrone = own(instanced(farDroneModel()));
    this.farDrones = new InstanceList(MOVER, 64, [farDrone]);
    stage.add(main, farDrone, m.drone);
    stage.cast(farDrone, m.casters.mover, 2);
    const rotor = own(instanced(rotorModel()));
    this.rotors = new InstanceList([['iPos', 4], ['iRot', 4], ['iRotor', 4]], 64, [rotor]);
    stage.add(main, rotor, m.rotor, Order.ROTOR);

    const glow = own(square());
    this.glows = new InstanceList([['iGlow', 4], ['iTint', 4], ['iFace', 4]], 2048, [glow]);
    stage.add(main, glow, m.glow, Order.GLOW);
    stage.add(mirror, glow, m.glow, Order.GLOW);
    const light = own(square());
    this.lights = new InstanceList([['iPlace', 4], ['iSize', 4]], 512, [light]);
    stage.add(main, light, m.groundLight, Order.GROUND_LIGHT);
    this.lists = [...this.vehicles, this.farVehicles, this.drones, this.farDrones, this.rotors, this.glows, this.lights];
  }

  /**
   * @param alpha   blend factor between the last two ticks
   * @param elapsed simulated seconds since the last call
   * @param night   0 by day, 1 at night
   */
  update(alpha: number, elapsed: number, camera: Vec3, night: number): void {
    if (this.rolled.length < this.sim.world.capacity) {
      const old = this.rolled;
      this.rolled = new Float32Array(this.sim.world.capacity);
      this.rolled.set(old);
    }
    const { lists } = this;
    for (const l of lists) l.begin();
    this.writeVehicles(alpha, elapsed, camera, night);
    this.writeDrones(alpha, camera, night);
    for (const l of lists) l.end();
  }

  private writeVehicles(alpha: number, elapsed: number, camera: Vec3, night: number): void {
    const { sim, rolled } = this;
    const { vehicle: a } = sim.c;
    const { indices, count } = sim.traffic.vehicles.refresh();
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      sim.history.sample(i, alpha, P, Q);
      const kind = a.kind[i];
      const spec = VEHICLES[kind];
      const d2 = (P.x - camera.x) ** 2 + (P.y - camera.y) ** 2 + (P.z - camera.z) ** 2;
      rolled[i] = (rolled[i] + a.v[i] * elapsed) % 1000;
      const brake = a.v[i] < 0.15 || a.acc[i] < -0.7 ? 1 : 0;
      const paints = kind < 2 ? PAINTS : kind < 4 ? VAN_PAINTS : SHUTTLE_PAINTS;
      const paint = paints[(a.color[i] >>> 0) % paints.length];
      const near = d2 < VEHICLE_NEAR * VEHICLE_NEAR;
      const list = near ? this.vehicles[kind] : this.farVehicles;
      const o = list.next();
      const { data } = list;
      data[o] = P.x;
      data[o + 1] = P.y - spec.height / 2;
      data[o + 2] = P.z;
      data[o + 3] = 0;
      writeQuat(data, o + 4);
      data[o + 8] = paint[0];
      data[o + 9] = paint[1];
      data[o + 10] = paint[2];
      data[o + 11] = ((a.color[i] >>> 8) & 255) / 256;
      if (near) {
        data[o + 12] = rolled[i];
        data[o + 13] = a.steer[i];
        data[o + 14] = brake;
        data[o + 15] = this.indicator(i);
      } else {
        data[o + 12] = spec.width;
        data[o + 13] = spec.height;
        data[o + 14] = spec.length;
        data[o + 15] = brake;
      }

      const sin = 2 * (Q.w * Q.y + Q.x * Q.z);
      const cos = 1 - 2 * (Q.x * Q.x + Q.y * Q.y);
      if (d2 < DETAIL * DETAIL) {
        const g = this.lights.next();
        const l = this.lights.data;
        l[g] = P.x;
        l[g + 1] = P.z;
        l[g + 2] = sin;
        l[g + 3] = cos;
        l[g + 4] = spec.width / 2;
        l[g + 5] = spec.length / 2;
        l[g + 6] = 1 - Math.sqrt(d2) / DETAIL;
        l[g + 7] = Math.min(1, 2 - (2 * Math.sqrt(d2)) / DETAIL);
      }
      if (night > 0.12) {
        const lamps = VEHICLE_LAMPS[kind];
        const strength = Math.min(1, (night - 0.12) * 4);
        const base = P.y - spec.height / 2;
        const half = spec.length / 2;
        for (let side = -1; side <= 1; side += 2) {
          const x = P.x + side * lamps.x * cos;
          const z = P.z - side * lamps.x * sin;
          this.glow(x + sin * half, base + lamps.head, z + cos * half, 0.5, 1.5 * strength, 1.4 * strength, 1.2 * strength, 0, sin, cos, 2.2);
          const red = strength * (0.45 + 1.1 * brake);
          this.glow(x - sin * half, base + lamps.tail, z - cos * half, 0.36, red, 0.035 * red, 0.02 * red, 0, -sin, -cos, 1.2);
        }
      }
    }
  }

  /** 1: turning left, −1: turning right, 0: neither. */
  private indicator(i: number): number {
    const { vehicle: a } = this.sim.c;
    if (a.lcFrom[i] >= 0) return a.lcOff[i] > 0 ? -1 : 1;
    const { segments } = this.sim.graph;
    const on = segments[a.seg[i]];
    let turn: Turn = on.turn;
    if (on.kind === SegmentKind.LANE) {
      if (a.next[i] < 0 || on.length - a.s[i] > 35) return 0;
      turn = segments[a.next[i]].turn;
    }
    return turn === Turn.LEFT ? 1 : turn === Turn.RIGHT ? -1 : 0;
  }

  private writeDrones(alpha: number, camera: Vec3, night: number): void {
    const { sim } = this;
    const { nav, rotor } = sim.c;
    const { indices, count } = sim.drones.refresh();
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      if (i === this.hidden) continue;
      sim.history.sample(i, alpha, P, Q);
      // A drone that lies on the ground beside a street lies on the pavement, which the physics takes for flat.
      if (P.y < 0.6) P.y += KERB_HEIGHT;
      const d2 = (P.x - camera.x) ** 2 + (P.y - camera.y) ** 2 + (P.z - camera.z) ** 2;
      const color = NAV_COLORS[nav.state[i] as NavState];
      const list = d2 < DRONE_NEAR * DRONE_NEAR ? this.drones : this.farDrones;
      const o = list.next();
      const { data } = list;
      data[o] = P.x;
      data[o + 1] = P.y;
      data[o + 2] = P.z;
      data[o + 3] = 0;
      writeQuat(data, o + 4);
      data[o + 8] = color[0];
      data[o + 9] = color[1];
      data[o + 10] = color[2];
      data[o + 11] = 0;
      data[o + 12] = nav.outbound[i];
      data[o + 13] = (i * 0.37) % 1;
      data[o + 14] = 0;
      data[o + 15] = 0;
      if (d2 < DETAIL * DETAIL) {
        const g = this.rotors.next();
        const r = this.rotors.data;
        r[g] = P.x;
        r[g + 1] = P.y;
        r[g + 2] = P.z;
        r[g + 3] = 0;
        writeQuat(r, g + 4);
        r[g + 8] = clamp(rotor.w0[i] / DRONE.maxSpeed, 0, 1);
        r[g + 9] = clamp(rotor.w1[i] / DRONE.maxSpeed, 0, 1);
        r[g + 10] = clamp(rotor.w2[i] / DRONE.maxSpeed, 0, 1);
        r[g + 11] = clamp(rotor.w3[i] / DRONE.maxSpeed, 0, 1);
      }
      const s = 0.2 + 1.2 * night;
      const flash = 0.35 + 1.3 * night;
      this.glow(P.x, P.y + 0.05, P.z, 0.75, color[0] * s, color[1] * s, color[2] * s, 0, 0, 0, 0);
      if (nav.state[i] !== NavState.IDLE) this.glow(P.x, P.y - 0.15, P.z, 0.9, flash, flash, flash, 1.1, 0, 0, 0);
    }
  }

  private glow(x: number, y: number, z: number, radius: number, r: number, g: number, b: number, period: number, dx: number, dz: number, narrow: number): void {
    const o = this.glows.next();
    const { data } = this.glows;
    data[o] = x;
    data[o + 1] = y;
    data[o + 2] = z;
    data[o + 3] = radius;
    data[o + 4] = r;
    data[o + 5] = g;
    data[o + 6] = b;
    data[o + 7] = period;
    data[o + 8] = dx;
    data[o + 9] = 0;
    data[o + 10] = dz;
    data[o + 11] = narrow;
  }

  dispose(): void {
    this.stage.remove(this.geometries);
    for (const g of this.geometries) g.dispose();
  }
}

const P = new Vec3();
const Q = new Quat();

function writeQuat(data: Float32Array, o: number): void {
  data[o] = Q.x;
  data[o + 1] = Q.y;
  data[o + 2] = Q.z;
  data[o + 3] = Q.w;
}
