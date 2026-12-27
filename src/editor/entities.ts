import { NAV_LABELS, NavState } from '../engine/ai/missionManager';
import { Quat, Vec3 } from '../engine/core/math';
import { RAD2DEG } from '../engine/core/math/scalar';
import { DRONE } from '../engine/physics/droneSpec';
import type { DroneGains } from '../engine/physics/droneController';
import { ControlMode, GAIN_KEYS } from '../engine/physics/droneController';
import { VEHICLES } from '../engine/physics/vehiclePhysics';
import { BuildingStyle, STYLE_LABELS } from '../engine/procedural/building';
import type { Simulation, ZoneSpec } from '../engine/simulation';
import type { Entity } from '../engine/core/ecs/world';
import { indexOf } from '../engine/core/ecs/world';

export type EntityKind = 'drone' | 'vehicle' | 'zone' | 'vertiport' | 'building';
export type Triple = readonly [number, number, number];
export type Quad = readonly [number, number, number, number];

interface Named {
  readonly entity: Entity;
  readonly name: string;
}

export interface DroneView extends Named {
  readonly kind: 'drone';
  readonly position: Triple;
  readonly velocity: Triple;
  /** Roll, pitch, yaw in degrees. */
  readonly attitude: Triple;
  readonly rpm: Quad;
  readonly efficiency: Quad;
  /** 0 to 1. */
  readonly battery: number;
  readonly state: number;
  readonly stateLabel: string;
  readonly gains: Readonly<DroneGains>;
  readonly manual: boolean;
  readonly goal: Triple;
  readonly delivered: number;
  readonly error: number;
  readonly gust: boolean;
}

export interface BoxView extends Named, ZoneSpec {
  readonly kind: 'zone' | 'vertiport' | 'building';
  readonly style: number;
}

export interface VehicleView extends Named {
  readonly kind: 'vehicle';
  readonly position: Triple;
  readonly speed: number;
  readonly acceleration: number;
  readonly heading: number;
  readonly waiting: number;
  readonly model: string;
}

export type EntityView = DroneView | BoxView | VehicleView;

export function kindOf(sim: Simulation, i: number): EntityKind {
  const { c } = sim;
  if (c.nav.present[i] === 1) return 'drone';
  if (c.vehicle.present[i] === 1) return 'vehicle';
  if (c.zone.present[i] === 1) return 'zone';
  return c.building.style[i] === BuildingStyle.VERTIPORT ? 'vertiport' : 'building';
}

export function nameOf(sim: Simulation, i: number): string {
  switch (kindOf(sim, i)) {
    case 'drone': return `Drone ${i}`;
    case 'vehicle': return `${VEHICLES[sim.c.vehicle.kind[i]].name} ${i}`;
    case 'zone': return `No-fly zone ${i}`;
    case 'vertiport':
    case 'building': return `${STYLE_LABELS[sim.c.building.style[i]]} ${i}`;
  }
}

/**
 * Where drone i should be right now: on its path the nearest point of the current leg, otherwise the set-point of the
 * position loop. A drone with its motors off is where it should be.
 */
export function setPoint(sim: Simulation, i: number, out: Vec3): Vec3 {
  const { transform: t, control: k, nav, path } = sim.c;
  if (k.mode[i] === ControlMode.OFF) return out.set(t.px[i], t.py[i], t.pz[i]);
  const p = nav.state[i] === NavState.CRUISE || nav.state[i] === NavState.MANUAL ? path.get(i) : undefined;
  const o = nav.leg[i] * 3;
  if (p === undefined || o + 5 >= p.length) return out.set(k.tx[i], k.ty[i], k.tz[i]);
  const dx = p[o + 3] - p[o];
  const dy = p[o + 4] - p[o + 1];
  const dz = p[o + 5] - p[o + 2];
  const l2 = dx * dx + dy * dy + dz * dz;
  const u = l2 > 0 ? Math.min(1, Math.max(0, ((t.px[i] - p[o]) * dx + (t.py[i] - p[o + 1]) * dy + (t.pz[i] - p[o + 2]) * dz) / l2)) : 1;
  return out.set(p[o] + u * dx, p[o + 1] + u * dy, p[o + 2] + u * dz);
}

/** Everything the inspector shows about an entity, as plain numbers. */
export function inspect(sim: Simulation, entity: Entity): EntityView | null {
  if (!sim.world.isAlive(entity)) return null;
  const i = indexOf(entity);
  const { transform: t, body: b, rotor: r, control: k, nav, air, vehicle: v } = sim.c;
  const name = nameOf(sim, i);
  const kind = kindOf(sim, i);
  const position: Triple = [t.px[i], t.py[i], t.pz[i]];
  if (kind === 'drone') {
    const rpm = (w: number): number => (w * 60) / (2 * Math.PI);
    return {
      kind, entity, name, position,
      velocity: [b.vx[i], b.vy[i], b.vz[i]],
      attitude: attitude(Q.set(t.qx[i], t.qy[i], t.qz[i], t.qw[i])),
      rpm: [rpm(r.w0[i]), rpm(r.w1[i]), rpm(r.w2[i]), rpm(r.w3[i])],
      efficiency: [r.e0[i], r.e1[i], r.e2[i], r.e3[i]],
      battery: r.energy[i] / DRONE.battery,
      state: nav.state[i],
      stateLabel: NAV_LABELS[nav.state[i]],
      gains: Object.fromEntries(GAIN_KEYS.map((g) => [g, k[g][i]])) as unknown as DroneGains,
      manual: nav.manual[i] === 1,
      goal: [nav.gx[i], nav.gy[i], nav.gz[i]],
      delivered: nav.delivered[i],
      error: setPoint(sim, i, P).distanceTo(V.set(t.px[i], t.py[i], t.pz[i])),
      gust: air.gustD[i] > 0,
    };
  }
  if (kind === 'vehicle') {
    return {
      kind, entity, name, position, speed: v.v[i], acceleration: v.acc[i], heading: v.yaw[i] * RAD2DEG,
      waiting: v.stopT[i], model: VEHICLES[v.kind[i]].name,
    };
  }
  const s = kind === 'zone' ? sim.c.zone : sim.c.building;
  return { kind, entity, name, x: s.x[i], y: s.y[i], z: s.z[i], yaw: s.yaw[i], w: s.w[i], h: s.h[i], d: s.d[i], style: kind === 'zone' ? -1 : sim.c.building.style[i] };
}

/**
 * Roll (right side down), pitch (nose up) and yaw (to the left) in degrees, for showing only: nothing in the engine
 * works with these angles, which have no unique value when the nose points straight up.
 */
export function attitude(q: Readonly<Quat>): Triple {
  const fx = 2 * (q.x * q.z + q.w * q.y);
  const fy = 2 * (q.y * q.z - q.w * q.x);
  const fz = 1 - 2 * (q.x * q.x + q.y * q.y);
  // Heights of the left and the upper body axis.
  const ly = 2 * (q.x * q.y + q.w * q.z);
  const uy = 1 - 2 * (q.x * q.x + q.z * q.z);
  return [Math.atan2(ly, uy) * RAD2DEG, Math.asin(Math.min(1, Math.max(-1, fy))) * RAD2DEG, Math.atan2(fx, fz) * RAD2DEG];
}

const Q = new Quat();
const P = new Vec3();
const V = new Vec3();
