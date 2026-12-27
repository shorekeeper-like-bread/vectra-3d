import type { MapCodec, MapStore, Schema, SoAStore } from './core/ecs/store';
import { decodeNumber, encodeNumber } from './core/ecs/store';
import type { World } from './core/ecs/world';

const TRANSFORM = {
  px: 'f64', py: 'f64', pz: 'f64',
  qx: 'f64', qy: 'f64', qz: 'f64', qw: 'f64',
} as const satisfies Schema;

/** Simulated rigid body. Angular velocity is in the body frame, inertia is principal. */
const BODY = {
  vx: 'f64', vy: 'f64', vz: 'f64',
  wx: 'f64', wy: 'f64', wz: 'f64',
  mass: 'f64',
  /** Contact state of the last tick, see `Contact`. */
  contact: 'u8',
  asleep: 'u8',
  /** Seconds spent motionless in contact. */
  restT: 'f64',
  /** Fastest approach speed among the contacts of the last tick. */
  impact: 'f64',
} as const satisfies Schema;

/** Per rotor: speed and command in rad/s, efficiency 0..1 (1 = healthy). */
const ROTOR = {
  w0: 'f64', w1: 'f64', w2: 'f64', w3: 'f64',
  c0: 'f64', c1: 'f64', c2: 'f64', c3: 'f64',
  e0: 'f64', e1: 'f64', e2: 'f64', e3: 'f64',
  /** Remaining battery energy in joules. */
  energy: 'f64',
} as const satisfies Schema;

const CONTROL = {
  /** See `ControlMode`. */
  mode: 'u8',
  /** Bits of `Saturation`. */
  saturated: 'u8',
  /** Position set-point, velocity reference, heading target and slewed heading reference. */
  tx: 'f64', ty: 'f64', tz: 'f64',
  rvx: 'f64', rvy: 'f64', rvz: 'f64',
  yawT: 'f64', yaw: 'f64',
  /** Outer loop: integrator (m/s²), filtered velocity for the D term. */
  ivx: 'f64', ivy: 'f64', ivz: 'f64',
  fvx: 'f64', fvy: 'f64', fvz: 'f64',
  /** Commanded force (world, N) and attitude. */
  fx: 'f64', fy: 'f64', fz: 'f64',
  rqx: 'f64', rqy: 'f64', rqz: 'f64', rqw: 'f64',
  /** Inner loop: integrator (rad/s²), filtered rates for the D term. */
  iwx: 'f64', iwy: 'f64', iwz: 'f64',
  fwx: 'f64', fwy: 'f64', fwz: 'f64',
  posP: 'f64', velP: 'f64', velI: 'f64', velD: 'f64',
  attP: 'f64', rateP: 'f64', rateI: 'f64', rateD: 'f64',
} as const satisfies Schema;

/** Air around a drone: low-passed wake factor, air velocity of this tick, and an optional 1−cos gust. */
const AIR = {
  wake: 'f64',
  ax: 'f64', ay: 'f64', az: 'f64',
  /** Gust: elapsed and total time (0 = none), peak velocity. */
  gustT: 'f64', gustD: 'f64',
  gx: 'f64', gy: 'f64', gz: 'f64',
} as const satisfies Schema;

/** Road vehicle. Position and heading are integrated by the bicycle model; `seg` and `s` locate it on the lane graph. */
const VEHICLE = {
  kind: 'u8',
  color: 'i32',
  yaw: 'f64', v: 'f64', acc: 'f64', steer: 'f64',
  /** Current segment, arc length of the vehicle centre on it, and the connector to take at the end of the lane. */
  seg: 'i32', s: 'f64', next: 'i32',
  /** Connector this vehicle has reserved (-1: none) and the tick at which it started to ask for one (-1: not asking). */
  resv: 'i32', since: 'i32',
  /** Index of the current road in the route. */
  leg: 'i32',
  /** Lane change: lane being left (-1: none), distance covered, total distance, initial lateral offset (left +). */
  lcFrom: 'i32', lcS: 'f64', lcLen: 'f64', lcOff: 'f64',
  /** Tick of the last lane change, seconds stuck behind a full exit lane, seconds standing still. */
  lcTick: 'i32', blockT: 'f64', stopT: 'f64',
  /** Driver's desired speed relative to the limit. */
  eager: 'f64',
} as const satisfies Schema;

/** Mission of a drone, see `NavState` and `PlanState` in missionManager.ts. */
const NAV = {
  state: 'u8',
  /** Seconds left in IDLE, DELIVER and HOLD; seconds spent so far in LAND, EMERGENCY and LOST. */
  timer: 'f64',
  /** Static box ids of the landing pads at home and at the customer, -1: none. */
  home: 'i32', drop: 'i32',
  /** Carries a parcel to `drop`; otherwise on its way home. */
  outbound: 'u8',
  /** Follows a waypoint of the user instead of its mission. */
  manual: 'u8',
  /** Leaves the fleet as soon as it is home. */
  retire: 'u8',
  /** End of the flight path. */
  gx: 'f64', gy: 'f64', gz: 'f64',
  plan: 'u8',
  /** Tick at which the pending plan was asked for. */
  asked: 'i32',
  /** Leg of the path being flown. */
  leg: 'i32',
  /** The first leg leads out of a place where the drone should not be, e.g. a no-fly zone that was put there. */
  escape: 'u8',
  /** Seconds without progress, upside down, and on the ground while landing. */
  stuck: 'f64', tumble: 'f64', down: 'f64',
  delivered: 'i32',
} as const satisfies Schema;

/** See `BuildingSpec`; the entity's colliders are made from this. */
const BUILDING = {
  x: 'f64', y: 'f64', z: 'f64', yaw: 'f64',
  w: 'f64', h: 'f64', d: 'f64',
  style: 'u8', seed: 'i32', district: 'u8',
} as const satisfies Schema;

/** No-fly zone: centre of its base, heading and full size. */
const ZONE = {
  x: 'f64', y: 'f64', z: 'f64', yaw: 'f64',
  w: 'f64', h: 'f64', d: 'f64',
} as const satisfies Schema;

export interface Components {
  readonly transform: SoAStore<typeof TRANSFORM>;
  readonly body: SoAStore<typeof BODY>;
  readonly rotor: SoAStore<typeof ROTOR>;
  readonly control: SoAStore<typeof CONTROL>;
  readonly air: SoAStore<typeof AIR>;
  readonly vehicle: SoAStore<typeof VEHICLE>;
  /** Road ids from the current road to the destination. */
  readonly route: MapStore<readonly number[]>;
  readonly nav: SoAStore<typeof NAV>;
  /** Flight path: x, y, z per waypoint. */
  readonly path: MapStore<readonly number[]>;
  readonly building: SoAStore<typeof BUILDING>;
  readonly zone: SoAStore<typeof ZONE>;
}

const numbers = (what: string): MapCodec<readonly number[]> => ({
  encode: (list) => list.map(encodeNumber),
  decode: (data) => {
    if (!Array.isArray(data)) throw new Error(`Scene data: a ${what} must be an array`);
    return data.map((v) => decodeNumber(v));
  },
});

export function defineComponents(world: World): Components {
  return {
    transform: world.defineStore('transform', TRANSFORM),
    body: world.defineStore('body', BODY),
    rotor: world.defineStore('rotor', ROTOR),
    control: world.defineStore('control', CONTROL),
    air: world.defineStore('air', AIR),
    vehicle: world.defineStore('vehicle', VEHICLE),
    route: world.defineMap('route', numbers('route')),
    nav: world.defineStore('nav', NAV),
    path: world.defineMap('path', numbers('path')),
    building: world.defineStore('building', BUILDING),
    zone: world.defineStore('zone', ZONE),
  };
}
