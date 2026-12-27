import type { Components } from '../components';
import type { Query, World } from '../core/ecs/world';
import type { EventRing } from '../core/events';
import { EventType } from '../core/events';
import { IntList } from '../core/intList';
import { FIXED_DT } from '../core/loop';
import { AABB } from '../core/math/aabb';
import { hash32 } from '../core/math/rng';
import { TAU } from '../core/math/scalar';
import type { ReadonlyVec3 } from '../core/math/vec3';
import { Vec3 } from '../core/math/vec3';
import { approachSpeed, ControlMode, DEFAULT_GAINS } from '../physics/droneController';
import type { DroneController } from '../physics/droneController';
import { Contact } from '../physics/dronePhysics';
import { DRONE } from '../physics/droneSpec';
import type { StaticWorld } from '../physics/staticWorld';
import { NO_FLY, SOLID } from '../physics/staticWorld';
import type { WindField } from '../physics/windField';
import type { Octree } from './octree';
import { APPROACH_HEIGHT, COLUMN_RADIUS, PadRegistry } from './pads';
import { CLIMB_SPEED, DESCENT_SPEED, PathFollower } from './pathFollower';
import { Pathfinder3D, PlanResult } from './pathfinder3D';
import type { SwarmAvoidance } from './swarmAvoidance';
import { Avoid, NEAR_MISS_DISTANCE } from './swarmAvoidance';

export const NavState = {
  /** On its home pad with the motors off. */
  IDLE: 0,
  /** Straight up from a pad to cruise altitude. */
  CLIMB: 1,
  CRUISE: 2,
  DESCEND: 3,
  DELIVER: 4,
  LAND: 5,
  /** Hovers in place until the timer runs out, then tries again. */
  HOLD: 6,
  /** On the way to a waypoint of the user, or hovering there. */
  MANUAL: 7,
  EMERGENCY: 8,
  LOST: 9,
} as const;
export type NavState = (typeof NavState)[keyof typeof NavState];

export const NAV_LABELS: readonly string[] = [
  'Charging', 'Climbing', 'Cruising', 'Descending', 'Delivering', 'Landing', 'Holding', 'Manual waypoint', 'Emergency landing', 'Lost',
];

export const PlanState = { NONE: 0, QUEUED: 1, READY: 2, FAILED: 3 } as const;

/** Lowest cruise level and spacing of the eight levels, one per 45° of heading. */
const LEVEL_BASE = 72;
const LEVEL_STEP = 8;
/** The middle one, where the wind is judged. */
const CRUISE_LEVEL = LEVEL_BASE + 4 * LEVEL_STEP;
const HOVER_HEIGHT = 2.5;
const PARCEL_MASS = 1.5;
const DELIVERY_TIME = 4;
const TURNAROUND = 6;
/** Charging power in watts. */
const CHARGER = 9000;
/** Share of a full battery needed to take off. */
const TAKEOFF_CHARGE = 0.5;
/** A drone breaks off whatever it does and flies home when it has no more than this left, plus a share per metre of the way. */
const RETURN_CHARGE = 0.17;
const CHARGE_PER_METRE = 1e-4;
/** A head wind of this many m/s makes the way e times as expensive, one from the side costs half as much of the exponent (measured, good to 15 m/s). */
const COSTLY_WIND = 12;
/** The rest keeps a loaded drone in the air for 95 s: enough to come down from the ceiling, wherever it is. */
const EMERGENCY_CHARGE = 0.1;
const MIN_TRIP = 120;
const MAX_TRIP = 420;
/** Strongest gusts at cruise level in which a mission may start. */
const MAX_GUST = 18;
const TOUCHDOWN_SPEED = 0.45;
/** Time from the first ground contact until the motors stop. */
const SETTLE_TIME = 0.6;
/** Off the path by this much, or this long without progress: plan again from where the drone is. */
const MAX_DEVIATION = 8;
const STUCK_TIME = 4;
const CRASH_SPEED = 6;
const WRECK_TIME = 5;
const WRECK_CLEARANCE = 6;
/** Vertices the planner may expand per tick before the rest of the queue has to wait. Counted, not timed: deterministic. */
const PLAN_BUDGET = 6000;
/** Nothing solid can get this close to the centre of a drone, unless it has been built around it. */
const CORE = 0.05;
/** Every part of a level drone is this close to its vertical axis. */
const HULL_RADIUS = Math.SQRT2 * DRONE.half.x;
/** Room around the place where a new drone may appear in the air. */
const SPAWN_CLEARANCE = 1.4;
/** Room a drone needs on its way out of a zone or a safety margin it should not be in. */
const ESCAPE_RADIUS = 1.4;

/** Deliveries, fleet size and flight plans. Decides where drones want to go; how they get there is up to the controller. */
export class MissionManager {
  readonly pads: PadRegistry;
  readonly planner: Pathfinder3D;
  readonly follower: PathFollower;
  /** Number of drones the fleet should have. Limited by the number of usable home pads. */
  fleetTarget = 0;
  delivered = 0;
  lost = 0;

  private readonly drones: Query;
  /** 1 for pads that some drone has reserved, by list position in `pads`. Valid during one call only. */
  private busy = new Uint8Array(256);

  constructor(
    private readonly world: World,
    private readonly c: Components,
    private readonly statics: StaticWorld,
    private readonly tree: Octree,
    private readonly wind: WindField,
    private readonly controller: DroneController,
    private readonly avoidance: SwarmAvoidance,
    private readonly events: EventRing,
    private readonly seed: number,
    private readonly halfX: number,
    private readonly halfZ: number,
  ) {
    this.pads = new PadRegistry(statics, c, tree);
    this.planner = new Pathfinder3D(tree);
    this.follower = new PathFollower(c);
    this.drones = world.query(c.transform, c.body, c.rotor, c.control, c.air, c.nav);
  }

  // ---- fleet -------------------------------------------------------------------------------------------------------

  /** Parks a new drone on a pad. Returns its entity, or -1 if the pad is taken or unusable. */
  launch(pad: number, delay: number): number {
    const k = this.pads.findUsable(pad);
    if (k < 0) return -1;
    this.markBusy();
    if (this.busy[k] === 1) return -1;
    const e = this.create(A.set(this.pads.x[k], this.pads.y[k] + DRONE.half.y, this.pads.z[k]));
    const i = e & 0xfffff;
    this.c.nav.home[i] = pad;
    this.c.nav.timer[i] = delay;
    this.c.body.asleep[i] = 1;
    return e;
  }

  /**
   * Adds a drone that hovers at a point and then joins the fleet if there is a home pad left for it. Returns -1 if the
   * point lies outside the city or has something solid or another drone too close to it.
   */
  spawnAt(p: ReadonlyVec3): number {
    if (!this.within(p.x, p.y, p.z) || p.y < 0 || this.touches(p, SPAWN_CLEARANCE)) return -1;
    const { transform: t } = this.c;
    const { indices, count } = this.drones.refresh();
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      if ((t.px[i] - p.x) ** 2 + (t.py[i] - p.y) ** 2 + (t.pz[i] - p.z) ** 2 < NEAR_MISS_DISTANCE * NEAR_MISS_DISTANCE) return -1;
    }
    const e = this.create(p);
    const i = e & 0xfffff;
    this.assignHome(i);
    this.hold(i, 1);
    return e;
  }

  private create(p: ReadonlyVec3): number {
    const { world, c } = this;
    const e = world.create();
    const i = world.add(c.transform, e);
    world.add(c.body, e);
    world.add(c.rotor, e);
    world.add(c.control, e);
    world.add(c.air, e);
    world.add(c.nav, e);
    c.transform.px[i] = c.control.tx[i] = p.x;
    c.transform.py[i] = c.control.ty[i] = p.y;
    c.transform.pz[i] = c.control.tz[i] = p.z;
    c.transform.qw[i] = c.control.rqw[i] = 1;
    c.body.mass[i] = DRONE.mass;
    c.rotor.energy[i] = DRONE.battery;
    c.rotor.e0[i] = c.rotor.e1[i] = c.rotor.e2[i] = c.rotor.e3[i] = 1;
    c.nav.home[i] = c.nav.drop[i] = -1;
    this.controller.setGains(i, DEFAULT_GAINS);
    this.avoidance.reserve(world.capacity);
    return e;
  }

  /** Fills the free home pads up to the target at once, with staggered first take-offs. */
  populate(tick: number): void {
    for (let n = this.drones.refresh().count; n < this.fleetTarget; n++) {
      const pad = this.freeHome(hash32(this.seed, tick * 64 + n));
      if (pad < 0) return;
      this.launch(this.pads.id[pad], (8 * hash32(this.seed ^ 0x57a6, n)) / 4294967296);
    }
  }

  private manageFleet(tick: number): void {
    const { nav } = this.c;
    const { indices, count } = this.drones.refresh();
    let active = 0;
    let leaving = -1;
    let parked = -1;
    let last = -1;
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      if (nav.state[i] === NavState.LOST) {
        if (nav.timer[i] > WRECK_TIME) this.world.destroy(this.world.entityAt(i));
        continue;
      }
      if (nav.retire[i] === 1) {
        if (nav.state[i] === NavState.IDLE || nav.home[i] < 0) this.world.destroy(this.world.entityAt(i));
        else leaving = i;
        continue;
      }
      active++;
      // Nobody takes a drone out of the hands of the user. It leaves when it is released.
      if (nav.manual[i] === 0) last = i;
      if (nav.state[i] === NavState.IDLE) parked = i;
    }
    if (active < this.fleetTarget) {
      if (leaving >= 0) nav.retire[leaving] = 0;
      else {
        const pad = this.freeHome(hash32(this.seed ^ 0x1f1e, tick));
        if (pad >= 0) this.launch(this.pads.id[pad], 2);
      }
    } else if (active > this.fleetTarget) {
      if (parked >= 0) this.world.destroy(this.world.entityAt(parked));
      else if (last >= 0) nav.retire[last] = 1;
    }
  }

  // ---- pads -------------------------------------------------------------------------------------------------------

  /** Marks the pads that somebody is going to use or that a wreck lies on or falls towards. */
  private markBusy(): void {
    const { nav, transform: t } = this.c;
    if (this.busy.length < this.pads.count) this.busy = new Uint8Array(this.pads.count * 2);
    this.busy.fill(0);
    const { indices, count } = this.drones.refresh();
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      const home = nav.home[i] >= 0 ? this.pads.find(nav.home[i]) : -1;
      const drop = nav.drop[i] >= 0 ? this.pads.find(nav.drop[i]) : -1;
      if (home >= 0) this.busy[home] = 1;
      if (drop >= 0) this.busy[drop] = 1;
      if (nav.state[i] !== NavState.LOST) continue;
      for (let p = 0; p < this.pads.count; p++) {
        if (Math.abs(this.pads.x[p] - t.px[i]) + Math.abs(this.pads.z[p] - t.pz[i]) < WRECK_CLEARANCE) this.busy[p] = 1;
      }
    }
  }

  /** Number of usable home pads, and so of drones that the city can keep. */
  get homes(): number {
    const { pads } = this;
    let n = 0;
    for (let k = 0; k < pads.count; k++) if (pads.home[k] === 1 && pads.usable[k] === 1) n++;
    return n;
  }

  /** List position of a free usable home pad chosen by `random`, or -1. */
  private freeHome(random: number): number {
    const { pads, busy } = this;
    this.markBusy();
    let n = 0;
    for (let k = 0; k < pads.count; k++) if (pads.home[k] === 1 && pads.usable[k] === 1 && busy[k] === 0) n++;
    if (n === 0) return -1;
    let pick = random % n;
    for (let k = 0; ; k++) if (pads.home[k] === 1 && pads.usable[k] === 1 && busy[k] === 0 && pick-- === 0) return k;
  }

  /** Gives drone i the free home pad nearest to it. */
  private assignHome(i: number): boolean {
    const { pads, busy } = this;
    const { nav, transform: t } = this.c;
    nav.home[i] = -1;
    this.markBusy();
    let best = Infinity;
    for (let k = 0; k < pads.count; k++) {
      if (pads.home[k] === 0 || pads.usable[k] === 0 || busy[k] === 1) continue;
      const d = (pads.x[k] - t.px[i]) ** 2 + (pads.z[k] - t.pz[i]) ** 2;
      if (d >= best) continue;
      best = d;
      nav.home[i] = pads.id[k];
    }
    return nav.home[i] >= 0;
  }

  /** Picks a customer at a suitable distance from drone i. */
  private assignDrop(i: number, tick: number): boolean {
    const { pads, busy } = this;
    const { nav, transform: t } = this.c;
    nav.drop[i] = -1;
    this.markBusy();
    const random = hash32(this.seed ^ i, tick);
    for (let widen = 0; widen < 2; widen++) {
      const min = widen === 0 ? MIN_TRIP : 30;
      const max = widen === 0 ? MAX_TRIP : 2 * MAX_TRIP;
      let n = 0;
      for (let pass = 0; pass < 2; pass++) {
        let pick = pass === 0 ? -1 : random % n;
        for (let k = 0; k < pads.count; k++) {
          if (pads.home[k] === 1 || pads.usable[k] === 0 || busy[k] === 1) continue;
          const d = Math.sqrt((pads.x[k] - t.px[i]) ** 2 + (pads.z[k] - t.pz[i]) ** 2);
          if (d < min || d > max) continue;
          if (pass === 0) n++;
          else if (pick-- === 0) {
            nav.drop[i] = pads.id[k];
            return true;
          }
        }
        if (n === 0) break;
      }
    }
    return false;
  }

  // ---- state machine -----------------------------------------------------------------------------------------------

  /** Mean wind plus two standard deviations at cruise level. */
  flyable(): boolean {
    return this.wind.profile(CRUISE_LEVEL) + 2 * this.wind.speed * this.wind.turbulence < MAX_GUST;
  }

  run(tick: number): void {
    const { indices, count } = this.drones.refresh();
    for (let k = 0; k < count; k++) this.advance(indices[k], tick);
    if (tick % 10 === 0) this.manageFleet(tick);
  }

  private advance(i: number, tick: number): void {
    const { nav, transform: t, control: c, body: b, rotor: r } = this.c;
    const state = nav.state[i];
    if (state === NavState.LOST) {
      nav.timer[i] += FIXED_DT;
      return;
    }
    if (this.isLost(i)) {
      this.lose(i, tick);
      return;
    }
    if (state !== NavState.IDLE && state !== NavState.LAND && state !== NavState.EMERGENCY) {
      if (r.energy[i] < EMERGENCY_CHARGE * DRONE.battery) {
        this.land(i, NavState.EMERGENCY);
        return;
      }
      if ((nav.outbound[i] === 1 || nav.manual[i] === 1) && this.isLow(i)) {
        nav.outbound[i] = nav.manual[i] = 0;
        nav.drop[i] = -1;
        this.depart(i, tick);
        return;
      }
    }

    switch (state) {
      case NavState.IDLE: {
        r.energy[i] = Math.min(DRONE.battery, r.energy[i] + CHARGER * FIXED_DT);
        nav.timer[i] = Math.max(0, nav.timer[i] - FIXED_DT);
        if (this.pads.findUsable(nav.home[i]) < 0) {
          // Grounded while something covers the pad. If the pad itself is gone, fly to another one if there is any.
          if (this.pads.find(nav.home[i]) < 0 && this.assignHome(i)) this.hold(i, 0);
          return;
        }
        if (nav.timer[i] > 0 || nav.retire[i] === 1 || r.energy[i] < TAKEOFF_CHARGE * DRONE.battery || !this.flyable()) return;
        if (!this.assignDrop(i, tick)) {
          nav.timer[i] = 2;
          return;
        }
        nav.outbound[i] = 1;
        b.mass[i] = DRONE.mass + PARCEL_MASS;
        this.climb(i, tick);
        return;
      }
      case NavState.CLIMB:
        if (Math.abs(t.py[i] - c.ty[i]) > 1.5) return;
        if (nav.plan[i] === PlanState.FAILED) this.giveUp(i);
        else if (nav.plan[i] === PlanState.READY) {
          nav.state[i] = nav.manual[i] === 1 ? NavState.MANUAL : NavState.CRUISE;
          // Homebound drones keep the customer's pad reserved until they have left its column.
          if (nav.outbound[i] === 0) nav.drop[i] = -1;
        }
        return;
      case NavState.DESCEND: {
        const ex = t.px[i] - c.tx[i];
        const ez = t.pz[i] - c.tz[i];
        if (t.py[i] - c.ty[i] > 0.6 || ex * ex + ez * ez > 0.7) return;
        if (nav.outbound[i] === 0) this.land(i, NavState.LAND);
        else {
          nav.state[i] = NavState.DELIVER;
          nav.timer[i] = DELIVERY_TIME;
        }
        return;
      }
      case NavState.DELIVER: {
        const ex = t.px[i] - c.tx[i];
        const ey = t.py[i] - c.ty[i];
        const ez = t.pz[i] - c.tz[i];
        if (ex * ex + ey * ey + ez * ez < 1.5) nav.timer[i] -= FIXED_DT;
        if (nav.timer[i] > 0) return;
        b.mass[i] = DRONE.mass;
        nav.outbound[i] = 0;
        nav.delivered[i]++;
        this.delivered++;
        this.events.push(EventType.DELIVERY, tick, i, this.statics.owner[nav.drop[i]], t.px[i], t.py[i], t.pz[i], 0);
        this.climb(i, tick);
        return;
      }
      case NavState.LAND:
      case NavState.EMERGENCY:
        nav.timer[i] += FIXED_DT;
        if (c.mode[i] === ControlMode.FLY) {
          if ((b.contact[i] & Contact.GROUNDED) !== 0) {
            c.mode[i] = ControlMode.SETTLE;
            nav.down[i] = 0;
          } else if (state === NavState.LAND && nav.timer[i] > 15) this.hold(i, 1);
          return;
        }
        nav.down[i] += FIXED_DT;
        if (nav.down[i] < SETTLE_TIME) return;
        if ((b.contact[i] & Contact.GROUNDED) === 0) {
          // Slid off the edge, or whatever it touched is gone: this was no landing.
          if (state === NavState.LAND) this.hold(i, 1);
          else this.fly(i, NavState.EMERGENCY);
          return;
        }
        c.mode[i] = ControlMode.OFF;
        if (state === NavState.EMERGENCY) this.lose(i, tick);
        else {
          nav.state[i] = NavState.IDLE;
          nav.timer[i] = TURNAROUND;
          b.mass[i] = DRONE.mass;
        }
        return;
      case NavState.HOLD:
        nav.timer[i] -= FIXED_DT;
        if (nav.timer[i] <= 0) this.depart(i, tick);
        return;
      default: // CRUISE, MANUAL
        if (nav.plan[i] === PlanState.FAILED) this.giveUp(i);
    }
  }

  /** Is this a place where a drone can be? False for anything that is not a number. */
  private within(x: number, y: number, z: number): boolean {
    return Math.abs(x) < this.halfX + 80 && Math.abs(z) < this.halfZ + 80 && y > -5 && y < 1000;
  }

  /** Has drone i only just enough left for the way home in this wind, and for coming down there? */
  private isLow(i: number): boolean {
    const { nav, transform: t, rotor: r } = this.c;
    const { pads } = this;
    const k = pads.find(nav.home[i]);
    const dx = k < 0 ? 0 : pads.x[k] - t.px[i];
    const dz = k < 0 ? 0 : pads.z[k] - t.pz[i];
    const far = Math.sqrt(dx * dx + dz * dz) + 1e-6;
    // The way leads in a straight line down to cruise level, or up to it.
    const wind = this.wind.profile(Math.max(CRUISE_LEVEL, (t.py[i] + CRUISE_LEVEL) / 2));
    const against = 1 - (dx * Math.sin(this.wind.heading) + dz * Math.cos(this.wind.heading)) / far;
    const perMetre = CHARGE_PER_METRE * Math.exp(wind * against / (2 * COSTLY_WIND));
    return r.energy[i] < (RETURN_CHARGE + perMetre * far) * DRONE.battery;
  }

  private isLost(i: number): boolean {
    const { nav, transform: t, body: b, rotor: r, control: c } = this.c;
    if (!this.within(t.px[i], t.py[i], t.pz[i])) return true;
    if (c.mode[i] === ControlMode.OFF) return false;
    const up = 1 - 2 * (t.qx[i] * t.qx[i] + t.qz[i] * t.qz[i]);
    nav.tumble[i] = up < 0.15 ? nav.tumble[i] + FIXED_DT : 0;
    return nav.tumble[i] > 0.4 || b.impact[i] > CRASH_SPEED || r.energy[i] <= 0;
  }

  private lose(i: number, tick: number): void {
    const { nav, transform: t, control: c } = this.c;
    c.mode[i] = ControlMode.OFF;
    nav.state[i] = NavState.LOST;
    nav.timer[i] = 0;
    nav.manual[i] = 0;
    nav.home[i] = nav.drop[i] = -1;
    nav.plan[i] = PlanState.NONE;
    this.c.path.delete(i);
    this.lost++;
    this.events.push(EventType.DRONE_LOST, tick, i, -1, t.px[i], t.py[i], t.pz[i], 0);
  }

  /** The way into every state in which a drone is in the air, whatever it was doing: from here on its motors run. */
  private fly(i: number, state: NavState): void {
    const { nav, control: c, body: b } = this.c;
    nav.state[i] = state;
    if (c.mode[i] === ControlMode.FLY) return;
    c.mode[i] = ControlMode.FLY;
    b.asleep[i] = 0;
    b.restT[i] = 0;
    nav.tumble[i] = 0;
    this.controller.reset(i);
  }

  /** There is no way to the destination. Waits a moment and then tries another customer, or the same place again. */
  private giveUp(i: number): void {
    const { nav } = this.c;
    if (nav.outbound[i] === 1 && nav.manual[i] === 0) nav.drop[i] = -1;
    this.hold(i, 2);
  }

  /** Stops at the current position. */
  private hold(i: number, seconds: number): void {
    const { nav, control: c, transform: t, body: b } = this.c;
    this.fly(i, NavState.HOLD);
    nav.timer[i] = seconds;
    nav.plan[i] = PlanState.NONE;
    this.c.path.delete(i);
    c.tx[i] = t.px[i] + 0.4 * b.vx[i];
    c.ty[i] = t.py[i] + 0.4 * b.vy[i];
    c.tz[i] = t.pz[i] + 0.4 * b.vz[i];
  }

  private land(i: number, state: NavState): void {
    const { nav, control: c, transform: t } = this.c;
    nav.state[i] = state;
    nav.timer[i] = 0;
    nav.down[i] = 0;
    nav.plan[i] = PlanState.NONE;
    this.c.path.delete(i);
    if (state === NavState.LAND) return;
    nav.manual[i] = nav.outbound[i] = 0;
    nav.drop[i] = -1;
    c.tx[i] = t.px[i];
    c.tz[i] = t.pz[i];
  }

  /** From above a pad down to just over its surface. */
  private approach(i: number, pad: number): void {
    const { nav, control: c } = this.c;
    this.fly(i, NavState.DESCEND);
    nav.plan[i] = PlanState.NONE;
    this.c.path.delete(i);
    c.tx[i] = this.pads.x[pad];
    c.ty[i] = this.pads.y[pad] + HOVER_HEIGHT;
    c.tz[i] = this.pads.z[pad];
  }

  /** From somewhere in the air towards the next destination: a customer, home, or the waypoint of the user. */
  private depart(i: number, tick: number): void {
    const { nav, transform: t } = this.c;
    if (nav.manual[i] === 0) {
      if (nav.outbound[i] === 1 && this.pads.findUsable(nav.drop[i]) < 0 && !this.assignDrop(i, tick)) nav.outbound[i] = 0;
      if (nav.outbound[i] === 0 && this.pads.findUsable(nav.home[i]) < 0 && !this.assignHome(i)) {
        this.hold(i, 3);
        return;
      }
      // The height at which it is now does not matter: up there the wind may be too strong for the way home.
      A.set(t.px[i], 0, t.pz[i]);
      this.aim(i, A);
    }
    if (nav.outbound[i] === 0) nav.drop[i] = -1;
    this.fly(i, nav.manual[i] === 1 ? NavState.MANUAL : NavState.CRUISE);
    this.ask(i, tick);
  }

  /** List position of the usable pad whose column drone i is in, at home or at the customer's; -1 if it is in neither. */
  private padBelow(i: number): number {
    const { nav, transform: t } = this.c;
    const { pads } = this;
    const over = (k: number): boolean => k >= 0 && Math.abs(pads.x[k] - t.px[i]) + Math.abs(pads.z[k] - t.pz[i]) < 4;
    const home = pads.findUsable(nav.home[i]);
    const drop = pads.findUsable(nav.drop[i]);
    return over(home) ? home : over(drop) ? drop : -1;
  }

  /** Straight up out of the column of the pad below, if the drone is in one, then on to the next destination. */
  private climb(i: number, tick: number): void {
    const { nav, control: c, transform: t } = this.c;
    const pad = this.padBelow(i);
    if (
      pad < 0
      || (nav.manual[i] === 1 && t.py[i] > this.pads.y[pad] + APPROACH_HEIGHT)
      || (nav.manual[i] === 0 && nav.outbound[i] === 0 && this.pads.findUsable(nav.home[i]) < 0)
    ) {
      this.depart(i, tick);
      return;
    }
    A.set(this.pads.x[pad], this.pads.y[pad], this.pads.z[pad]);
    c.tx[i] = A.x;
    c.tz[i] = A.z;
    c.ty[i] = nav.manual[i] === 1 ? A.y + APPROACH_HEIGHT + 2 : this.aim(i, A);
    this.fly(i, NavState.CLIMB);
    this.ask(i, tick);
  }

  /** Sets the end of the path to the column of the destination pad. Returns the cruise level, which depends on the course and is well above `from`. */
  private aim(i: number, from: ReadonlyVec3): number {
    const { nav } = this.c;
    const { pads, tree } = this;
    const to = pads.find(nav.outbound[i] === 1 ? nav.drop[i] : nav.home[i]);
    const course = (Math.atan2(pads.x[to] - from.x, pads.z[to] - from.z) + TAU) % TAU;
    const level = LEVEL_BASE + LEVEL_STEP * (Math.floor(course / (TAU / 8)) % 8);
    const highest = tree.air.y1 * tree.leaf - 2;
    nav.gx[i] = pads.x[to];
    nav.gy[i] = Math.min(highest, Math.max(level, from.y + APPROACH_HEIGHT, pads.y[to] + APPROACH_HEIGHT));
    nav.gz[i] = pads.z[to];
    return nav.gy[i];
  }

  /** Queues a flight plan. Until it is there the drone keeps following the old path, or waits where it is. */
  private ask(i: number, tick: number): void {
    const { nav, control: c, transform: t } = this.c;
    if (nav.plan[i] !== PlanState.QUEUED) nav.asked[i] = tick;
    nav.plan[i] = PlanState.QUEUED;
    nav.stuck[i] = 0;
    if (nav.state[i] === NavState.CLIMB || this.c.path.get(i) !== undefined) return;
    c.tx[i] = t.px[i];
    c.ty[i] = t.py[i];
    c.tz[i] = t.pz[i];
  }

  // ---- commands of the user ----------------------------------------------------------------------------------------

  /** Sends drone i to a point, or as close to it as the airspace allows. False if it cannot fly there or this is no point. */
  setWaypoint(i: number, p: ReadonlyVec3, tick: number): boolean {
    const { nav } = this.c;
    const state = nav.state[i];
    if (state === NavState.LOST || state === NavState.EMERGENCY || this.isLow(i)) return false;
    if (!this.tree.nearestFree(p, Infinity, 0.5, () => true, B)) return false;
    nav.manual[i] = 1;
    nav.retire[i] = 0;
    nav.gx[i] = B.x;
    nav.gy[i] = B.y;
    nav.gz[i] = B.z;
    this.c.path.delete(i);
    this.climb(i, tick);
    return true;
  }

  /** Lets drone i continue with its mission after a waypoint. */
  resume(i: number, tick: number): void {
    const { nav } = this.c;
    if (nav.manual[i] === 0) return;
    nav.manual[i] = 0;
    this.c.path.delete(i);
    this.climb(i, tick);
  }

  // ---- edits -------------------------------------------------------------------------------------------------------

  /** Checks every flight against the changed city. Call at the start of the first tick after an edit. */
  revalidate(tick: number): void {
    const { nav, body: b, transform: t, control: c } = this.c;
    const { statics } = this;
    const { indices, count } = this.drones.refresh();
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      b.asleep[i] = 0;
      b.restT[i] = 0;
      if (nav.state[i] === NavState.LOST) continue;
      if (nav.state[i] === NavState.IDLE) this.carry(i);
      A.set(t.px[i], t.py[i], t.pz[i]);
      if (this.touches(A, CORE)) {
        this.lose(i, tick);
        continue;
      }
      switch (nav.state[i]) {
        case NavState.CLIMB:
          B.set(c.tx[i], c.ty[i], c.tz[i]);
          A.y = Math.min(A.y + COLUMN_RADIUS, B.y);
          if (statics.corridorBlocked(A, B, 2, SOLID | NO_FLY) || !this.destinationOpen(i)) this.depart(i, tick);
          else if (nav.plan[i] === PlanState.READY && !this.pathClear(i, false)) this.ask(i, tick);
          break;
        case NavState.CRUISE:
          if (!this.destinationOpen(i)) this.depart(i, tick);
          else if (nav.plan[i] === PlanState.READY && !this.pathClear(i, true)) this.ask(i, tick);
          break;
        case NavState.DESCEND:
        case NavState.DELIVER:
        case NavState.LAND: {
          const pad = this.pads.findUsable(nav.outbound[i] === 1 ? nav.drop[i] : nav.home[i]);
          if (pad < 0 || Math.abs(this.pads.x[pad] - c.tx[i]) + Math.abs(this.pads.z[pad] - c.tz[i]) > 0.1) this.depart(i, tick);
          else if (this.pads.y[pad] + HOVER_HEIGHT !== c.ty[i]) this.approach(i, pad);
          break;
        }
        case NavState.MANUAL:
          B.set(nav.gx[i], nav.gy[i], nav.gz[i]);
          if (!this.tree.isFree(B)) this.setWaypoint(i, B.clone(), tick);
          else if (nav.plan[i] === PlanState.READY && !this.pathClear(i, true)) this.ask(i, tick);
          break;
      }
    }
  }

  /** A parked drone stands on its pad and goes where the pad goes. */
  private carry(i: number): void {
    const { nav, transform: t, body: b } = this.c;
    const k = this.pads.find(nav.home[i]);
    if (k < 0) return;
    const y = this.pads.y[k] + DRONE.half.y;
    const dx = this.pads.x[k] - t.px[i];
    const dz = this.pads.z[k] - t.pz[i];
    if (dx * dx + dz * dz < 2 && Math.abs(y - t.py[i]) < 0.1) return;
    t.px[i] = this.pads.x[k];
    t.py[i] = y;
    t.pz[i] = this.pads.z[k];
    const n = Math.sqrt(t.qy[i] * t.qy[i] + t.qw[i] * t.qw[i]);
    t.qx[i] = t.qz[i] = 0;
    t.qy[i] = n > 0 ? t.qy[i] / n : 0;
    t.qw[i] = n > 0 ? t.qw[i] / n : 1;
    b.vx[i] = b.vy[i] = b.vz[i] = b.wx[i] = b.wy[i] = b.wz[i] = 0;
  }

  /** Is the pad at the end of the path still usable, below the end of the path? */
  private destinationOpen(i: number): boolean {
    const { nav } = this.c;
    const { x, y, z } = this.pads;
    if (nav.manual[i] === 1) return true;
    const k = this.pads.findUsable(nav.outbound[i] === 1 ? nav.drop[i] : nav.home[i]);
    return k >= 0 && Math.abs(x[k] - nav.gx[i]) + Math.abs(z[k] - nav.gz[i]) < 0.1 && y[k] + APPROACH_HEIGHT <= nav.gy[i];
  }

  /** Is something solid nearer to a point than `distance`, or the point inside it? */
  private touches(p: ReadonlyVec3, distance: number): boolean {
    REGION.setCenterHalf(p, SIZE.set(distance, distance, distance));
    this.statics.queryRegion(REGION, SOLID, FOUND.clear());
    for (let k = 0; k < FOUND.length; k++) if (this.statics.distanceTo(FOUND.data[k], p).t < distance) return true;
    return false;
  }

  /** Are the remaining legs still free? The current one counts from the position of the drone. */
  private pathClear(i: number, flying: boolean): boolean {
    const { nav, transform: t, path } = this.c;
    const p = path.get(i);
    if (p === undefined) return false;
    for (let k = flying ? nav.leg[i] : 0; 3 * k + 5 < p.length; k++) {
      A.set(p[3 * k], p[3 * k + 1], p[3 * k + 2]);
      B.set(p[3 * k + 3], p[3 * k + 4], p[3 * k + 5]);
      if (flying && k === nav.leg[i]) {
        // Behind the drone nothing matters any more.
        D.subVectors(B, A);
        const l2 = D.lengthSq();
        const u = l2 > 0 ? ((t.px[i] - A.x) * D.x + (t.py[i] - A.y) * D.y + (t.pz[i] - A.z) * D.z) / l2 : 0;
        A.addScaled(D, Math.min(1, Math.max(0, u)));
      }
      if (!this.tree.segmentFree(A, B)) return false;
    }
    return true;
  }

  // ---- guidance ----------------------------------------------------------------------------------------------------

  /** Velocity that every flying drone would choose if it were alone, and what it does about the others. */
  guide(tick: number): void {
    const { nav, control: c, body: b } = this.c;
    const { mode } = this.avoidance;
    const { indices, count } = this.drones.refresh();
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      mode[i] = Avoid.NONE;
      if (c.mode[i] !== ControlMode.FLY) continue;
      switch (nav.state[i]) {
        case NavState.CLIMB:
          mode[i] = Avoid.COLUMN;
          this.controller.positionToVelocity(i, 4, CLIMB_SPEED, DESCENT_SPEED);
          break;
        case NavState.DESCEND:
        case NavState.DELIVER:
          mode[i] = Avoid.COLUMN;
          this.descend(i);
          break;
        case NavState.LAND:
          this.controller.positionToVelocity(i, 3, 0, 0);
          c.rvy[i] = -TOUCHDOWN_SPEED;
          break;
        case NavState.EMERGENCY:
          mode[i] = Avoid.SINK;
          this.controller.positionToVelocity(i, 3, 0, 0);
          c.rvy[i] = -Math.min(DESCENT_SPEED, Math.max(2 * TOUCHDOWN_SPEED, approachSpeed(this.heightOf(i), 0.8, 2)));
          break;
        case NavState.CRUISE:
        case NavState.MANUAL:
          mode[i] = nav.escape[i] === 1 && nav.leg[i] === 0 ? Avoid.ESCAPE : Avoid.FULL;
          this.cruise(i, tick);
          break;
        default:
          mode[i] = Avoid.FULL;
          this.controller.positionToVelocity(i, 6, CLIMB_SPEED, DESCENT_SPEED);
      }
      if (b.vx[i] * b.vx[i] + b.vz[i] * b.vz[i] > 4) c.yawT[i] = Math.atan2(b.vx[i], b.vz[i]);
    }
  }

  /** Distance from the underside of drone i to whatever is below any part of it. */
  private heightOf(i: number): number {
    const { transform: t } = this.c;
    A.x = t.px[i];
    A.y = t.py[i];
    A.z = t.pz[i];
    return this.statics.sweepSphere(A, DOWN, HULL_RADIUS, SOLID) ? -DOWN.y * this.statics.hit.t + HULL_RADIUS - DRONE.half.y : 0;
  }

  /** Down the column of a pad, but only while the drone is over it. */
  private descend(i: number): void {
    const { control: c, transform: t } = this.c;
    const ex = t.px[i] - c.tx[i];
    const ez = t.pz[i] - c.tz[i];
    this.controller.positionToVelocity(i, 4, CLIMB_SPEED, DESCENT_SPEED);
    if (ex * ex + ez * ez > 2.2) c.rvy[i] = Math.max(c.rvy[i], 0);
  }

  private cruise(i: number, tick: number): void {
    const { nav, body: b } = this.c;
    if (this.c.path.get(i) === undefined) {
      this.controller.positionToVelocity(i, 6, CLIMB_SPEED, DESCENT_SPEED);
      return;
    }
    const arrived = this.follower.follow(i);
    if (nav.plan[i] !== PlanState.READY) return;
    if (arrived) {
      nav.stuck[i] = 0;
      if (nav.state[i] === NavState.MANUAL) return;
      const pad = this.pads.findUsable(nav.outbound[i] === 1 ? nav.drop[i] : nav.home[i]);
      if (pad < 0) {
        this.depart(i, tick);
        return;
      }
      this.approach(i, pad);
      return;
    }
    const slow = b.vx[i] * b.vx[i] + b.vy[i] * b.vy[i] + b.vz[i] * b.vz[i] < 0.5;
    nav.stuck[i] = slow && this.follower.remaining > 3 ? nav.stuck[i] + FIXED_DT : 0;
    if (nav.stuck[i] > STUCK_TIME || this.follower.deviation > MAX_DEVIATION) this.ask(i, tick);
  }

  // ---- planning ---------------------------------------------------------------------------------------------------

  /** Works through the queue, oldest request first, until this tick's budget is spent. */
  plan(): void {
    const { nav } = this.c;
    const { indices, count } = this.drones.refresh();
    let budget = PLAN_BUDGET;
    while (budget > 0) {
      let next = -1;
      for (let k = 0; k < count; k++) {
        const i = indices[k];
        if (nav.plan[i] === PlanState.QUEUED && (next < 0 || nav.asked[i] < nav.asked[next])) next = i;
      }
      if (next < 0) return;
      this.planFor(next);
      budget -= this.planner.expansions + 200;
    }
  }

  private planFor(i: number): void {
    const { nav, transform: t, control: c, path } = this.c;
    const { planner, tree } = this;
    if (nav.state[i] === NavState.CLIMB) A.set(c.tx[i], c.ty[i], c.tz[i]);
    else A.set(t.px[i], t.py[i], t.pz[i]);
    B.set(nav.gx[i], nav.gy[i], nav.gz[i]);
    let result = planner.plan(A, B);
    let escaping = false;
    if (result === PlanResult.START_BLOCKED) {
      // Too close to a wall for the voxels, or inside a new zone: first the shortest way out that hits nothing solid.
      const from = A.clone();
      escaping = tree.nearestFree(from, 150, 0.5, (q) => !this.statics.corridorBlocked(from, q, ESCAPE_RADIUS, SOLID), A);
      if (!escaping) escaping = tree.nearestFree(from, 150, 0.5, (q) => !this.statics.corridorBlocked(from, q, 0.3, SOLID), A);
      if (escaping) result = planner.plan(A, B);
      D.copy(from);
    }
    if (result !== PlanResult.OK) {
      nav.plan[i] = PlanState.FAILED;
      path.delete(i);
      return;
    }
    const points: number[] = escaping ? [D.x, D.y, D.z] : [];
    for (let k = 0; k < 3 * planner.count; k++) points.push(planner.points[k]);
    path.set(i, points);
    nav.plan[i] = PlanState.READY;
    nav.leg[i] = 0;
    nav.escape[i] = escaping ? 1 : 0;
    nav.stuck[i] = 0;
  }
}

const A = new Vec3();
const B = new Vec3();
const D = new Vec3();
/** Longer than any fall. */
const DOWN = new Vec3(0, -2000, 0);
const SIZE = new Vec3();
const REGION = new AABB();
const FOUND = new IntList(16);
