import type { Components } from '../../src/engine/components';
import { defineComponents } from '../../src/engine/components';
import { World } from '../../src/engine/core/ecs/world';
import { EventRing } from '../../src/engine/core/events';
import { ControlMode, DEFAULT_GAINS, DroneController } from '../../src/engine/physics/droneController';
import type { KinematicBodies } from '../../src/engine/physics/dronePhysics';
import { DronePhysics } from '../../src/engine/physics/dronePhysics';
import { DRONE, HOVER_SPEED } from '../../src/engine/physics/droneSpec';
import { GROUND, SOLID, StaticWorld } from '../../src/engine/physics/staticWorld';
import { WindField } from '../../src/engine/physics/windField';

/** Smallest world in which drones fly: ground, wind, controller and rigid bodies. No missions, no planner. */
export class FlightRig {
  readonly world = new World(64);
  readonly c: Components = defineComponents(this.world);
  readonly statics = new StaticWorld();
  readonly wind: WindField;
  readonly events = new EventRing();
  readonly controller = new DroneController(this.c);
  readonly physics: DronePhysics;
  readonly drones = this.world.query(this.c.transform, this.c.body, this.c.rotor, this.c.control, this.c.air);
  tick = 0;
  maxSpeed = 14;

  constructor(seed = 1, kinematic: KinematicBodies | null = null) {
    this.wind = new WindField(seed);
    // Large enough that even a hurricane blows nobody over the edge during a test.
    this.statics.addBox(0, -10, 0, 20_000, 10, 20_000, 0, SOLID | GROUND, -1);
    this.physics = new DronePhysics(this.c, this.drones, this.statics, this.wind, this.controller, this.events, kinematic);
  }

  /** Adds a drone; `flying` ones start with their rotors at hover speed and hold their position. */
  spawn(x: number, y: number, z: number, flying = true): number {
    const { transform: t, body: b, rotor: r, control: c, air: a } = this.c;
    const e = this.world.create();
    const i = this.world.add(t, e);
    for (const s of [b, r, c, a]) this.world.add(s, e);
    t.px[i] = c.tx[i] = x;
    t.py[i] = c.ty[i] = y;
    t.pz[i] = c.tz[i] = z;
    t.qw[i] = c.rqw[i] = 1;
    b.mass[i] = DRONE.mass;
    r.energy[i] = DRONE.battery;
    r.e0[i] = r.e1[i] = r.e2[i] = r.e3[i] = 1;
    this.controller.setGains(i, DEFAULT_GAINS);
    if (flying) this.start(i);
    return i;
  }

  start(i: number): void {
    const { rotor: r, control: c, body: b } = this.c;
    c.mode[i] = ControlMode.FLY;
    b.asleep[i] = 0;
    r.w0[i] = r.w1[i] = r.w2[i] = r.w3[i] = HOVER_SPEED;
    this.controller.reset(i);
  }

  step(): void {
    this.wind.advance(1 / 60);
    const { indices, count } = this.drones.refresh();
    for (let k = 0; k < count; k++) {
      this.controller.positionToVelocity(indices[k], this.maxSpeed, 5, 4);
      this.controller.outer(indices[k]);
    }
    this.physics.step(this.tick++);
  }

  /** Distance between a drone and its position set-point. */
  error(i: number): number {
    const { transform: t, control: c } = this.c;
    return Math.hypot(t.px[i] - c.tx[i], t.py[i] - c.ty[i], t.pz[i] - c.tz[i]);
  }

  /** Angle between the rotor axis and vertical, in radians. */
  tilt(i: number): number {
    const { transform: t } = this.c;
    return Math.acos(Math.min(1, 1 - 2 * (t.qx[i] ** 2 + t.qz[i] ** 2)));
  }
}
