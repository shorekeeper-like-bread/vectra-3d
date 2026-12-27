import type { Components } from '../components';
import type { EventRing } from '../core/events';
import { EventType } from '../core/events';
import type { Query } from '../core/ecs/world';
import { IntList } from '../core/intList';
import { FIXED_DT } from '../core/loop';
import { AABB } from '../core/math/aabb';
import { OBB } from '../core/math/obb';
import { Quat } from '../core/math/quat';
import { lowPassAlpha, TAU } from '../core/math/scalar';
import { Vec3 } from '../core/math/vec3';
import { collideObbObb, Manifold } from './collision';
import { ContactSolver, integrateGyroscopic, STATIC_BODY } from './contactSolver';
import type { DroneController } from './droneController';
import { ControlMode, SUB_DT, SUBSTEPS } from './droneController';
import { AIR_DENSITY, DRONE, GRAVITY, HOVER_SPEED } from './droneSpec';
import { SpatialHash3D } from './spatialHash';
import type { StaticWorld } from './staticWorld';
import { SOLID } from './staticWorld';
import type { WindField } from './windField';

/** Bits of `body.contact`. */
export const Contact = { TOUCHING: 1, GROUNDED: 2 } as const;

/** Moving boxes that push drones but are not pushed back, i.e. road vehicles. */
export interface KinematicBodies {
  readonly count: number;
  /** Bounding radius and entity index of body `k`. */
  radius(k: number): number;
  entity(k: number): number;
  position(k: number, out: Vec3): void;
  /** Box and world velocity of body `k`. */
  load(k: number, box: OBB, velocity: Vec3): void;
}

const WAKE_ALPHA = lowPassAlpha(FIXED_DT, 0.4);
const MOTOR_ALPHA = lowPassAlpha(SUB_DT, DRONE.motorTau);
/** Contacts slower than this are touch-downs, not collisions. */
const EVENT_SPEED = 1.5;
const SLEEP_SPEED = 0.05;
const SLEEP_TIME = 0.5;
/** Radius of the sphere swept inside the hull; smaller than the hull so that resting contacts never block sliding. */
const CCD_RADIUS = 0.1;
const CCD_MIN_TRAVEL = 0.05;
const DRONE_RADIUS = DRONE.half.length();

/**
 * 6-DOF rigid-body dynamics of all drones. Every tick runs `SUBSTEPS` rounds of: inner control loop → rotor lag → forces
 * and torques → velocities → contacts → positions. Drones move only through forces and contact impulses.
 */
export class DronePhysics {
  readonly hash = new SpatialHash3D(12);
  /** Entity index of each hash slot. */
  readonly slots = new IntList(64);

  private readonly solver = new ContactSolver();
  private readonly boxStart = new IntList(64);
  private readonly boxes = new IntList(256);
  private readonly pairs = new IntList(64);
  private readonly kinematicPairs = new IntList(64);
  private readonly bodyId = new IntList(64);
  private readonly hulls: OBB[] = [];
  private kinematicHash = new SpatialHash3D(12);

  constructor(
    private readonly c: Components,
    private readonly drones: Query,
    private readonly world: StaticWorld,
    private readonly wind: WindField,
    private readonly controller: DroneController,
    private readonly events: EventRing,
    private readonly kinematic: KinematicBodies | null = null,
  ) {}

  /** Rebuilds the drone hash from the current positions. */
  updateHash(): void {
    const { transform: t } = this.c;
    const { indices, count } = this.drones.refresh();
    this.slots.clear();
    this.hash.begin(count);
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      this.slots.push(i);
      this.hash.add(P.set(t.px[i], t.py[i], t.pz[i]), DRONE_RADIUS);
    }
    this.hash.end();
  }

  step(tick: number): void {
    const { indices, count } = this.drones.refresh();
    if (count === 0) return;
    this.updateHash();
    this.gatherAir();
    this.gatherCandidates();
    const { body } = this.c;
    for (let k = 0; k < count; k++) {
      body.contact[indices[k]] = 0;
      body.impact[indices[k]] = 0;
    }
    for (let s = 0; s < SUBSTEPS; s++) {
      for (let k = 0; k < count; k++) {
        const i = indices[k];
        if (body.asleep[i] === 1) continue;
        this.controller.inner(i);
        this.integrateVelocity(i);
      }
      this.resolveContacts(tick);
      for (let k = 0; k < count; k++) {
        if (body.asleep[indices[k]] === 0) this.integratePosition(indices[k], k);
      }
    }
    for (let k = 0; k < count; k++) this.finish(indices[k]);
  }

  /** Air velocity at every drone, constant over the tick. */
  private gatherAir(): void {
    const { transform: t, air: a, body: b } = this.c;
    const { indices, count } = this.drones;
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      if (b.asleep[i] === 1) continue;
      P.set(t.px[i], t.py[i], t.pz[i]);
      a.wake[i] += (this.wind.wakeAt(this.world, P) - a.wake[i]) * WAKE_ALPHA;
      this.wind.sample(P, a.wake[i], V);
      if (a.gustD[i] > 0) {
        const g = 0.5 - 0.5 * Math.cos((TAU * a.gustT[i]) / a.gustD[i]);
        V.x += a.gx[i] * g;
        V.y += a.gy[i] * g;
        V.z += a.gz[i] * g;
        a.gustT[i] += FIXED_DT;
        if (a.gustT[i] >= a.gustD[i]) a.gustT[i] = a.gustD[i] = 0;
      }
      a.ax[i] = V.x;
      a.ay[i] = V.y;
      a.az[i] = V.z;
    }
  }

  /** Everything a drone could touch during this tick. Empty for a drone in open air, which then skips the narrowphase. */
  private gatherCandidates(): void {
    const { transform: t, body: b } = this.c;
    const { indices, count } = this.drones;
    this.boxes.clear();
    this.boxStart.clear();
    this.pairs.clear();
    this.kinematicPairs.clear();
    const kin = this.kinematic;
    if (kin !== null) {
      this.kinematicHash.begin(kin.count);
      for (let k = 0; k < kin.count; k++) {
        kin.position(k, P);
        this.kinematicHash.add(P, kin.radius(k));
      }
      this.kinematicHash.end();
    }
    for (let k = 0; k < count; k++) {
      while (this.hulls.length <= k) this.hulls.push(new OBB());
      const i = indices[k];
      this.boxStart.push(this.boxes.length);
      P.set(t.px[i], t.py[i], t.pz[i]);
      const speed = Math.sqrt(b.vx[i] * b.vx[i] + b.vy[i] * b.vy[i] + b.vz[i] * b.vz[i]);
      const reach = DRONE_RADIUS + 0.5 + speed * FIXED_DT * 1.5;
      let active = b.asleep[i] === 0;
      FOUND.clear();
      this.hash.query(P, reach, FOUND);
      FOUND.sort();
      for (let f = 0; f < FOUND.length; f++) {
        const j = FOUND.data[f];
        if (j === k || (b.asleep[i] === 1 && b.asleep[indices[j]] === 1)) continue;
        active = true;
        if (j < k) continue;
        this.pairs.push(k);
        this.pairs.push(j);
      }
      if (kin !== null && kin.count > 0) {
        FOUND.clear();
        this.kinematicHash.query(P, reach + 0.5, FOUND);
        FOUND.sort();
        for (let f = 0; f < FOUND.length; f++) {
          active = true;
          this.kinematicPairs.push(k);
          this.kinematicPairs.push(FOUND.data[f]);
        }
      }
      // A sleeper that may be woken during this tick needs the floor it lies on.
      if (!active) continue;
      REGION.setCenterHalf(P, HALF.set(reach, reach, reach));
      this.world.queryRegion(REGION, SOLID, this.boxes);
    }
    this.boxStart.push(this.boxes.length);
  }

  private integrateVelocity(i: number): void {
    const { transform: t, body: b, rotor: r, air: a } = this.c;
    r.w0[i] += (r.c0[i] - r.w0[i]) * MOTOR_ALPHA;
    r.w1[i] += (r.c1[i] - r.w1[i]) * MOTOR_ALPHA;
    r.w2[i] += (r.c2[i] - r.w2[i]) * MOTOR_ALPHA;
    r.w3[i] += (r.c3[i] - r.w3[i]) * MOTOR_ALPHA;
    const { kf, arm, kappa, dragArea, inertia, angularDrag1, angularDrag2 } = DRONE;
    const f0 = r.e0[i] * kf * r.w0[i] * r.w0[i];
    const f1 = r.e1[i] * kf * r.w1[i] * r.w1[i];
    const f2 = r.e2[i] * kf * r.w2[i] * r.w2[i];
    const f3 = r.e3[i] * kf * r.w3[i] * r.w3[i];

    // Body-frame force: thrust along +Y and quadratic drag against the relative wind, axis by axis.
    Q.set(t.qx[i], t.qy[i], t.qz[i], t.qw[i]);
    V.set(b.vx[i] - a.ax[i], b.vy[i] - a.ay[i], b.vz[i] - a.az[i]);
    Q.rotateInverse(V, V);
    const drag = -0.5 * AIR_DENSITY * V.length();
    V.x *= drag * dragArea.x;
    V.y = V.y * drag * dragArea.y + f0 + f1 + f2 + f3;
    V.z *= drag * dragArea.z;
    Q.rotate(V, V);
    const k = SUB_DT / b.mass[i];
    b.vx[i] += V.x * k;
    b.vy[i] += V.y * k - GRAVITY * SUB_DT;
    b.vz[i] += V.z * k;

    W.set(b.wx[i], b.wy[i], b.wz[i]);
    const damping = angularDrag1 + angularDrag2 * W.length();
    const tx = arm * (-f0 - f1 + f2 + f3) - damping * W.x;
    const ty = kappa * (f0 - f1 + f2 - f3) - damping * W.y;
    const tz = arm * (f0 - f1 - f2 + f3) - damping * W.z;
    W.x += (tx / inertia.x) * SUB_DT;
    W.y += (ty / inertia.y) * SUB_DT;
    W.z += (tz / inertia.z) * SUB_DT;
    integrateGyroscopic(W, inertia, SUB_DT);
    b.wx[i] = W.x;
    b.wy[i] = W.y;
    b.wz[i] = W.z;
  }

  private resolveContacts(tick: number): void {
    const { boxes, boxStart, pairs, kinematicPairs, bodyId, hulls, solver, world, kinematic } = this;
    if (boxes.length + pairs.length + kinematicPairs.length === 0) return;
    const { indices, count } = this.drones;
    const { transform: t, body: b } = this.c;
    solver.begin();
    bodyId.clear();
    for (let k = 0; k < count; k++) {
      bodyId.push(-1);
      const i = indices[k];
      P.set(t.px[i], t.py[i], t.pz[i]);
      hulls[k].set(P, DRONE.half, Q.set(t.qx[i], t.qy[i], t.qz[i], t.qw[i]));
    }
    for (let k = 0; k < count; k++) {
      for (let s = boxStart.data[k]; s < boxStart.data[k + 1]; s++) {
        const id = boxes.data[s];
        world.getOBB(id, OTHER);
        if (!collideObbObb(hulls[k], OTHER, M)) continue;
        this.touch(k, indices[k], ZERO, EventType.DRONE_STATIC, world.owner[id], tick);
        solver.addManifold(this.register(k), hulls[k].center, STATIC_BODY, OTHER.center, M, DRONE.friction, DRONE.restitution);
      }
    }
    for (let s = 0; s < pairs.length; s += 2) {
      const k = pairs.data[s];
      const j = pairs.data[s + 1];
      if (!collideObbObb(hulls[k], hulls[j], M)) continue;
      const other = indices[j];
      b.asleep[other] = 0;
      b.asleep[indices[k]] = 0;
      V2.set(b.vx[other], b.vy[other], b.vz[other]);
      this.touch(k, indices[k], V2, EventType.DRONE_DRONE, other, tick);
      b.impact[other] = Math.max(b.impact[other], b.impact[indices[k]]);
      b.contact[other] |= Contact.TOUCHING;
      solver.addManifold(this.register(k), hulls[k].center, this.register(j), hulls[j].center, M, DRONE.friction, DRONE.restitution);
    }
    if (kinematic !== null) {
      for (let s = 0; s < kinematicPairs.length; s += 2) {
        const k = kinematicPairs.data[s];
        const id = kinematicPairs.data[s + 1];
        kinematic.load(id, OTHER, V2);
        if (!collideObbObb(hulls[k], OTHER, M)) continue;
        b.asleep[indices[k]] = 0;
        this.touch(k, indices[k], V2, EventType.DRONE_VEHICLE, kinematic.entity(id), tick);
        const other = solver.addBody(0, ZERO, IDENTITY, V2, ZERO);
        solver.addManifold(this.register(k), hulls[k].center, other, OTHER.center, M, DRONE.friction, DRONE.restitution);
      }
    }
    if (solver.contactCount === 0) return;
    solver.solve();
    for (let k = 0; k < count; k++) {
      const id = bodyId.data[k];
      if (id < 0) continue;
      const i = indices[k];
      solver.velocity(id, V);
      b.vx[i] = V.x;
      b.vy[i] = V.y;
      b.vz[i] = V.z;
      solver.angularVelocity(id, W);
      Q.set(t.qx[i], t.qy[i], t.qz[i], t.qw[i]).rotateInverse(W, W);
      b.wx[i] = W.x;
      b.wy[i] = W.y;
      b.wz[i] = W.z;
      solver.correction(id, V);
      t.px[i] += V.x;
      t.py[i] += V.y;
      t.pz[i] += V.z;
    }
  }

  /** Solver body of drone slot `k`, registered on first contact. */
  private register(k: number): number {
    const known = this.bodyId.data[k];
    if (known >= 0) return known;
    const { body: b, transform: t } = this.c;
    const i = this.drones.indices[k];
    const I = DRONE.inertia;
    Q.set(t.qx[i], t.qy[i], t.qz[i], t.qw[i]);
    V.set(b.vx[i], b.vy[i], b.vz[i]);
    W.set(b.wx[i], b.wy[i], b.wz[i]);
    const id = this.solver.addBody(1 / b.mass[i], INV.set(1 / I.x, 1 / I.y, 1 / I.z), Q, V, W);
    this.bodyId.data[k] = id;
    return id;
  }

  /** Records a contact of drone `i` with the manifold in `M`; the first hard one of a series raises an event. */
  private touch(k: number, i: number, otherVelocity: Vec3, type: EventType, other: number, tick: number): void {
    const { body: b, transform: t } = this.c;
    const n = M.normal;
    // Approach speed at the contact point, rotation included.
    W.set(b.wx[i], b.wy[i], b.wz[i]).applyQuat(Q.set(t.qx[i], t.qy[i], t.qz[i], t.qw[i]));
    V.set(M.points[0], M.points[1], M.points[2]).sub(this.hulls[k].center);
    W.crossVectors(W, V);
    const speed = -(
      (b.vx[i] + W.x - otherVelocity.x) * n.x +
      (b.vy[i] + W.y - otherVelocity.y) * n.y +
      (b.vz[i] + W.z - otherVelocity.z) * n.z
    );
    if (speed > EVENT_SPEED && b.impact[i] <= EVENT_SPEED) {
      this.events.push(type, tick, i, other, M.points[0], M.points[1], M.points[2], speed);
    }
    b.impact[i] = Math.max(b.impact[i], speed);
    b.contact[i] |= n.y > 0.7 ? Contact.TOUCHING | Contact.GROUNDED : Contact.TOUCHING;
  }

  private integratePosition(i: number, k: number): void {
    const { transform: t, body: b } = this.c;
    V.set(b.vx[i], b.vy[i], b.vz[i]).scale(SUB_DT);
    // The hull overlaps a wall for several sub-steps at ordinary speed. Beyond that, sweep a sphere inside the hull.
    if (V.lengthSq() > CCD_MIN_TRAVEL * CCD_MIN_TRAVEL && this.boxStart.data[k] < this.boxStart.data[k + 1]) {
      P.set(t.px[i], t.py[i], t.pz[i]);
      if (this.world.sweepSphere(P, V, CCD_RADIUS, SOLID)) V.scale(this.world.hit.t);
    }
    t.px[i] += V.x;
    t.py[i] += V.y;
    t.pz[i] += V.z;
    W.set(b.wx[i], b.wy[i], b.wz[i]);
    Q.set(t.qx[i], t.qy[i], t.qz[i], t.qw[i]).integrateBody(W, SUB_DT);
    t.qx[i] = Q.x;
    t.qy[i] = Q.y;
    t.qz[i] = Q.z;
    t.qw[i] = Q.w;
  }

  /** Battery and sleeping, once per tick. */
  private finish(i: number): void {
    const { body: b, rotor: r, control: c } = this.c;
    if (b.asleep[i] === 1) return;
    const w3 = r.w0[i] ** 3 + r.w1[i] ** 3 + r.w2[i] ** 3 + r.w3[i] ** 3;
    const power = (DRONE.hoverPower * w3) / (4 * HOVER_SPEED ** 3) + (c.mode[i] === ControlMode.OFF ? 0 : DRONE.avionicsPower);
    r.energy[i] = Math.max(0, r.energy[i] - power * FIXED_DT);
    const v2 = b.vx[i] * b.vx[i] + b.vy[i] * b.vy[i] + b.vz[i] * b.vz[i];
    const w2 = b.wx[i] * b.wx[i] + b.wy[i] * b.wy[i] + b.wz[i] * b.wz[i];
    const still = c.mode[i] === ControlMode.OFF && b.contact[i] !== 0 && v2 < SLEEP_SPEED ** 2 && w2 < SLEEP_SPEED ** 2;
    b.restT[i] = still ? b.restT[i] + FIXED_DT : 0;
    if (b.restT[i] < SLEEP_TIME) return;
    b.asleep[i] = 1;
    b.vx[i] = b.vy[i] = b.vz[i] = 0;
    b.wx[i] = b.wy[i] = b.wz[i] = 0;
    r.w0[i] = r.w1[i] = r.w2[i] = r.w3[i] = 0;
  }
}

const ZERO = new Vec3();
const IDENTITY = new Quat();
const P = new Vec3();
const V = new Vec3();
const V2 = new Vec3();
const W = new Vec3();
const INV = new Vec3();
const HALF = new Vec3();
const Q = new Quat();
const M = new Manifold();
const OTHER = new OBB();
const REGION = new AABB();
const FOUND = new IntList(64);
