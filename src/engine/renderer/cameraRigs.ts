import { Matrix4, PerspectiveCamera, Quaternion, Vector3 } from 'three';
import { Quat, Vec3 } from '../core/math';
import { clamp, DEG2RAD, wrapAngle } from '../core/math/scalar';
import { SOLID } from '../physics/staticWorld';
import type { Simulation } from '../simulation';

export const CAMERA_MODES = ['orbit', 'fly', 'follow', 'fpv'] as const;
export type CameraMode = (typeof CAMERA_MODES)[number];

/** What the user did since the last frame. The interface collects it; the rigs only read it. */
export class CameraInput {
  /** Codes of the keys that are held down, as in `KeyboardEvent.code`. */
  readonly keys = new Set<string>();
  /** Movement of the pointer in pixels with the turning and with the shifting button held down. */
  turnX = 0;
  turnY = 0;
  shiftX = 0;
  shiftY = 0;
  /** Notches of the wheel, positive away from the scene. */
  wheel = 0;

  clearMotion(): void {
    this.turnX = this.turnY = this.shiftX = this.shiftY = this.wheel = 0;
  }
}

const TURN = 0.0042;
const FOV = 50;
const FPV_FOV = 88;
/** Room that the following camera keeps around itself. Fits between the drone and whatever it stands on. */
const CAMERA_RADIUS = 0.16;
const MIN_PITCH = -1.5;
const MAX_PITCH = 1.5;

/** Moves one camera in four ways. Angles: yaw is the heading of the view about +Y, pitch is positive when looking down. */
export class CameraRigs {
  readonly camera = new PerspectiveCamera(FOV, 16 / 9, 0.5, 30000);
  mode: CameraMode = 'orbit';
  /** Entity index of the drone that `follow` and `fpv` are attached to, or -1. */
  subject = -1;
  /** Point that the orbit camera looks at. */
  readonly target = new Vec3(0, 20, 0);
  yaw = 0.7;
  pitch = 0.42;
  distance = 420;
  /** Speed of the free flight in m/s. */
  speed = 40;

  private readonly eye = new Vec3();
  private readonly shown = { target: new Vec3(0, 20, 0), yaw: 0.7, pitch: 0.42, distance: 420 };
  private readonly velocity = new Vec3();
  private readonly chase = { yaw: 0, pitch: 0.28, distance: 7, turn: 0, started: false };

  constructor() {
    this.camera.matrixAutoUpdate = true;
  }

  setMode(mode: CameraMode, sim: Simulation): void {
    if (mode === this.mode) return;
    const { camera, shown, eye } = this;
    if (mode === 'fly') {
      eye.set(camera.position.x, camera.position.y, camera.position.z);
      this.readAngles();
      this.velocity.set(0, 0, 0);
    } else if (mode === 'orbit') {
      // Turn about whatever is in the middle of the view.
      this.readAngles();
      eye.set(camera.position.x, camera.position.y, camera.position.z);
      heading(this.yaw, this.pitch, D);
      this.distance = sim.statics.raycast(eye, D, 1500, SOLID) ? Math.max(8, sim.statics.hit.t) : 150;
      this.pitch = clamp(this.pitch, 0.03, MAX_PITCH);
      heading(this.yaw, this.pitch, D);
      this.target.copy(eye).addScaled(D, this.distance);
      this.target.y = Math.max(0, this.target.y);
      shown.target.copy(this.target);
      shown.yaw = this.yaw;
      shown.pitch = this.pitch;
      shown.distance = this.distance;
    } else this.chase.started = false;
    this.mode = mode;
  }

  /** Moves the orbit camera so that it shows a point from a distance. */
  lookAt(x: number, y: number, z: number, distance: number): void {
    this.target.set(x, y, z);
    this.distance = distance;
  }

  /** Puts the orbit camera at once where it would otherwise glide to. */
  snap(): void {
    const { shown } = this;
    shown.target.copy(this.target);
    shown.yaw = this.yaw;
    shown.pitch = this.pitch;
    shown.distance = this.distance;
  }

  /** @returns distance to what the camera is attached to, or Infinity */
  update(dt: number, input: CameraInput, sim: Simulation, alpha: number): number {
    const { camera } = this;
    const attached = this.mode === 'follow' || this.mode === 'fpv';
    if (attached && !this.valid(sim)) this.subject = busiest(sim);
    camera.fov = this.mode === 'fpv' ? FPV_FOV : FOV;
    let focus = Infinity;
    if (attached && this.subject >= 0) focus = this.mode === 'fpv' ? this.ride(sim, alpha) : this.follow(dt, input, sim, alpha);
    else if (this.mode === 'fly') this.fly(dt, input);
    else this.orbit(dt, input);
    input.clearMotion();
    camera.updateMatrixWorld();
    return focus;
  }

  /** The place the user is looking at: the centre of the orbit, or some way ahead of the camera. */
  focus(out: Vec3): Vec3 {
    if (this.mode === 'orbit') return out.copy(this.shown.target);
    const { position } = this.camera;
    this.camera.getWorldDirection(F);
    const ahead = this.mode === 'fly' ? 60 : 8;
    return out.set(position.x + F.x * ahead, position.y + F.y * ahead, position.z + F.z * ahead);
  }

  private valid(sim: Simulation): boolean {
    return this.subject >= 0 && sim.c.nav.present[this.subject] === 1;
  }

  private readAngles(): void {
    this.camera.getWorldDirection(F);
    this.yaw = Math.atan2(F.x, F.z);
    this.pitch = Math.asin(clamp(-F.y, -1, 1));
  }

  private orbit(dt: number, input: CameraInput): void {
    const { shown, target } = this;
    this.yaw = wrapAngle(this.yaw - input.turnX * TURN);
    this.pitch = clamp(this.pitch + input.turnY * TURN, 0.03, MAX_PITCH);
    this.distance = clamp(this.distance * Math.exp(input.wheel * 0.16), 4, 3000);
    const reach = (this.distance * 2 * Math.tan((FOV / 2) * DEG2RAD)) / 900;
    const keys = 700 * dt;
    const right = input.shiftX - keys * (held(input, 'ArrowRight') - held(input, 'ArrowLeft'));
    const ahead = input.shiftY + keys * (held(input, 'ArrowUp') - held(input, 'ArrowDown'));
    const s = Math.sin(this.yaw);
    const c = Math.cos(this.yaw);
    // The right of the view is (−cos, 0, sin) for a heading (sin, 0, cos).
    target.x += (right * c + ahead * s) * reach;
    target.z += (-right * s + ahead * c) * reach;
    target.x = clamp(target.x, -1500, 1500);
    target.z = clamp(target.z, -1500, 1500);

    const k = 1 - Math.exp(-14 * dt);
    shown.target.lerpVectors(shown.target, target, k);
    shown.yaw += wrapAngle(this.yaw - shown.yaw) * k;
    shown.pitch += (this.pitch - shown.pitch) * k;
    shown.distance *= Math.pow(this.distance / shown.distance, k);
    heading(shown.yaw, shown.pitch, D);
    E.copy(shown.target).addScaled(D, -shown.distance);
    E.y = Math.max(E.y, 0.8);
    this.place(E, shown.yaw, shown.pitch);
  }

  private fly(dt: number, input: CameraInput): void {
    this.yaw = wrapAngle(this.yaw - input.turnX * TURN * 0.7);
    this.pitch = clamp(this.pitch + input.turnY * TURN * 0.7, MIN_PITCH, MAX_PITCH);
    this.speed = clamp(this.speed * Math.exp(-input.wheel * 0.15), 2, 400);
    heading(this.yaw, this.pitch, D);
    const ahead = held(input, 'KeyW') - held(input, 'KeyS');
    const right = held(input, 'KeyD') - held(input, 'KeyA');
    const up = held(input, 'KeyE') - held(input, 'KeyQ');
    V.set(D.x * ahead - Math.cos(this.yaw) * right, D.y * ahead + up, D.z * ahead + Math.sin(this.yaw) * right);
    const fast = held(input, 'ShiftLeft') + held(input, 'ShiftRight') > 0 ? 4 : 1;
    if (V.lengthSq() > 1) V.normalize();
    V.scale(this.speed * fast);
    this.velocity.lerpVectors(this.velocity, V, 1 - Math.exp(-9 * dt));
    this.eye.addScaled(this.velocity, dt);
    this.eye.y = clamp(this.eye.y, 0.5, 2500);
    this.eye.x = clamp(this.eye.x, -4000, 4000);
    this.eye.z = clamp(this.eye.z, -4000, 4000);
    this.place(this.eye, this.yaw, this.pitch);
  }

  /** Behind the drone, turning with its course. Moves closer where a wall is in the way. */
  private follow(dt: number, input: CameraInput, sim: Simulation, alpha: number): number {
    const { chase: c } = this;
    const { control, body } = sim.c;
    const i = this.subject;
    sim.history.sample(i, alpha, P, Q);
    const fast = Math.hypot(body.vx[i], body.vz[i]);
    const course = fast > 1.5 ? Math.atan2(body.vx[i], body.vz[i]) : control.yaw[i];
    if (!c.started) {
      c.started = true;
      c.yaw = course;
      c.turn = 0;
    }
    c.yaw += wrapAngle(course - c.yaw) * (1 - Math.exp(-1.8 * dt));
    c.turn = wrapAngle(c.turn - input.turnX * TURN);
    c.pitch = clamp(c.pitch + input.turnY * TURN, -0.6, MAX_PITCH);
    c.distance = clamp(c.distance * Math.exp(input.wheel * 0.14), 1.8, 120);
    const yaw = c.yaw + c.turn;
    heading(yaw, c.pitch, D);
    // A little higher than straight behind.
    D.negate();
    D.y += 0.12;
    D.scale(c.distance);
    // A ball rather than a ray: along a wall a ray would leave no room for the near plane.
    const free = sim.statics.sweepSphere(P, D, CAMERA_RADIUS, SOLID) ? sim.statics.hit.t : 1;
    E.copy(P).addScaled(D, free);
    const d = D.length() * free;
    // The drone stays a little below the middle of the picture.
    const pitch = Math.atan2(E.y - P.y - 0.02 * d, Math.max(0.1, Math.hypot(E.x - P.x, E.z - P.z)));
    this.place(E, yaw, pitch);
    return Math.max(0.6, d - 1.2);
  }

  /** In the nose of the drone, with its attitude. */
  private ride(sim: Simulation, alpha: number): number {
    sim.history.sample(this.subject, alpha, P, Q);
    Q.rotate(NOSE, D);
    P.add(D);
    // The camera looks along its own −Z, the drone along +Z; the mount looks down by 12°.
    BODY.set(Q.x, Q.y, Q.z, Q.w).multiply(MOUNT);
    this.camera.position.set(P.x, P.y, P.z);
    this.camera.quaternion.copy(BODY);
    return 1.2;
  }

  private place(at: Vec3, yaw: number, pitch: number): void {
    const { camera } = this;
    heading(yaw, pitch, D);
    // Built from the angles rather than by looking at a point, so that it also works straight up and down.
    X.set(-Math.cos(yaw), 0, Math.sin(yaw));
    Z.set(-D.x, -D.y, -D.z);
    Y.crossVectors(Z, X);
    camera.position.set(at.x, at.y, at.z);
    camera.quaternion.setFromRotationMatrix(M.makeBasis(X, Y, Z));
  }
}

function held(input: CameraInput, code: string): number {
  return input.keys.has(code) ? 1 : 0;
}

function heading(yaw: number, pitch: number, out: Vec3): Vec3 {
  const c = Math.cos(pitch);
  return out.set(Math.sin(yaw) * c, -Math.sin(pitch), Math.cos(yaw) * c);
}

/** The first drone that is on its way, or any other. */
function busiest(sim: Simulation): number {
  const { indices, count } = sim.drones.refresh();
  let best = -1;
  for (let k = 0; k < count; k++) {
    const i = indices[k];
    const { body } = sim.c;
    if (best < 0 || Math.hypot(body.vx[i], body.vy[i], body.vz[i]) > 3) best = i;
    if (best === i && k > 0) break;
  }
  return best;
}

const P = new Vec3();
const D = new Vec3();
const E = new Vec3();
const V = new Vec3();
const Q = new Quat();
const NOSE = new Vec3(0, 0.02, 0.36);
const F = new Vector3();
const X = new Vector3();
const Y = new Vector3();
const Z = new Vector3();
const M = new Matrix4();
const BODY = new Quaternion();
const MOUNT = new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), Math.PI).multiply(new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), -12 * DEG2RAD));
