import type { Components } from '../components';
import { FIXED_DT } from '../core/loop';
import { clamp, DEG2RAD, lowPassAlpha, wrapAngle } from '../core/math/scalar';
import { Quat } from '../core/math/quat';
import { Vec3 } from '../core/math/vec3';
import { DRONE, GRAVITY, MAX_THRUST, ROTOR_MAX_THRUST } from './droneSpec';

/** Ticks of the inner loop and of the rigid-body solver per simulation tick. */
export const SUBSTEPS = 4;
export const SUB_DT = FIXED_DT / SUBSTEPS;

export const ControlMode = {
  OFF: 0,
  FLY: 1,
  /** Touched down with the rotors still turning: levels out while the lift fades and the landing gear takes the weight. */
  SETTLE: 2,
} as const;
export const Saturation = { TILT: 1, THRUST: 2, ROLL_PITCH: 4, YAW: 8 } as const;

export interface DroneGains {
  posP: number;
  velP: number;
  velI: number;
  velD: number;
  attP: number;
  rateP: number;
  rateI: number;
  rateD: number;
}

export const DEFAULT_GAINS: Readonly<DroneGains> = {
  posP: 1.1, velP: 2.6, velI: 1.1, velD: 0.12,
  attP: 7, rateP: 18, rateI: 14, rateD: 0.25,
};

export const GAIN_KEYS = Object.keys(DEFAULT_GAINS) as readonly (keyof DroneGains)[];

const MAX_TILT = 45 * DEG2RAD;
const TAN_TILT = Math.tan(MAX_TILT);
const MAX_ROLL_PITCH_RATE = 5;
const MAX_YAW_RATE = 1.5;
const YAW_SLEW = 1.2;
/** Yaw is driven by rotor drag alone and has a tenth of the roll authority, so it runs on softer gains. */
const YAW_ATT_SCALE = 0.35;
const YAW_RATE_SCALE = 0.25;
const VEL_INTEGRAL_LIMIT = 8;
const RATE_INTEGRAL_LIMIT = 80;
const YAW_INTEGRAL_LIMIT = 2;
const D_TAU_OUTER = 0.08;
const D_TAU_INNER = 0.012;
const D_ALPHA_OUTER = lowPassAlpha(FIXED_DT, D_TAU_OUTER);
const D_ALPHA_INNER = lowPassAlpha(SUB_DT, D_TAU_INNER);
/** Rotors never stop in flight: below this thrust they could not spin up again quickly enough. */
const IDLE_THRUST = 0.6;
const POSITION_BRAKE = 3;
/** Per tick: how the horizontal force, and with it the tilt, and the lift shrink while a drone settles. */
const SETTLE_LEVEL = 0.95;
const SETTLE_FADE = 0.985;
/** Set-points further away than this are not places in the simulated world. */
const MAX_RANGE = 1e5;

/** Speed that still allows stopping within distance `e`: linear close to the goal, √(2ad) further away, C¹ in between. */
export function approachSpeed(e: number, gain: number, brake: number): number {
  const linear = brake / (gain * gain);
  return e <= linear ? gain * e : Math.sqrt(2 * brake * (e - 0.5 * linear));
}

/**
 * Cascaded flight controller. The outer loop (velocity PID, once per tick) turns a velocity error into a force vector,
 * i.e. a thrust and an attitude. The inner loop (attitude P, rate PID, every sub-step) turns the attitude error into four
 * rotor speeds. It only ever commands rotors: nothing here moves a drone.
 */
export class DroneController {
  constructor(private readonly c: Components) {}

  setGains(i: number, g: Readonly<DroneGains>): void {
    for (const k of GAIN_KEYS) this.c.control[k][i] = g[k];
  }

  /** Clears the memory of both loops and takes the current heading as reference. Call when the motors start. */
  reset(i: number): void {
    const { control: c, body: b, transform: t } = this.c;
    c.ivx[i] = c.ivy[i] = c.ivz[i] = 0;
    c.iwx[i] = c.iwy[i] = c.iwz[i] = 0;
    c.fvx[i] = b.vx[i];
    c.fvy[i] = b.vy[i];
    c.fvz[i] = b.vz[i];
    c.fwx[i] = b.wx[i];
    c.fwy[i] = b.wy[i];
    c.fwz[i] = b.wz[i];
    Q.set(t.qx[i], t.qy[i], t.qz[i], t.qw[i]).toRollPitchYaw(E);
    c.yaw[i] = c.yawT[i] = E.z;
    c.saturated[i] = 0;
  }

  /** Position loop: velocity reference towards the set-point, limited so that the drone can always stop in time. */
  positionToVelocity(i: number, maxHorizontal: number, maxUp: number, maxDown: number): void {
    const { control: c, transform: t } = this.c;
    const ex = c.tx[i] - t.px[i];
    const ey = c.ty[i] - t.py[i];
    const ez = c.tz[i] - t.pz[i];
    const gain = c.posP[i];
    const eh = Math.sqrt(ex * ex + ez * ez);
    // Written so that NaN fails as well: a broken set-point means "stay", it must never reach the integrators.
    if (!(eh + Math.abs(ey) < MAX_RANGE)) {
      c.rvx[i] = c.rvy[i] = c.rvz[i] = 0;
      return;
    }
    const k = eh > 1e-9 ? Math.min(approachSpeed(eh, gain, POSITION_BRAKE), maxHorizontal) / eh : 0;
    c.rvx[i] = ex * k;
    c.rvz[i] = ez * k;
    const up = Math.min(approachSpeed(Math.abs(ey), gain, POSITION_BRAKE), ey > 0 ? maxUp : maxDown);
    c.rvy[i] = ey > 0 ? up : -up;
  }

  /** Force vector → attitude reference. The force comes from the velocity PID, or fades away while the drone settles. */
  outer(i: number): void {
    const { control: c } = this.c;
    if (c.mode[i] === ControlMode.OFF) return;
    if (c.mode[i] === ControlMode.FLY) this.velocityToForce(i);
    else {
      c.fx[i] *= SETTLE_LEVEL;
      c.fy[i] *= SETTLE_FADE;
      c.fz[i] *= SETTLE_LEVEL;
    }
    // Shortest rotation of "up" onto the force direction, after turning to the slewed heading.
    if (Math.abs(c.yawT[i]) < MAX_RANGE) {
      c.yaw[i] = wrapAngle(c.yaw[i] + clamp(wrapAngle(c.yawT[i] - c.yaw[i]), -YAW_SLEW * FIXED_DT, YAW_SLEW * FIXED_DT));
    }
    U.x = c.fx[i];
    U.y = c.fy[i];
    U.z = c.fz[i];
    Q.setFromTo(UP, U.normalize());
    YAW.setYaw(c.yaw[i]);
    Q.multiplyQuats(Q, YAW);
    c.rqx[i] = Q.x;
    c.rqy[i] = Q.y;
    c.rqz[i] = Q.z;
    c.rqw[i] = Q.w;
  }

  private velocityToForce(i: number): void {
    const { control: c, body: b } = this.c;
    const evx = c.rvx[i] - b.vx[i];
    const evy = c.rvy[i] - b.vy[i];
    const evz = c.rvz[i] - b.vz[i];
    // Derivative on the filtered measurement: set-point jumps must not kick the attitude.
    const dx = b.vx[i] - c.fvx[i];
    const dy = b.vy[i] - c.fvy[i];
    const dz = b.vz[i] - c.fvz[i];
    c.fvx[i] += dx * D_ALPHA_OUTER;
    c.fvy[i] += dy * D_ALPHA_OUTER;
    c.fvz[i] += dz * D_ALPHA_OUTER;
    const kp = c.velP[i];
    const kd = c.velD[i] / D_TAU_OUTER;
    const m = DRONE.mass;
    let fx = m * (kp * evx + c.ivx[i] - kd * dx);
    let fz = m * (kp * evz + c.ivz[i] - kd * dz);
    const wanted = m * (kp * evy + c.ivy[i] - kd * dy + GRAVITY);

    // Height has priority: the vertical part is met first, what is left of thrust and tilt goes sideways.
    const fy = clamp(wanted, 0.25 * m * GRAVITY, 0.9 * MAX_THRUST);
    const limit = Math.min(fy * TAN_TILT, Math.sqrt(0.92 * MAX_THRUST * (0.92 * MAX_THRUST) - fy * fy));
    const fh = Math.sqrt(fx * fx + fz * fz);
    let saturated = 0;
    if (fh > limit) {
      fx *= limit / fh;
      fz *= limit / fh;
      saturated |= Saturation.TILT;
    }
    if (fy !== wanted) saturated |= Saturation.THRUST;

    // Conditional anti-windup: a saturated axis may only integrate back towards its range.
    const ki = c.velI[i] * FIXED_DT;
    if ((saturated & Saturation.TILT) === 0 || evx * fx + evz * fz < 0) {
      const ix = c.ivx[i] + ki * evx;
      const iz = c.ivz[i] + ki * evz;
      const n = Math.sqrt(ix * ix + iz * iz);
      const s = n > VEL_INTEGRAL_LIMIT ? VEL_INTEGRAL_LIMIT / n : 1;
      c.ivx[i] = ix * s;
      c.ivz[i] = iz * s;
    }
    if ((saturated & Saturation.THRUST) === 0 || evy * (wanted - fy) < 0) {
      c.ivy[i] = clamp(c.ivy[i] + ki * evy, -VEL_INTEGRAL_LIMIT, VEL_INTEGRAL_LIMIT);
    }
    c.saturated[i] = saturated;
    c.fx[i] = fx;
    c.fy[i] = fy;
    c.fz[i] = fz;
  }

  /** Attitude P and rate PID → torque and thrust → rotor speed commands. */
  inner(i: number): void {
    const { control: c, body: b, transform: t, rotor: r } = this.c;
    if (c.mode[i] === ControlMode.OFF) {
      r.c0[i] = r.c1[i] = r.c2[i] = r.c3[i] = 0;
      return;
    }
    Q.set(t.qx[i], t.qy[i], t.qz[i], t.qw[i]);
    REF.set(c.rqx[i], c.rqy[i], c.rqz[i], c.rqw[i]);
    Q.errorTo(REF, E);
    const wx = b.wx[i];
    const wy = b.wy[i];
    const wz = b.wz[i];
    const kA = c.attP[i];
    const ex = clamp(kA * E.x, -MAX_ROLL_PITCH_RATE, MAX_ROLL_PITCH_RATE) - wx;
    const ey = clamp(kA * YAW_ATT_SCALE * E.y, -MAX_YAW_RATE, MAX_YAW_RATE) - wy;
    const ez = clamp(kA * E.z, -MAX_ROLL_PITCH_RATE, MAX_ROLL_PITCH_RATE) - wz;
    const dx = wx - c.fwx[i];
    const dy = wy - c.fwy[i];
    const dz = wz - c.fwz[i];
    c.fwx[i] += dx * D_ALPHA_INNER;
    c.fwy[i] += dy * D_ALPHA_INNER;
    c.fwz[i] += dz * D_ALPHA_INNER;
    const kp = c.rateP[i];
    const kd = c.rateD[i] / D_TAU_INNER;
    const I = DRONE.inertia;
    const tx = I.x * (kp * ex + c.iwx[i] - kd * dx) + (I.z - I.y) * wy * wz;
    const ty = I.y * (YAW_RATE_SCALE * (kp * ey - kd * dy) + c.iwy[i]) + (I.x - I.z) * wz * wx;
    const tz = I.z * (kp * ez + c.iwz[i] - kd * dz) + (I.y - I.x) * wx * wy;

    // Thrust: the commanded force seen along the current rotor axis.
    Q.rotate(UP, U);
    const thrust = Math.max(0, c.fx[i] * U.x + c.fy[i] * U.y + c.fz[i] * U.z);

    // Mixer. Roll and pitch come first, then thrust, then yaw: losing heading is harmless, losing attitude is a crash.
    const a = 0.25 / DRONE.arm;
    let r0 = (-tx + tz) * a;
    let r1 = (-tx - tz) * a;
    let r2 = (tx - tz) * a;
    let r3 = (tx + tz) * a;
    let saturated = c.saturated[i] & (Saturation.TILT | Saturation.THRUST);
    const range = ROTOR_MAX_THRUST - IDLE_THRUST;
    let lo = Math.min(r0, r1, r2, r3);
    let hi = Math.max(r0, r1, r2, r3);
    if (hi - lo > range) {
      const s = range / (hi - lo);
      r0 *= s;
      r1 *= s;
      r2 *= s;
      r3 *= s;
      lo *= s;
      hi *= s;
      saturated |= Saturation.ROLL_PITCH;
    }
    const base = clamp(thrust * 0.25, IDLE_THRUST - lo, ROTOR_MAX_THRUST - hi);
    r0 += base;
    r1 += base;
    r2 += base;
    r3 += base;
    // Rotors 0 and 2 gain what 1 and 3 lose; the smallest margin among the four limits yaw.
    const y = (ty * 0.25) / DRONE.kappa;
    const up = y > 0 ? Math.min(ROTOR_MAX_THRUST - Math.max(r0, r2), Math.min(r1, r3) - IDLE_THRUST) : 0;
    const down = y < 0 ? Math.min(ROTOR_MAX_THRUST - Math.max(r1, r3), Math.min(r0, r2) - IDLE_THRUST) : 0;
    const yaw = clamp(y, -Math.max(0, down), Math.max(0, up));
    if (yaw !== y) saturated |= Saturation.YAW;
    c.saturated[i] = saturated;
    r.c0[i] = Math.sqrt((r0 + yaw) / DRONE.kf);
    r.c1[i] = Math.sqrt((r1 - yaw) / DRONE.kf);
    r.c2[i] = Math.sqrt((r2 + yaw) / DRONE.kf);
    r.c3[i] = Math.sqrt((r3 - yaw) / DRONE.kf);

    const ki = c.rateI[i] * SUB_DT;
    const free = (saturated & Saturation.ROLL_PITCH) === 0;
    if (free || ex * tx < 0) c.iwx[i] = clamp(c.iwx[i] + ki * ex, -RATE_INTEGRAL_LIMIT, RATE_INTEGRAL_LIMIT);
    if (free || ez * tz < 0) c.iwz[i] = clamp(c.iwz[i] + ki * ez, -RATE_INTEGRAL_LIMIT, RATE_INTEGRAL_LIMIT);
    if ((saturated & Saturation.YAW) === 0 || ey * ty < 0) {
      c.iwy[i] = clamp(c.iwy[i] + YAW_RATE_SCALE * ki * ey, -YAW_INTEGRAL_LIMIT, YAW_INTEGRAL_LIMIT);
    }
  }
}

const UP = new Vec3(0, 1, 0);
const U = new Vec3();
const E = new Vec3();
const Q = new Quat();
const REF = new Quat();
const YAW = new Quat();
