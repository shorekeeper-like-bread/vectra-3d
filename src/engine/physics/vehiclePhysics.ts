import { clamp } from '../core/math/scalar';

export interface VehicleSpec {
  readonly name: string;
  readonly length: number;
  readonly width: number;
  readonly height: number;
  readonly wheelbase: number;
  /** Largest steering angle in radians. */
  readonly maxSteer: number;
  /** IDM: maximum acceleration and comfortable braking in m/s². */
  readonly accel: number;
  readonly brake: number;
  /** IDM: desired time headway in seconds. */
  readonly headway: number;
  /** Share of the fleet. */
  readonly share: number;
}

export const VEHICLES: readonly VehicleSpec[] = [
  { name: 'Sedan', length: 4.6, width: 1.85, height: 1.45, wheelbase: 2.75, maxSteer: 0.62, accel: 2.2, brake: 2.6, headway: 1.1, share: 0.46 },
  { name: 'SUV', length: 4.8, width: 1.95, height: 1.75, wheelbase: 2.85, maxSteer: 0.62, accel: 2.0, brake: 2.6, headway: 1.15, share: 0.26 },
  { name: 'Van', length: 5.6, width: 2.1, height: 2.3, wheelbase: 3.4, maxSteer: 0.64, accel: 1.7, brake: 2.4, headway: 1.2, share: 0.14 },
  { name: 'Truck', length: 6.6, width: 2.3, height: 3.1, wheelbase: 3.7, maxSteer: 0.68, accel: 1.3, brake: 2.2, headway: 1.4, share: 0.07 },
  { name: 'Shuttle', length: 7, width: 2.2, height: 2.9, wheelbase: 3.9, maxSteer: 0.7, accel: 1.2, brake: 2.2, headway: 1.4, share: 0.07 },
];

/**
 * Envelope of the fleet with 0.2 m of tracking tolerance on each side, used to find out which paths through a junction
 * are in each other's way. `rear` is the distance from the vehicle centre to the rear axle.
 */
export const DESIGN_VEHICLE = { halfLength: 3.7, halfWidth: 1.35, rear: 1.95 } as const;

/** Gap kept at standstill, metres. */
export const MIN_GAP = 2;
/** Hardest braking available, m/s². */
export const MAX_BRAKE = 8.5;
/** Fastest the front wheels turn, rad/s. */
const STEER_RATE = 1.2;

/** IDM on a free road, with the Treiber–Kesting branch that eases off instead of slamming the brakes above `v0`. */
export function idmFree(v: number, v0: number, spec: VehicleSpec): number {
  if (v0 <= 0.01) return -spec.brake;
  if (v <= v0) {
    const r = v / v0;
    return spec.accel * (1 - r * r * r * r);
  }
  const r = v0 / v;
  return -spec.brake * (1 - Math.pow(r, (4 * spec.accel) / spec.brake));
}

/** IDM interaction with a leader at bumper distance `gap` driving at `lead`. Large and negative when too close. */
export function idmFollow(v: number, lead: number, gap: number, spec: VehicleSpec): number {
  const wanted = MIN_GAP + Math.max(0, v * spec.headway + (v * (v - lead)) / (2 * Math.sqrt(spec.accel * spec.brake)));
  const z = wanted / Math.max(gap, 0.05);
  return Math.max(-MAX_BRAKE, spec.accel * (1 - z * z));
}

/**
 * Highest speed from which a stop behind the leader is still possible with 80 % of the brakes even if the leader uses all
 * of them (Gipps' condition with a reaction time of one tick).
 */
export function safeSpeed(lead: number, gap: number, dt: number): number {
  const b = MAX_BRAKE * 0.8;
  return -b * dt + Math.sqrt(b * b * dt * dt + 0.8 * lead * lead + 2 * b * Math.max(gap, 0));
}

/** MOBIL incentive: own gain plus politeness times what the two followers gain or lose. */
export function mobilGain(own: number, ownNew: number, newFollower: number, newFollowerNew: number, oldFollower: number, oldFollowerNew: number): number {
  return ownNew - own + 0.2 * (newFollowerNew - newFollower + oldFollowerNew - oldFollower);
}

/** Pose of a vehicle and where it is relative to the path it follows. Advanced in place by `driveBicycle`. */
export class VehiclePose {
  x = 0;
  z = 0;
  yaw = 0;
  /** Steering angle, left positive. */
  steer = 0;
  v = 0;
  /** Lateral offset of the centre from the path (left positive) and heading of the body relative to its tangent. */
  offset = 0;
  heading = 0;
}

/**
 * One step of the kinematic bicycle about the vehicle centre. The centre moves along `yaw + slip` and the front wheels
 * set the slip (tan slip = ½ tan steer), so the driver aims that course along the tangent of the path, minus a
 * correction that closes the lateral offset over `reach` metres. The rear axle then follows by itself, cutting the
 * corner as real vehicles do. Steering angle and rate are limited: a vehicle only goes where its geometry lets it.
 */
export function driveBicycle(pose: VehiclePose, spec: VehicleSpec, dt: number): void {
  const reach = clamp(1.4 + 0.35 * pose.v, 1.8, 6);
  const wanted = clamp(-pose.heading - Math.atan(pose.offset / reach), -0.6, 0.6);
  const turn = clamp(Math.atan(2 * Math.tan(wanted)), -spec.maxSteer, spec.maxSteer) - pose.steer;
  pose.steer += clamp(turn, -STEER_RATE * dt, STEER_RATE * dt);

  const slip = Math.atan(0.5 * Math.tan(pose.steer));
  const rate = (2 * pose.v * Math.sin(slip)) / spec.wheelbase;
  const course = pose.yaw + slip + 0.5 * rate * dt;
  pose.x += pose.v * Math.sin(course) * dt;
  pose.z += pose.v * Math.cos(course) * dt;
  pose.yaw += rate * dt;
}
