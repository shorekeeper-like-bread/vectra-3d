import { TAU } from '../core/math/scalar';
import { Vec3 } from '../core/math/vec3';

export const GRAVITY = 9.81;
export const AIR_DENSITY = 1.225;

/**
 * Delivery quadrotor in X configuration. Rotors: 0 front-left, 1 front-right, 2 rear-right, 3 rear-left; their reaction
 * torques about body +Y alternate + − + −.
 */
export const DRONE = {
  mass: 9.5,
  inertia: new Vec3(0.42, 0.78, 0.42),
  half: new Vec3(0.85, 0.18, 0.85),
  /** Rotor offset from the centre along body X and along body Z. */
  arm: 0.75 * Math.SQRT1_2,
  rotorRadius: 0.38,
  /** Thrust coefficient in N s²: F = kf ω². */
  kf: 2.076e-4,
  /** Yaw torque per newton of thrust in metres: km / kf. */
  kappa: 0.022,
  maxSpeed: (5200 * TAU) / 60,
  motorTau: 0.035,
  /** Drag area Cd·A per body axis in m². */
  dragArea: new Vec3(0.28, 0.55, 0.28),
  angularDrag1: 0.02,
  angularDrag2: 0.05,
  friction: 0.55,
  restitution: 0.15,
  /** Battery capacity in joules and electrical power at hover in watts, avionics excluded. */
  battery: 840e3,
  hoverPower: 690,
  avionicsPower: 25,
} as const;

/** Largest thrust of one rotor and of all four, in newtons. */
export const ROTOR_MAX_THRUST = DRONE.kf * DRONE.maxSpeed * DRONE.maxSpeed;
export const MAX_THRUST = 4 * ROTOR_MAX_THRUST;
/** Rotor speed at hover in rad/s. */
export const HOVER_SPEED = Math.sqrt((DRONE.mass * GRAVITY) / (4 * DRONE.kf));
