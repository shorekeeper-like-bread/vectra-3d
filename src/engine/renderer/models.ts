import type { BufferGeometry } from 'three';
import { DRONE } from '../physics/droneSpec';
import type { VehicleSpec } from '../physics/vehiclePhysics';
import { MeshKit, Part } from './meshKit';

const RUBBER = { color: [0.03, 0.03, 0.032], roughness: 0.9 } as const;
const RIM = { color: [0.5, 0.51, 0.53], roughness: 0.35 } as const;
const TRIM = { color: [0.045, 0.047, 0.05], roughness: 0.6 } as const;
const PAINT = { color: [1, 1, 1], part: Part.PAINT, roughness: 0.3 } as const;
const GLASS = { color: [0.03, 0.04, 0.05], part: Part.GLASS, roughness: 0.08 } as const;
const HEAD = { color: [1, 1, 1], part: Part.HEADLIGHT, roughness: 0.2 } as const;
const TAIL = { color: [0.5, 0.02, 0.015], part: Part.TAILLIGHT, roughness: 0.3 } as const;

/** Where the lamps of a vehicle are, for the glow around them: half their distance, height. */
export interface VehicleLamps {
  readonly x: number;
  readonly head: number;
  readonly tail: number;
}

export const VEHICLE_LAMPS: readonly VehicleLamps[] = [
  { x: 0.68, head: 0.66, tail: 0.82 },
  { x: 0.73, head: 0.78, tail: 0.98 },
  { x: 0.8, head: 0.8, tail: 0.95 },
  { x: 0.9, head: 0.72, tail: 0.75 },
  { x: 0.84, head: 0.78, tail: 0.9 },
];

/** Vehicle in its own frame: the origin on the ground below its centre, forward +Z. Exactly as long, wide and high as its collider. */
export function vehicleModel(kind: number, s: VehicleSpec): BufferGeometry {
  const kit = new MeshKit();
  const L = s.length / 2;
  const W = s.width / 2;
  const H = s.height;
  const lamps = VEHICLE_LAMPS[kind];
  const radius = kind < 2 ? 0.33 + 0.03 * kind : 0.4;
  const axle = s.wheelbase / 2;
  const sill = radius * 0.75;

  if (kind < 2) {
    // Sedan and SUV: body, bonnet and boot sloping a little, cabin of glass under a painted roof.
    const belt = H * 0.6;
    kit.use(TRIM).hull(W * 0.94, sill * 0.7, sill + 0.05, -L * 0.97, L * 0.97);
    kit.use(PAINT).hull(W, sill, belt * 0.8, -L, L, W * 0.98, -L * 0.985, L * 0.97);
    const rear = kind === 0 ? -L * 0.93 : -L * 0.97;
    kit.hull(W * 0.98, belt * 0.8, belt, rear, L * 0.95, W * 0.9, rear * 0.98, L * 0.36);
    const back = kind === 0 ? -L * 0.72 : -L * 0.95;
    kit.use(GLASS).hull(W * 0.88, belt, H - 0.06, back, L * 0.42, W * 0.7, kind === 0 ? -L * 0.42 : -L * 0.82, L * 0.06);
    kit.use(PAINT).hull(W * 0.72, H - 0.07, H, kind === 0 ? -L * 0.43 : -L * 0.83, L * 0.07, W * 0.66, kind === 0 ? -L * 0.38 : -L * 0.78, L * 0.01);
  } else if (kind === 2) {
    kit.use(TRIM).hull(W * 0.94, sill * 0.7, sill + 0.05, -L * 0.98, L * 0.97);
    kit.use(PAINT).hull(W, sill, H * 0.46, -L, L, W * 0.99, -L, L * 0.93);
    kit.hull(W * 0.99, H * 0.46, H, -L, L * 0.92, W * 0.9, -L * 0.97, L * 0.45);
    kit.use(GLASS);
    kit.face([-W * 0.84, H * 0.5, L * 0.905], [W * 0.84, H * 0.5, L * 0.905], [W * 0.78, H * 0.9, L * 0.56], [-W * 0.78, H * 0.9, L * 0.56]);
    kit.box(0, H * 0.68, L * 0.38, W * 0.965, H * 0.13, L * 0.2);
  } else if (kind === 3) {
    // Truck: a cab in front of a pale box body.
    const cab = L - 1.75;
    kit.use(TRIM).hull(W * 0.6, sill, sill + 0.35, -L * 0.98, L * 0.9);
    kit.use(PAINT).hull(W * 0.98, sill, H * 0.36, cab, L, W * 0.98, cab, L * 0.985);
    kit.hull(W * 0.98, H * 0.36, H * 0.8, cab, L * 0.985, W * 0.9, cab, L * 0.86);
    kit.use(GLASS).face([-W * 0.86, H * 0.42, L * 0.976], [W * 0.86, H * 0.42, L * 0.976], [W * 0.8, H * 0.72, L * 0.892], [-W * 0.8, H * 0.72, L * 0.892]);
    kit.box(0, H * 0.53, cab + 0.85, W * 0.965, H * 0.1, 0.5);
    kit.use({ color: [0.72, 0.72, 0.7], roughness: 0.5 }).hull(W, sill + 0.4, H, -L, cab - 0.12);
    kit.use({ color: [1, 1, 1], part: Part.PAINT, roughness: 0.5 }).box(0, H * 0.45, (cab - 0.12 - L) / 2, W + 0.006, 0.16, (L + cab - 0.12) / 2 - 0.1);
  } else {
    // Shuttle: a rounded cabin with a continuous band of glass.
    kit.use(TRIM).hull(W * 0.95, sill * 0.7, sill + 0.08, -L * 0.98, L * 0.98);
    kit.use(PAINT).hull(W, sill, H * 0.42, -L, L, W, -L * 0.99, L * 0.99);
    kit.use(GLASS).hull(W * 0.985, H * 0.42, H * 0.8, -L * 0.98, L * 0.98, W * 0.95, -L * 0.95, L * 0.93);
    kit.use(PAINT).hull(W * 0.96, H * 0.8, H, -L * 0.955, L * 0.935, W * 0.82, -L * 0.88, L * 0.84);
    for (const z of [-0.5, 0, 0.5]) kit.box(0, H * 0.61, L * z, W * 0.99, H * 0.19, 0.06);
    kit.use({ color: [1, 0.55, 0.1], part: Part.LAMP }).box(0, H * 0.86, L * 0.9, W * 0.5, 0.09, 0.04);
  }

  for (const [front, z] of [[0, -axle], [1, axle]]) {
    const pivot = [W - 0.12, radius, z] as const;
    const mark = kit.mark;
    const part = front ? Part.FRONT_WHEEL : Part.WHEEL;
    kit.use({ ...RUBBER, part, pivot }).tube([W - 0.24, radius, z], [W - 0.005, radius, z], radius, radius, 14);
    kit.use({ ...RIM, part, pivot }).tube([W - 0.02, radius, z], [W, radius, z], radius * 0.62, radius * 0.55, 5);
    kit.mirrorX(mark);
  }
  const lampMark = kit.mark;
  kit.use(HEAD).box(lamps.x, lamps.head, L * 0.965, 0.17, 0.075, L * 0.036);
  kit.use(TAIL).box(lamps.x, lamps.tail, -L * 0.965, 0.15, 0.085, L * 0.036);
  kit.mirrorX(lampMark);
  return kit.build();
}

/** Two tapered boxes and two pairs of lamps of size 1 × 1 × 1; the instance stretches them. */
export function farVehicleModel(): BufferGeometry {
  const kit = new MeshKit();
  kit.use(PAINT).hull(0.5, 0.12, 0.62, -0.5, 0.5, 0.49, -0.49, 0.48);
  kit.use(GLASS).hull(0.46, 0.62, 0.97, -0.44, 0.3, 0.4, -0.4, 0.12);
  kit.use(PAINT).hull(0.4, 0.97, 1, -0.4, 0.12);
  kit.use(HEAD).box(0, 0.45, 0.488, 0.42, 0.05, 0.012);
  kit.use(TAIL).box(0, 0.5, -0.488, 0.42, 0.05, 0.012);
  return kit.build();
}

const ARM = DRONE.arm;
const CARBON = { color: [0.05, 0.052, 0.058], roughness: 0.45 } as const;

/** Quadrotor with its origin in the centre of mass, forward +Z, left +X. */
export function droneModel(): BufferGeometry {
  const kit = new MeshKit();
  kit.use({ color: [0.82, 0.83, 0.85], roughness: 0.35 }).hull(0.2, -0.05, 0.03, -0.3, 0.34, 0.16, -0.27, 0.28);
  kit.use(CARBON).hull(0.16, 0.03, 0.075, -0.27, 0.24, 0.1, -0.2, 0.14);
  kit.hull(0.15, -0.08, -0.05, -0.24, 0.26, 0.2, -0.28, 0.3);
  kit.use({ color: [1, 1, 1], part: Part.STATUS }).box(0, 0.012, 0, 0.196, 0.008, 0.2);
  kit.use(CARBON);
  for (const [x, z] of [[1, 1], [-1, 1], [-1, -1], [1, -1]]) {
    kit.use(CARBON).tube([x * 0.12, 0.01, z * 0.14], [x * ARM, 0.05, z * ARM], 0.026, 0.02, 6, false);
    kit.tube([x * ARM, 0.02, z * ARM], [x * ARM, 0.12, z * ARM], 0.05, 0.042, 8);
    // Port red, starboard green in front, white behind.
    const color = z < 0 ? ([1, 1, 1] as const) : x > 0 ? ([1, 0.06, 0.04] as const) : ([0.05, 1, 0.25] as const);
    kit.use({ color, part: Part.BEACON }).ball([x * ARM, 0.005, z * ARM], 0.032, 0.024, 0.032, 1);
  }
  // Skids: their feet are exactly at the bottom of the collider.
  const mark = kit.mark;
  kit.use(CARBON).tube([0.14, -0.06, 0.16], [0.24, -0.17, 0.2], 0.012, 0.012, 5, false);
  kit.tube([0.14, -0.06, -0.16], [0.24, -0.17, -0.2], 0.012, 0.012, 5, false);
  kit.tube([0.24, -0.168, -0.3], [0.24, -0.168, 0.3], 0.012, 0.012, 5);
  kit.mirrorX(mark);
  // Camera under the nose, and the parcel.
  kit.use({ color: [0.02, 0.02, 0.025], roughness: 0.15 }).ball([0, -0.075, 0.28], 0.05, 0.05, 0.05, 1);
  kit.use({ color: [0.5, 0.35, 0.2], part: Part.PARCEL, roughness: 0.85 }).box(0, -0.12, 0, 0.13, 0.045, 0.17);
  kit.use({ color: [0.85, 0.8, 0.65], part: Part.PARCEL, roughness: 0.6 }).box(0, -0.12, 0, 0.025, 0.046, 0.171);
  return kit.build();
}

/** Rotor discs as squares; the shader draws the blades on them. */
export function rotorModel(): BufferGeometry {
  const kit = new MeshKit();
  const r = DRONE.rotorRadius;
  [[1, 1], [-1, 1], [-1, -1], [1, -1]].forEach(([x, z], k) => {
    const [cx, cz] = [x * ARM, z * ARM];
    kit.use({ color: [0.06, 0.06, 0.065], part: Part.ROTOR, pivot: [k, cx, cz] });
    kit.face([cx - r, 0.125, cz - r], [cx - r, 0.125, cz + r], [cx + r, 0.125, cz + r], [cx + r, 0.125, cz - r]);
  });
  return kit.build();
}

/** Broken silhouette for distant drones: body, two arms, four lights. */
export function farDroneModel(): BufferGeometry {
  const kit = new MeshKit();
  kit.use({ color: [0.6, 0.61, 0.63], roughness: 0.4 }).hull(0.19, -0.1, 0.07, -0.3, 0.32, 0.12, -0.22, 0.2);
  kit.use(CARBON);
  for (const s of [1, -1]) {
    kit.face([-ARM, 0.05, -s * ARM], [-ARM + 0.06, 0.05, -s * ARM - s * 0.06], [ARM, 0.05, s * ARM], [ARM - 0.06, 0.05, s * ARM + s * 0.06]);
    kit.face([ARM - 0.06, 0.05, s * ARM + s * 0.06], [ARM, 0.05, s * ARM], [-ARM + 0.06, 0.05, -s * ARM - s * 0.06], [-ARM, 0.05, -s * ARM]);
  }
  kit.use({ color: [1, 1, 1], part: Part.STATUS }).box(0, 0.075, 0, 0.1, 0.01, 0.1);
  return kit.build();
}

const BARK = { color: [0.13, 0.095, 0.065], roughness: 0.95 } as const;
const LEAVES = { color: [1, 1, 1], part: Part.PAINT, roughness: 0.8 } as const;
/** Radius of a crown and height of its centre relative to the height of the tree. */
export const CROWN = { radius: 0.3, center: 0.66 } as const;

/** Tree of height 1. The part's pivot holds the centre of the crown, for the shading of the leaves. */
export function treeModel(near: boolean): BufferGeometry {
  const kit = new MeshKit();
  const leaf = { ...LEAVES, pivot: [0, 0.6, 0] } as const;
  const lumps = (phase: number) => ([x, y, z]: Point): number =>
    0.9 + 0.13 * Math.sin(5.1 * x + phase) * Math.sin(4.3 * y + 2 * phase) + 0.11 * Math.sin(6.7 * z + 3 * phase);
  if (near) {
    kit.use(BARK).tube([0, 0, 0], [0.01, 0.42, 0.01], 0.024, 0.014, 6, false);
    kit.tube([0.01, 0.36, 0.01], [0.13, 0.58, 0.04], 0.012, 0.006, 4, false);
    kit.tube([0.01, 0.34, 0.01], [-0.1, 0.56, -0.08], 0.012, 0.006, 4, false);
    kit.use(leaf).ball([0.02, 0.74, 0], 0.22, 0.24, 0.21, 2, lumps(0.4));
    kit.ball([0.14, 0.58, 0.05], 0.17, 0.16, 0.16, 1, lumps(1.7));
    kit.ball([-0.11, 0.56, -0.1], 0.18, 0.16, 0.17, 1, lumps(2.9));
    kit.ball([-0.05, 0.6, 0.14], 0.15, 0.15, 0.15, 1, lumps(4.1));
  } else {
    kit.use(BARK).tube([0, 0, 0], [0, 0.5, 0], 0.022, 0.014, 3, false);
    kit.use(leaf).ball([0, CROWN.center, 0], 0.28, 0.32, 0.27, 1, lumps(0.4));
  }
  return kit.build();
}
type Point = readonly [number, number, number];

export const LAMP_HEIGHT = 7.6;
export const LAMP_REACH = 1.7;

/** Street lamp at the kerb; its arm reaches over the street along +Z. */
export function lampModel(near: boolean): BufferGeometry {
  const kit = new MeshKit();
  const pole = { color: [0.16, 0.17, 0.18], part: Part.METAL, roughness: 0.5 } as const;
  if (near) {
    kit.use(pole).tube([0, 0, 0], [0, 0.9, 0], 0.11, 0.09, 8, false);
    kit.tube([0, 0.9, 0], [0, LAMP_HEIGHT - 0.4, 0], 0.075, 0.05, 6, false);
    kit.tube([0, LAMP_HEIGHT - 0.42, 0], [0, LAMP_HEIGHT, 0.9], 0.05, 0.04, 6, false);
    kit.hull(0.14, LAMP_HEIGHT - 0.02, LAMP_HEIGHT + 0.09, 0.8, LAMP_REACH + 0.25, 0.09, 0.85, LAMP_REACH + 0.15);
    kit.use({ color: [1, 0.85, 0.65], part: Part.LAMP }).hull(0.11, LAMP_HEIGHT - 0.05, LAMP_HEIGHT - 0.021, 1.1, LAMP_REACH + 0.2);
  } else {
    kit.use(pole).tube([0, 0, 0], [0, LAMP_HEIGHT, 0], 0.07, 0.05, 3, false);
    kit.use({ color: [1, 0.85, 0.65], part: Part.LAMP }).hull(0.12, LAMP_HEIGHT - 0.05, LAMP_HEIGHT + 0.07, 0.2, LAMP_REACH + 0.25);
  }
  return kit.build();
}

/** Heights of the three lenses of a signal, from red to green, and how far its head hangs over the street. */
export const SIGNAL_LENSES = [5.95, 5.6, 5.25] as const;
export const SIGNAL_REACH = 3.2;

/** Signal at the right kerb, its arm towards the middle of the street (+X, left of the traffic), facing traffic that comes along +Z. */
export function signalModel(): BufferGeometry {
  const kit = new MeshKit();
  kit.use({ color: [0.2, 0.21, 0.22], part: Part.METAL, roughness: 0.5 }).tube([0, 0, 0], [0, 6.2, 0], 0.1, 0.07, 7, false);
  kit.tube([0, 6.05, 0], [SIGNAL_REACH, 6.2, 0], 0.06, 0.04, 5);
  for (const [x, low] of [[SIGNAL_REACH, 0], [0.02, 2.5]]) {
    kit.use({ color: [0.025, 0.027, 0.03], roughness: 0.7 }).box(x, SIGNAL_LENSES[1] - low, -0.16, 0.2, 0.56, 0.12);
    ([Part.RED, Part.YELLOW, Part.GREEN] as const).forEach((part, k) => {
      const color = ([[1, 0.05, 0.03], [1, 0.55, 0.03], [0.03, 1, 0.4]] as const)[k];
      kit.use({ color, part, roughness: 0.3 }).tube([x, SIGNAL_LENSES[k] - low, -0.28], [x, SIGNAL_LENSES[k] - low, -0.3], 0.125, 0.115, 10);
    });
  }
  return kit.build();
}
