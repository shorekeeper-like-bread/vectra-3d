import type { PerspectiveCamera } from 'three';
import { Vec3 } from '../engine/core/math';
import type { Ray, ReadonlyVec3 } from '../engine/core/math';
import { wrapAngle } from '../engine/core/math/scalar';
import type { Materials } from '../engine/renderer/materials';
import type { Rgba } from '../engine/renderer/overlay';
import { LineShapes } from '../engine/renderer/overlay';
import type { Stage } from '../engine/renderer/stage';
import { pixelSize, project } from './picking';

export const GIZMO_MODES = ['translate', 'rotate', 'scale'] as const;
export type GizmoMode = (typeof GIZMO_MODES)[number];

/** A box standing on (x, y, z), turned about the vertical. */
export interface Pose {
  x: number;
  y: number;
  z: number;
  yaw: number;
  w: number;
  h: number;
  d: number;
}

export type Handle = 'x' | 'y' | 'z' | 'xz' | 'xy' | 'yz' | 'yaw' | 'w' | 'h' | 'd' | 'all';

/** Grid in metres and step of the heading in radians; 0 switches snapping off. */
export interface Snap {
  readonly grid: number;
  readonly angle: number;
}

export interface Limits {
  readonly footprint: number;
  readonly height: number;
}

/** Length of an arm, distance of a plane handle from the centre, its size, and radius of the ring, in pixels. */
const ARM = 92;
const PLANE = 30;
const PLANE_SIZE = 18;
const RING = 78;
const RING_STEPS = 48;
/** Distance in pixels at which the pointer catches a handle. */
const CATCH = 9;
/** A plane seen at a smaller sine than this from its edge, or an axis seen this much from its end, cannot be dragged with any precision. */
const EDGE_ON = 0.1;

const RED: Rgba = [1, 0.13, 0.1, 1];
const GREEN: Rgba = [0.22, 0.85, 0.16, 1];
const BLUE: Rgba = [0.12, 0.4, 1, 1];
const WHITE: Rgba = [0.85, 0.88, 0.92, 1];
const HOT: Rgba = [1, 0.72, 0.05, 1];
const COLORS: Readonly<Record<Handle, Rgba>> = {
  x: RED, y: GREEN, z: BLUE, xz: GREEN, xy: BLUE, yz: RED, yaw: GREEN, w: RED, h: GREEN, d: BLUE, all: WHITE,
};
const HANDLES: Readonly<Record<GizmoMode, readonly Handle[]>> = {
  translate: ['x', 'y', 'z', 'xz', 'xy', 'yz'], rotate: ['yaw'], scale: ['w', 'h', 'd', 'all'],
};
const MAX_SIZE = 600;

/** Handles in the middle of the selected thing. Drawn in front of everything, always equally large. */
export class Gizmo {
  mode: GizmoMode = 'translate';
  hover: Handle | null = null;
  /** The handle that is being dragged. */
  active: Handle | null = null;
  private readonly lines: LineShapes;
  private readonly center = new Vec3();
  private readonly start: Pose = { x: 0, y: 0, z: 0, yaw: 0, w: 1, h: 1, d: 1 };
  private readonly origin = new Vec3();
  private grip = 0;
  private readonly gripPoint = new Vec3();
  /** What is up on the screen, now and when the drag began. */
  private readonly screenUp = new Vec3(0, 1, 0);
  private readonly gripUp = new Vec3(0, 1, 0);

  constructor(stage: Stage, materials: Materials) {
    this.lines = new LineShapes(stage, materials, 128, 'shown');
  }

  hide(): void {
    this.lines.begin();
    this.lines.end();
  }

  /** @param height of the canvas in the unit of the pointer */
  draw(pose: Readonly<Pose>, camera: PerspectiveCamera, height: number): void {
    const { lines } = this;
    lines.begin();
    const unit = this.unit(pose, camera, height);
    for (const handle of HANDLES[this.mode]) {
      if (this.active ? this.active !== handle : !this.usable(handle, pose, camera)) continue;
      const color = handle === (this.active ?? this.hover) ? HOT : COLORS[handle];
      const arrow = this.mode === 'translate' && handle.length === 1;
      this.trace(handle, pose, unit, (a, b) => {
        lines.line(a.x, a.y, a.z, b.x, b.y, b.z, color, arrow ? 3.5 : 2.5, arrow ? 16 : 0);
      });
      if (this.mode !== 'scale') continue;
      // The grips are lines about as long as they are wide.
      const s = 5 * unit;
      if (handle === 'all') E.copy(this.center);
      else E.copy(this.center).addScaled(axis(handle, pose.yaw, A), ARM * unit);
      lines.line(E.x, E.y - s, E.z, E.x, E.y + s, E.z, color, 11);
    }
    lines.end();
  }

  /** The handle under the pointer. */
  find(pose: Readonly<Pose>, camera: PerspectiveCamera, x: number, y: number, width: number, height: number): Handle | null {
    const unit = this.unit(pose, camera, height);
    let best: Handle | null = null;
    let least = CATCH;
    for (const handle of HANDLES[this.mode]) {
      if (!this.usable(handle, pose, camera)) continue;
      if (handle === 'all') {
        if (project(camera, this.center, width, height, S0) && Math.hypot(S0.x - x, S0.y - y) < least) {
          best = handle;
          least = 0;
        }
        continue;
      }
      this.trace(handle, pose, unit, (a, b) => {
        if (!project(camera, a, width, height, S0) || !project(camera, b, width, height, S1)) return;
        const d = segmentDistance(x, y, S0.x, S0.y, S1.x, S1.y);
        if (d >= least) return;
        least = d;
        best = handle;
      });
    }
    return best;
  }

  /** Takes hold of a handle. False if it cannot be moved from this direction. */
  grab(handle: Handle, pose: Readonly<Pose>, ray: Ray): boolean {
    Object.assign(this.start, pose);
    this.origin.set(pose.x, pose.y + pose.h / 2, pose.z);
    this.gripUp.copy(this.screenUp);
    this.active = handle;
    if (this.measure(handle, ray, this.gripPoint)) {
      this.grip = this.along;
      return true;
    }
    this.active = null;
    return false;
  }

  /** Pose that the pointer has dragged the thing to, or null if the ray says nothing about it. */
  drag(ray: Ray, snap: Snap, limits: Limits): Pose | null {
    const { active, start, gripPoint } = this;
    if (!active || !this.measure(active, ray, P)) return null;
    const moved = this.along - this.grip;
    const p: Pose = { ...start };
    const size = (from: number, by: number, min: number): number => Math.min(MAX_SIZE, Math.max(min, round(from + by, snap.grid)));
    switch (active) {
      case 'yaw': p.yaw = wrapAngle(round(start.yaw + wrapAngle(moved), snap.angle)); break;
      case 'w': p.w = size(start.w, 2 * moved, limits.footprint); break;
      case 'd': p.d = size(start.d, 2 * moved, limits.footprint); break;
      case 'h': p.h = size(start.h, moved, limits.height); break;
      case 'all': {
        const f = Math.max(0.05, 1 + moved / (0.5 * Math.max(start.w, start.h, start.d)));
        p.w = size(start.w, start.w * (f - 1), limits.footprint);
        p.h = size(start.h, start.h * (f - 1), limits.height);
        p.d = size(start.d, start.d * (f - 1), limits.footprint);
        break;
      }
      case 'x': case 'y': case 'z': case 'xy': case 'xz': case 'yz':
        if (active.includes('x')) p.x = round(start.x + P.x - gripPoint.x, snap.grid);
        if (active.includes('y')) p.y = Math.max(0, round(start.y + P.y - gripPoint.y, snap.grid));
        if (active.includes('z')) p.z = round(start.z + P.z - gripPoint.z, snap.grid);
    }
    return p;
  }

  release(): void {
    this.active = null;
  }

  dispose(): void {
    this.lines.dispose();
  }

  /** Result of `measure` for handles with a single degree of freedom. */
  private along = 0;

  /** Finds the point of a handle's axis or plane that the ray points at. */
  private measure(handle: Handle, ray: Ray, out: Vec3): boolean {
    const { origin, start } = this;
    if (isPlane(handle)) {
      const slope = normal(handle, N).dot(ray.dir);
      if (Math.abs(slope) < 0.02) return false;
      const t = N.dot(W.subVectors(origin, ray.origin)) / slope;
      if (t <= 0 || t > 2e4) return false;
      ray.at(t, out);
      this.along = Math.atan2(out.x - origin.x, out.z - origin.z);
      return true;
    }
    // Sizing everything goes by the vertical movement of the pointer, which also works from straight above.
    if (handle === 'all') N.copy(this.gripUp);
    else axis(handle, start.yaw, N);
    const b = N.dot(ray.dir);
    const k = 1 - b * b;
    if (k < 1e-4) return false;
    W.subVectors(ray.origin, origin);
    this.along = (N.dot(W) - b * ray.dir.dot(W)) / k;
    if (Math.abs(this.along) > 1e4) return false;
    out.copy(origin).addScaled(N, this.along);
    return true;
  }

  /** Whether the handle shows enough of itself to the camera. */
  private usable(handle: Handle, pose: Readonly<Pose>, camera: PerspectiveCamera): boolean {
    const m = camera.matrixWorld.elements;
    W.set(pose.x - m[12], pose.y + pose.h / 2 - m[13], pose.z - m[14]).normalize();
    if (isPlane(handle)) return Math.abs(normal(handle, N).dot(W)) > EDGE_ON;
    if (handle === 'all') return true;
    return Math.sqrt(Math.max(0, 1 - axis(handle, pose.yaw, N).dot(W) ** 2)) > EDGE_ON;
  }

  /** Metres per pixel at the centre of the gizmo, which this moves to the pose. */
  private unit(pose: Readonly<Pose>, camera: PerspectiveCamera, height: number): number {
    const m = camera.matrixWorld.elements;
    this.center.set(pose.x, pose.y + pose.h / 2, pose.z);
    this.screenUp.set(m[4], m[5], m[6]);
    const { x, y, z } = this.center;
    const depth = -((x - m[12]) * m[8] + (y - m[13]) * m[9] + (z - m[14]) * m[10]);
    return Math.max(0.01, depth * pixelSize(camera, height));
  }

  /** Visits the lines that a handle consists of. */
  private trace(handle: Handle, pose: Readonly<Pose>, unit: number, fn: (a: Vec3, b: Vec3) => void): void {
    const { center } = this;
    if (handle === 'all') return;
    if (handle === 'yaw') {
      for (let k = 0; k < RING_STEPS; k++) {
        ring(center, k, RING * unit, A);
        fn(A, ring(center, k + 1, RING * unit, B));
      }
      // Shows where the front is.
      fn(A.copy(center), B.copy(center).addScaled(axis('d', pose.yaw, N), RING * unit));
      return;
    }
    if (handle.length === 2) {
      const u = axis(handle[0] as Handle, 0, U);
      const v = axis(handle[1] as Handle, 0, V);
      const at = (i: number, j: number, out: Vec3): Vec3 => out.copy(center).addScaled(u, (PLANE + i * PLANE_SIZE) * unit).addScaled(v, (PLANE + j * PLANE_SIZE) * unit);
      fn(at(0, 0, A), at(1, 0, B));
      fn(at(1, 0, A), at(1, 1, B));
      fn(at(1, 1, A), at(0, 1, B));
      fn(at(0, 1, A), at(0, 0, B));
      return;
    }
    axis(handle, pose.yaw, N);
    fn(A.copy(center).addScaled(N, 10 * unit), B.copy(center).addScaled(N, ARM * unit));
  }
}

function isPlane(handle: Handle): boolean {
  return handle === 'yaw' || handle.length === 2;
}

/** Normal of the plane in which such a handle moves. */
function normal(handle: Handle, out: Vec3): Vec3 {
  return out.set(handle === 'yz' ? 1 : 0, handle === 'yaw' || handle === 'xz' ? 1 : 0, handle === 'xy' ? 1 : 0);
}

/** Unit vector of a handle: x, y, z in the world; w, h, d along the sides of the thing. */
function axis(handle: Handle, yaw: number, out: Vec3): Vec3 {
  switch (handle) {
    case 'x': return out.set(1, 0, 0);
    case 'z': return out.set(0, 0, 1);
    case 'w': return out.set(Math.cos(yaw), 0, -Math.sin(yaw));
    case 'd': return out.set(Math.sin(yaw), 0, Math.cos(yaw));
    case 'y': case 'h': case 'yaw': case 'all': case 'xy': case 'xz': case 'yz': return out.set(0, 1, 0);
  }
}

function ring(c: ReadonlyVec3, k: number, r: number, out: Vec3): Vec3 {
  const a = (k / RING_STEPS) * 2 * Math.PI;
  return out.set(c.x + Math.sin(a) * r, c.y, c.z + Math.cos(a) * r);
}

function round(v: number, step: number): number {
  return step > 0 ? Math.round(v / step) * step : v;
}

function segmentDistance(x: number, y: number, ax: number, ay: number, bx: number, by: number): number {
  const dx = bx - ax;
  const dy = by - ay;
  const l = dx * dx + dy * dy;
  const t = l > 0 ? Math.min(1, Math.max(0, ((x - ax) * dx + (y - ay) * dy) / l)) : 0;
  return Math.hypot(x - ax - t * dx, y - ay - t * dy);
}

const S0 = { x: 0, y: 0 };
const S1 = { x: 0, y: 0 };
const A = new Vec3();
const B = new Vec3();
const E = new Vec3();
const N = new Vec3();
const U = new Vec3();
const V = new Vec3();
const W = new Vec3();
const P = new Vec3();
