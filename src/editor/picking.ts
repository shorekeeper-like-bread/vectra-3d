import type { PerspectiveCamera } from 'three';
import type { Entity } from '../engine/core/ecs/world';
import { NULL_ENTITY } from '../engine/core/ecs/world';
import { OBB, Quat, Vec3 } from '../engine/core/math';
import type { Ray, ReadonlyVec3 } from '../engine/core/math';
import { NO_FLY, SOLID } from '../engine/physics/staticWorld';
import { VEHICLES } from '../engine/physics/vehiclePhysics';
import type { Simulation } from '../engine/simulation';

/** Radius in pixels within which the pointer finds a drone, however small it looks. */
const DRONE_PIXELS = 9;
const REACH = 5000;

export interface Hit {
  /** `NULL_ENTITY` for the ground. */
  entity: Entity;
  distance: number;
  readonly point: Vec3;
}

/** Ray from the camera through a point of the canvas. */
export function pointerRay(camera: PerspectiveCamera, x: number, y: number, width: number, height: number, out: Ray): Ray {
  const m = camera.matrixWorld.elements;
  const tan = Math.tan((camera.fov * Math.PI) / 360) / camera.zoom;
  const u = ((2 * x) / width - 1) * tan * camera.aspect;
  const v = (1 - (2 * y) / height) * tan;
  return out.set(m[12], m[13], m[14], m[0] * u + m[4] * v - m[8], m[1] * u + m[5] * v - m[9], m[2] * u + m[6] * v - m[10]);
}

/** Metres that a pixel covers at a distance of one metre. */
export function pixelSize(camera: PerspectiveCamera, height: number): number {
  return (2 * Math.tan((camera.fov * Math.PI) / 360)) / camera.zoom / height;
}

/** Position of a point on the canvas in pixels. False if it is behind the camera. */
export function project(camera: PerspectiveCamera, p: ReadonlyVec3, width: number, height: number, out: { x: number; y: number }): boolean {
  const m = camera.matrixWorld.elements;
  const x = p.x - m[12];
  const y = p.y - m[13];
  const z = p.z - m[14];
  const depth = -(m[8] * x + m[9] * y + m[10] * z);
  if (depth < 1e-3) return false;
  const k = height / 2 / (depth * (Math.tan((camera.fov * Math.PI) / 360) / camera.zoom));
  out.x = width / 2 + (m[0] * x + m[1] * y + m[2] * z) * k;
  out.y = height / 2 - (m[4] * x + m[5] * y + m[6] * z) * k;
  return true;
}

/**
 * What the ray meets first: a building, zone, drone, vehicle or the ground.
 * @param pixel see `pixelSize`
 * @param alpha blend factor of the picture that the user sees
 */
export function pick(sim: Simulation, ray: Ray, pixel: number, alpha: number): Hit | null {
  const { statics, history, world } = sim;
  let entity: Entity = NULL_ENTITY;
  let distance = Infinity;
  if (statics.raycast(ray.origin, ray.dir, REACH, SOLID)) {
    distance = statics.hit.t;
    const owner = statics.owner[statics.hit.box];
    if (owner >= 0) entity = world.entityAt(owner);
  }

  const { indices, count } = sim.movers.refresh();
  const { vehicle, nav } = sim.c;
  for (let k = 0; k < count; k++) {
    const i = indices[k];
    history.sample(i, alpha, P, Q);
    let t = -1;
    if (nav.present[i] === 1) {
      const along = OFFSET.subVectors(P, ray.origin).dot(ray.dir);
      const off = Math.sqrt(Math.max(0, OFFSET.lengthSq() - along * along));
      if (along > 0 && off < Math.max(0.9, DRONE_PIXELS * pixel * along)) t = along;
    } else if (vehicle.present[i] === 1) {
      const spec = VEHICLES[vehicle.kind[i]];
      t = ray.intersectOBB(BOX.set(P, HALF.set(spec.width / 2, spec.height / 2, spec.length / 2), Q), distance);
    }
    // A drone is small and easily just in front of a wall: it needs to be no nearer than its own size.
    if (t < 0 || t > distance + (nav.present[i] === 1 ? 1 : 0)) continue;
    distance = t;
    entity = world.entityAt(i);
  }

  if (statics.raycast(ray.origin, ray.dir, REACH, NO_FLY) && statics.hit.t < distance) {
    const { box, t } = statics.hit;
    // A zone gives way to what is inside it, but not to the ground.
    const inside = entity !== NULL_ENTITY && statics.getOBB(box, BOX).toLocal(ray.at(distance, P), OFFSET) && within(OFFSET, BOX.half);
    if (!inside) {
      distance = t;
      entity = world.entityAt(statics.owner[box]);
    }
  }
  return distance === Infinity ? null : { entity, distance, point: ray.at(distance, new Vec3()) };
}

/** Where the ray meets something solid or the plane of the ground, or null if it goes into the sky. */
export function groundPoint(sim: Simulation, ray: Ray, roofs: boolean): Vec3 | null {
  let t = ray.intersectPlaneY(0);
  if (roofs && sim.statics.raycast(ray.origin, ray.dir, REACH, SOLID)) t = sim.statics.hit.t;
  return t < 0 || t > REACH ? null : ray.at(t, new Vec3());
}

function within(p: ReadonlyVec3, half: ReadonlyVec3): boolean {
  return Math.abs(p.x) <= half.x + 0.01 && Math.abs(p.y) <= half.y + 0.01 && Math.abs(p.z) <= half.z + 0.01;
}

const P = new Vec3();
const Q = new Quat();
const OFFSET = new Vec3();
const HALF = new Vec3();
const BOX = new OBB();
