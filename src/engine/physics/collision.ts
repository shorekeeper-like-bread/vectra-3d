import { clamp } from '../core/math/scalar';
import type { AABB } from '../core/math/aabb';
import type { OBB } from '../core/math/obb';
import type { RayProbe } from '../core/math/ray';
import type { ReadonlyVec3 } from '../core/math/vec3';
import { Vec3 } from '../core/math/vec3';

/** Contact set between two shapes. The normal points from B towards A: pushing A along +normal separates them. */
export class Manifold {
  readonly normal = new Vec3();
  count = 0;
  /** xyz per point */
  readonly points = new Float64Array(MAX_POINTS * 3);
  readonly depths = new Float64Array(MAX_POINTS);

  reset(): this {
    this.count = 0;
    return this;
  }

  add(x: number, y: number, z: number, depth: number): void {
    if (this.count === MAX_POINTS) return;
    const o = this.count * 3;
    this.points[o] = x;
    this.points[o + 1] = y;
    this.points[o + 2] = z;
    this.depths[this.count++] = depth;
  }

  maxDepth(): number {
    let d = 0;
    for (let i = 0; i < this.count; i++) d = Math.max(d, this.depths[i]);
    return d;
  }
}

const MAX_POINTS = 8;

// ---------------------------------------------------------------------------------------------------------------
// Sphere and capsule against a box given in the box's local frame (centre at the origin, half extents h)
// ---------------------------------------------------------------------------------------------------------------

/**
 * Signed distance from a point to a local box, negative inside, with the outward unit normal in `n`.
 * Inside, the normal is that of the nearest face.
 */
export function pointBoxDistance(p: ReadonlyVec3, h: ReadonlyVec3, n: Vec3): number {
  const dx = p.x - clamp(p.x, -h.x, h.x);
  const dy = p.y - clamp(p.y, -h.y, h.y);
  const dz = p.z - clamp(p.z, -h.z, h.z);
  const d2 = dx * dx + dy * dy + dz * dz;
  if (d2 > 0) {
    const d = Math.sqrt(d2);
    n.set(dx / d, dy / d, dz / d);
    return d;
  }
  const ex = h.x - Math.abs(p.x);
  const ey = h.y - Math.abs(p.y);
  const ez = h.z - Math.abs(p.z);
  if (ex <= ey && ex <= ez) n.set(p.x < 0 ? -1 : 1, 0, 0);
  else if (ey <= ez) n.set(0, p.y < 0 ? -1 : 1, 0);
  else n.set(0, 0, p.z < 0 ? -1 : 1);
  return -Math.min(ex, ey, ez);
}

/** Sphere against a local box. One contact; the point lies on the box surface. */
export function collideSphereBox(c: ReadonlyVec3, r: number, h: ReadonlyVec3, out: Manifold): boolean {
  out.reset();
  const d = pointBoxDistance(c, h, out.normal);
  if (d > r) return false;
  const n = out.normal;
  out.add(c.x - n.x * d, c.y - n.y * d, c.z - n.z * d, r - d);
  return true;
}

/**
 * Point of the segment a→b closest to a local box, written to `out`. The squared distance is convex and piecewise
 * quadratic, so its slope is monotone and piecewise linear with kinks only where a coordinate crosses a slab plane.
 * Bracketing the sign change with those crossings makes the final linear solve exact. When the segment pierces the
 * box, the middle of the part inside is returned.
 */
export function closestSegmentBox(a: ReadonlyVec3, b: ReadonlyVec3, h: ReadonlyVec3, out: Vec3): void {
  const { x: ax, y: ay, z: az } = a;
  const dx = b.x - ax;
  const dy = b.y - ay;
  const dz = b.z - az;
  let lo = 0;
  let hi = 1;
  let gLo = 0;
  let gHi = 0;
  let zeroMin = 2;
  let zeroMax = -1;
  let t: number;
  // Candidates: both ends, then the crossings of the six slab planes.
  for (let k = 0; k < 8; k++) {
    if (k < 2) t = k;
    else {
      const axis = (k - 2) >> 1;
      const d = axis === 0 ? dx : axis === 1 ? dy : dz;
      const e = axis === 0 ? h.x : axis === 1 ? h.y : h.z;
      const o = axis === 0 ? ax : axis === 1 ? ay : az;
      t = ((k & 1) === 0 ? -e - o : e - o) / d;
      if (d === 0 || !(t > lo && t < hi)) continue;
    }
    const x = ax + dx * t;
    const y = ay + dy * t;
    const z = az + dz * t;
    const g =
      dx * (x - Math.max(-h.x, Math.min(h.x, x))) +
      dy * (y - Math.max(-h.y, Math.min(h.y, y))) +
      dz * (z - Math.max(-h.z, Math.min(h.z, z)));
    if (g === 0) {
      zeroMin = Math.min(zeroMin, t);
      zeroMax = Math.max(zeroMax, t);
    } else if (g < 0) {
      lo = t;
      gLo = g;
      if (k === 1) break;
    } else {
      hi = t;
      gHi = g;
      if (k === 0) break;
    }
  }
  if (zeroMin <= zeroMax) t = (zeroMin + zeroMax) / 2;
  else if (gHi === 0) t = 1; // still approaching at the far end
  else if (gLo === 0) t = 0; // receding from the start
  else t = lo + ((hi - lo) * -gLo) / (gHi - gLo);
  out.x = ax + dx * t;
  out.y = ay + dy * t;
  out.z = az + dz * t;
}

/** Capsule (segment a→b, radius r) against a local box. */
export function collideCapsuleBox(a: ReadonlyVec3, b: ReadonlyVec3, r: number, h: ReadonlyVec3, out: Manifold): boolean {
  closestSegmentBox(a, b, h, P);
  return collideSphereBox(P, r, h, out);
}

/**
 * Continuous sphere against a local box: a sphere of `probe.radius` moves from `p` by `d`; the first contact within
 * `probe.limit` (a fraction of `d`) goes to `probe.t` and its normal to `n`. The separation is a convex function of
 * time, so Newton steps from the left never pass the first root: there are no false misses, and thin boxes cannot be
 * tunnelled through. A sphere that already touches the box is a hit at 0 only if it is moving further in.
 */
export function sweepSphereBox(p: ReadonlyVec3, d: ReadonlyVec3, h: ReadonlyVec3, probe: RayProbe, n: Vec3): boolean {
  let t = 0;
  // Only a grazing contact needs more than a few steps; the gap is then below any physical relevance.
  for (let i = 0; i < 64; i++) {
    P.x = p.x + d.x * t;
    P.y = p.y + d.y * t;
    P.z = p.z + d.z * t;
    const f = pointBoxDistance(P, h, n) - probe.radius;
    const slope = n.x * d.x + n.y * d.y + n.z * d.z;
    if (!(slope < 0)) return false;
    if (f <= TOI_TOLERANCE) break;
    t -= f / slope;
    if (!(t <= probe.limit)) return false;
  }
  probe.t = t;
  return true;
}

const TOI_TOLERANCE = 1e-7;
const P = new Vec3();

// ---------------------------------------------------------------------------------------------------------------
// AABB against AABB
// ---------------------------------------------------------------------------------------------------------------

/** One contact at the centre of the overlap region, along the axis of least penetration. */
export function collideAabbAabb(a: AABB, b: AABB, out: Manifold): boolean {
  out.reset();
  if (!a.intersects(b)) return false;
  const x0 = Math.max(a.minX, b.minX);
  const x1 = Math.min(a.maxX, b.maxX);
  const y0 = Math.max(a.minY, b.minY);
  const y1 = Math.min(a.maxY, b.maxY);
  const z0 = Math.max(a.minZ, b.minZ);
  const z1 = Math.min(a.maxZ, b.maxZ);
  // Distance A has to travel to leave B through either side of each axis.
  const px = Math.min(a.maxX - b.minX, b.maxX - a.minX);
  const py = Math.min(a.maxY - b.minY, b.maxY - a.minY);
  const pz = Math.min(a.maxZ - b.minZ, b.maxZ - a.minZ);
  if (px <= py && px <= pz) out.normal.set(b.maxX - a.minX <= a.maxX - b.minX ? 1 : -1, 0, 0);
  else if (py <= pz) out.normal.set(0, b.maxY - a.minY <= a.maxY - b.minY ? 1 : -1, 0);
  else out.normal.set(0, 0, b.maxZ - a.minZ <= a.maxZ - b.minZ ? 1 : -1);
  out.add((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2, Math.min(px, py, pz));
  return true;
}

// ---------------------------------------------------------------------------------------------------------------
// OBB against OBB: separating axis theorem with a clipped contact manifold
// ---------------------------------------------------------------------------------------------------------------

const PARALLEL_EPS = 1e-6;
/** Face axes win unless an edge axis is clearly shallower; otherwise resting contacts flicker between features. */
const FACE_PREFERENCE = 0.95;

const AX: [Vec3, Vec3, Vec3] = [new Vec3(), new Vec3(), new Vec3()];
const BX: [Vec3, Vec3, Vec3] = [new Vec3(), new Vec3(), new Vec3()];
const AH = new Float64Array(3);
const BH = new Float64Array(3);
const D = new Vec3();
const L = new Vec3();
const BEST = new Vec3();
const DEPTH = new Float64Array(1);

function load(a: OBB, b: OBB): void {
  AX[0].copy(a.ax);
  AX[1].copy(a.ay);
  AX[2].copy(a.az);
  BX[0].copy(b.ax);
  BX[1].copy(b.ay);
  BX[2].copy(b.az);
  AH[0] = a.half.x;
  AH[1] = a.half.y;
  AH[2] = a.half.z;
  BH[0] = b.half.x;
  BH[1] = b.half.y;
  BH[2] = b.half.z;
  D.subVectors(a.center, b.center);
}

/**
 * Tests all 15 axes. Returns the feature of least penetration (0–2 face of A, 3–5 face of B, 6–14 edge pair), or -1
 * when an axis separates the boxes. The axis ends up in `BEST`, the depth in `DEPTH[0]`.
 */
function leastPenetration(a: OBB, b: OBB): number {
  load(a, b);
  let depth = Infinity;
  let feature = -1;
  for (let f = 0; f < 15; f++) {
    if (f < 6) L.copy(f < 3 ? AX[f] : BX[f - 3]);
    else {
      L.crossVectors(AX[Math.floor((f - 6) / 3)], BX[(f - 6) % 3]);
      const len = Math.sqrt(L.x * L.x + L.y * L.y + L.z * L.z);
      if (len < PARALLEL_EPS) continue; // parallel edges: the face axes already cover this case
      L.scale(1 / len);
    }
    const { x, y, z } = L;
    let reach = 0;
    for (let i = 0; i < 3; i++) {
      const p = AX[i];
      const q = BX[i];
      reach += AH[i] * Math.abs(p.x * x + p.y * y + p.z * z) + BH[i] * Math.abs(q.x * x + q.y * y + q.z * z);
    }
    const overlap = reach - Math.abs(D.x * x + D.y * y + D.z * z);
    if (overlap < 0) return -1;
    if (overlap < depth * (f < 3 ? 1 : FACE_PREFERENCE)) {
      depth = overlap;
      feature = f;
      BEST.copy(L);
    }
  }
  DEPTH[0] = depth;
  return feature;
}

/** Boolean SAT test over all 15 axes. Touching boxes count as overlapping. */
export function obbOverlap(a: OBB, b: OBB): boolean {
  return leastPenetration(a, b) >= 0;
}

/**
 * SAT for two upright boxes seen from above. `(dx, dz)` leads from the centre of A to that of B; each box is given by the
 * sine and cosine of its heading, its half width and its half length.
 */
export function rectOverlap(
  dx: number, dz: number,
  aSin: number, aCos: number, aw: number, al: number,
  bSin: number, bCos: number, bw: number, bl: number,
): boolean {
  const c = Math.abs(aSin * bSin + aCos * bCos);
  const s = Math.abs(aSin * bCos - aCos * bSin);
  return (
    Math.abs(dx * aSin + dz * aCos) <= al + bl * c + bw * s &&
    Math.abs(dx * aCos - dz * aSin) <= aw + bl * s + bw * c &&
    Math.abs(dx * bSin + dz * bCos) <= bl + al * c + aw * s &&
    Math.abs(dx * bCos - dz * bSin) <= bw + al * s + aw * c
  );
}

/** Full SAT with contact generation: up to 8 clipped points for face contacts, one for edge contacts. */
export function collideObbObb(a: OBB, b: OBB, out: Manifold): boolean {
  out.count = 0;
  const feature = leastPenetration(a, b);
  if (feature < 0) return false;
  if (BEST.dot(D) < 0) BEST.negate();
  out.normal.copy(BEST);
  if (feature >= 6) edgeContact(a, b, Math.floor((feature - 6) / 3), (feature - 6) % 3, out);
  else if (feature < 3) faceContact(a, b, feature, true, out);
  else faceContact(b, a, feature - 3, false, out);
  if (out.count === 0) {
    // Clipping can lose a grazing sliver to rounding; report the deepest vertex of A so the contact is never dropped.
    supportPoint(a, BEST, -1, P);
    out.add(P.x, P.y, P.z, DEPTH[0]);
  }
  return true;
}

/** Vertex of the box furthest along `sign · dir`. */
function supportPoint(box: OBB, dir: Vec3, sign: number, out: Vec3): Vec3 {
  out.copy(box.center);
  out.addScaled(box.ax, Math.sign(box.ax.dot(dir) || 1) * sign * box.half.x);
  out.addScaled(box.ay, Math.sign(box.ay.dot(dir) || 1) * sign * box.half.y);
  out.addScaled(box.az, Math.sign(box.az.dot(dir) || 1) * sign * box.half.z);
  return out;
}

const PA = new Vec3();
const PB = new Vec3();
const W = new Vec3();

function edgeContact(a: OBB, b: OBB, i: number, j: number, out: Manifold): void {
  // Supporting edges: midpoint of the vertex extremes along every axis except the edge direction.
  const u = AX[i];
  const v = BX[j];
  PA.copy(a.center);
  PB.copy(b.center);
  for (let k = 0; k < 3; k++) {
    if (k !== i) PA.addScaled(AX[k], AX[k].dot(BEST) > 0 ? -AH[k] : AH[k]);
    if (k !== j) PB.addScaled(BX[k], BX[k].dot(BEST) > 0 ? BH[k] : -BH[k]);
  }
  W.subVectors(PA, PB);
  const uv = u.dot(v);
  const uw = u.dot(W);
  const vw = v.dot(W);
  const den = 1 - uv * uv;
  const s = clamp((uv * vw - uw) / den, -AH[i], AH[i]);
  const t = clamp((vw - uv * uw) / den, -BH[j], BH[j]);
  PA.addScaled(u, s);
  PB.addScaled(v, t);
  out.add((PA.x + PB.x) / 2, (PA.y + PB.y) / 2, (PA.z + PB.z) / 2, DEPTH[0]);
}

/** Clip polygons as (s, t, height) in the reference face frame. A quad clipped by 4 planes has at most 8 vertices. */
const POLY_A = new Float64Array(16 * 3);
const POLY_B = new Float64Array(16 * 3);
/** Half extents of the reference face along s and t. */
const LIMIT = new Float64Array(2);

/** Clips the incident face of `inc` against reference face `axis` of `ref`. Expects both boxes in AX/BX (`load`). */
function faceContact(ref: OBB, inc: OBB, axis: number, refIsA: boolean, out: Manifold): void {
  const R = refIsA ? AX : BX;
  const I = refIsA ? BX : AX;
  const rh = refIsA ? AH : BH;
  const ih = refIsA ? BH : AH;
  // Outward normal of the reference face.
  const nx = refIsA ? -BEST.x : BEST.x;
  const ny = refIsA ? -BEST.y : BEST.y;
  const nz = refIsA ? -BEST.z : BEST.z;
  const s = R[(axis + 1) % 3];
  const t = R[(axis + 2) % 3];
  const hn = rh[axis];
  LIMIT[0] = rh[(axis + 1) % 3];
  LIMIT[1] = rh[(axis + 2) % 3];

  // Incident face: the one most opposed to the reference normal.
  let k = 0;
  let most = 0;
  for (let i = 0; i < 3; i++) {
    const c = I[i].x * nx + I[i].y * ny + I[i].z * nz;
    if (Math.abs(c) > Math.abs(most)) {
      most = c;
      k = i;
    }
  }
  const e1 = I[(k + 1) % 3];
  const e2 = I[(k + 2) % 3];
  const h1 = ih[(k + 1) % 3];
  const h2 = ih[(k + 2) % 3];
  const side = most > 0 ? -ih[k] : ih[k];
  const rc = ref.center;
  const qx = inc.center.x + I[k].x * side - rc.x;
  const qy = inc.center.y + I[k].y * side - rc.y;
  const qz = inc.center.z + I[k].z * side - rc.z;
  for (let i = 0; i < 4; i++) {
    const c1 = i === 0 || i === 3 ? h1 : -h1;
    const c2 = i < 2 ? h2 : -h2;
    const x = qx + e1.x * c1 + e2.x * c2;
    const y = qy + e1.y * c1 + e2.y * c2;
    const z = qz + e1.z * c1 + e2.z * c2;
    POLY_A[i * 3] = x * s.x + y * s.y + z * s.z;
    POLY_A[i * 3 + 1] = x * t.x + y * t.y + z * t.z;
    POLY_A[i * 3 + 2] = x * nx + y * ny + z * nz - hn;
  }
  let count = clipAxis(POLY_A, 4, POLY_B, 0, 1);
  count = clipAxis(POLY_B, count, POLY_A, 0, -1);
  count = clipAxis(POLY_A, count, POLY_B, 1, 1);
  count = clipAxis(POLY_B, count, POLY_A, 1, -1);
  for (let i = 0; i < count && out.count < MAX_POINTS; i++) {
    const a = POLY_A[i * 3];
    const b = POLY_A[i * 3 + 1];
    const height = POLY_A[i * 3 + 2];
    if (height > 0) continue;
    // Halfway between the two surfaces, so both bodies see the same lever arm.
    const c = hn + height / 2;
    const o = out.count * 3;
    out.points[o] = rc.x + s.x * a + t.x * b + nx * c;
    out.points[o + 1] = rc.y + s.y * a + t.y * b + ny * c;
    out.points[o + 2] = rc.z + s.z * a + t.z * b + nz * c;
    out.depths[out.count++] = -height;
  }
}

/** Sutherland–Hodgman against `sign · coord ≤ LIMIT[coord]`. */
function clipAxis(src: Float64Array, count: number, dst: Float64Array, coord: 0 | 1, sign: number): number {
  const limit = LIMIT[coord];
  let m = 0;
  for (let i = 0; i < count; i++) {
    const p = i * 3;
    const q = ((i + 1) % count) * 3;
    const dp = sign * src[p + coord] - limit;
    const dq = sign * src[q + coord] - limit;
    if (dp <= 0) {
      dst[m * 3] = src[p];
      dst[m * 3 + 1] = src[p + 1];
      dst[m * 3 + 2] = src[p + 2];
      m++;
    }
    if ((dp < 0 && dq > 0) || (dp > 0 && dq < 0)) {
      const u = dp / (dp - dq);
      dst[m * 3] = src[p] + (src[q] - src[p]) * u;
      dst[m * 3 + 1] = src[p + 1] + (src[q + 1] - src[p + 1]) * u;
      dst[m * 3 + 2] = src[p + 2] + (src[q + 2] - src[p + 2]) * u;
      m++;
    }
  }
  return m;
}
