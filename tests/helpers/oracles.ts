import type { OBB } from '../../src/engine/core/math';
import { Vec3 } from '../../src/engine/core/math';

/** Independent ground truth for "do two boxes intersect": clip the faces of each box by the half-spaces of the other. */
export function boxesIntersectByClipping(a: OBB, b: OBB): boolean {
  return anyFaceSurvives(a, b) || anyFaceSurvives(b, a) || contains(a, b.center) || contains(b, a.center);
}

function contains(box: OBB, p: Vec3): boolean {
  const l = box.toLocal(p, new Vec3());
  return Math.abs(l.x) <= box.half.x && Math.abs(l.y) <= box.half.y && Math.abs(l.z) <= box.half.z;
}

function anyFaceSurvives(a: OBB, b: OBB): boolean {
  const h = [a.half.x, a.half.y, a.half.z] as const;
  for (let axis = 0; axis < 3; axis++) {
    for (const side of [-1, 1]) {
      const u = (axis + 1) % 3;
      const v = (axis + 2) % 3;
      let poly: number[][] = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([s, t]) => {
        const local = [0, 0, 0];
        local[axis] = side * (h[axis]);
        local[u] = (s) * (h[u]);
        local[v] = (t) * (h[v]);
        const w = a.toWorld(new Vec3(local[0], local[1], local[2]), new Vec3());
        const l = b.toLocal(w, new Vec3());
        return [l.x, l.y, l.z];
      });
      const limits = [b.half.x, b.half.y, b.half.z];
      for (let k = 0; k < 3 && poly.length > 0; k++) {
        poly = clip(poly, k, 1, limits[k]);
        poly = clip(poly, k, -1, limits[k]);
      }
      if (poly.length > 0) return true;
    }
  }
  return false;
}

function clip(poly: number[][], k: number, sign: number, limit: number): number[][] {
  const out: number[][] = [];
  poly.forEach((p, i) => {
    const q = poly[(i + 1) % poly.length];
    const dp = sign * (p[k]) - limit;
    const dq = sign * (q[k]) - limit;
    if (dp <= 0) out.push(p);
    if ((dp < 0 && dq > 0) || (dp > 0 && dq < 0)) {
      const t = dp / (dp - dq);
      out.push(p.map((c, j) => c + ((q[j]) - c) * t));
    }
  });
  return out;
}

/** Does a segment touch a box? Intersects the three intervals of the segment that lie between opposite faces. */
export function segmentHitsObb(a: Vec3, b: Vec3, box: OBB): boolean {
  const p = box.toLocal(a, new Vec3());
  const q = box.toLocal(b, new Vec3());
  let from = 0;
  let to = 1;
  for (const [s, e, h] of [[p.x, q.x, box.half.x], [p.y, q.y, box.half.y], [p.z, q.z, box.half.z]]) {
    if (s === e) {
      if (Math.abs(s) > h) return false;
      continue;
    }
    const u = (-h - s) / (e - s);
    const v = (h - s) / (e - s);
    from = Math.max(from, Math.min(u, v));
    to = Math.min(to, Math.max(u, v));
  }
  return from <= to;
}
