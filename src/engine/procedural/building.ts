import { hash32 } from '../core/math/rng';
import { clamp } from '../core/math/scalar';
import type { StaticWorld } from '../physics/staticWorld';
import { SOLID } from '../physics/staticWorld';

export const District = { CBD: 0, MIDRISE: 1, RESIDENTIAL: 2, PARK: 3, VERTIPORT: 4 } as const;
export type District = (typeof District)[keyof typeof District];

export const BuildingStyle = { SLAB: 0, TOWER: 1, SETBACK: 2, TWIN: 3, COURT: 4, HOUSE: 5, VERTIPORT: 6 } as const;
export type BuildingStyle = (typeof BuildingStyle)[keyof typeof BuildingStyle];
export const STYLE_LABELS = ['Slab', 'Tower', 'Setback tower', 'Twin towers', 'Courtyard', 'House', 'Vertiport'] as const;

/** What a box is to its building; stored as the `tag` of the collider. */
export const BoxRole = { PODIUM: 0, BODY: 1, MECHANICAL: 2, HELIPAD: 3, ANTENNA: 4, DECK: 5 } as const;

export interface BuildingSpec {
  /** Centre of the footprint, height of its base, and heading. */
  x: number;
  y: number;
  z: number;
  yaw: number;
  /** Footprint along the local X and Z axes and height of the main roof. */
  w: number;
  h: number;
  d: number;
  style: number;
  /** Decides every detail that the sizes leave open. */
  seed: number;
  district: number;
}

export const MIN_FOOTPRINT = 6;
export const MIN_HEIGHT = 3;

const PAD_THICKNESS = 0.3;
/** Half the side of a landing pad on a roof. */
const PAD_HALF = 4;
/** Share of the flat roofs large enough for a landing pad that have one, by district. */
const PAD_SHARE = [0.4, 0.38, 0.3, 0, 0] as const;
/** Distance between the pads of a vertiport. */
const PAD_SPACING = 12;

/** Boxes of one building in its own frame: base centre at the origin, not yet rotated. */
export class BoxList {
  count = 0;
  readonly role = new Uint8Array(16);
  /** cx cy cz hx hy hz per box */
  readonly data = new Float64Array(16 * 6);

  add(role: number, cx: number, cy: number, cz: number, hx: number, hy: number, hz: number): void {
    this.role[this.count] = role;
    this.data.set([cx, cy, cz, hx, hy, hz], this.count * 6);
    this.count++;
  }

  /** Box standing on height `y0`. */
  stand(role: number, cx: number, y0: number, cz: number, w: number, h: number, d: number): void {
    this.add(role, cx, y0 + h / 2, cz, w / 2, h / 2, d / 2);
  }
}

/**
 * The one description of what a building consists of. Colliders, voxels and the rendered city are all made from this
 * list, so what a drone sees, hits and plans around is the same thing.
 */
export function expandBuilding(spec: Readonly<BuildingSpec>, out: BoxList): BoxList {
  out.count = 0;
  const { w, h, d, style, seed, district } = spec;
  const r = (k: number): number => hash32(seed, k) / 4294967296;
  const pad = r(1) < (PAD_SHARE[district] ?? 0);

  switch (style) {
    case BuildingStyle.TOWER: {
      const base = podium(h, 0.12);
      const tw = Math.max(w * (0.64 + 0.2 * r(2)), Math.min(w, 13));
      const td = Math.max(d * (0.64 + 0.2 * r(3)), Math.min(d, 13));
      out.stand(BoxRole.PODIUM, 0, 0, 0, w, base, d);
      out.stand(BoxRole.BODY, 0, base, 0, tw, h - base, td);
      roof(out, r, 0, h, 0, tw, td, pad, h > 60 ? 10 + 16 * r(4) : 0);
      break;
    }
    case BuildingStyle.SETBACK: {
      const base = podium(h, 0.1);
      const rest = h - base;
      out.stand(BoxRole.PODIUM, 0, 0, 0, w, base, d);
      out.stand(BoxRole.BODY, 0, base, 0, w * 0.86, rest * 0.45, d * 0.86);
      out.stand(BoxRole.BODY, 0, base + rest * 0.45, 0, w * 0.68, rest * 0.33, d * 0.68);
      out.stand(BoxRole.BODY, 0, base + rest * 0.78, 0, w * 0.5, rest * 0.22, d * 0.5);
      roof(out, r, 0, h, 0, w * 0.5, d * 0.5, false, 8 + 0.08 * h * (1 + r(4)));
      break;
    }
    case BuildingStyle.TWIN: {
      const base = podium(h, 0.12);
      const second = base + (h - base) * (0.72 + 0.2 * r(2));
      const along = w >= d;
      const tw = along ? w * 0.36 : w * 0.8;
      const td = along ? d * 0.8 : d * 0.36;
      const ox = along ? w * 0.29 : 0;
      const oz = along ? 0 : d * 0.29;
      out.stand(BoxRole.PODIUM, 0, 0, 0, w, base, d);
      out.stand(BoxRole.BODY, -ox, base, -oz, tw, h - base, td);
      out.stand(BoxRole.BODY, ox, base, oz, tw, second - base, td);
      // Skybridge between the inner faces of the two towers.
      const deck = base + (second - base) * (0.55 + 0.2 * r(3));
      out.stand(BoxRole.BODY, 0, deck, 0, along ? 2 * ox - tw : tw * 0.4, Math.min(4, (second - base) * 0.2), along ? td * 0.4 : 2 * oz - td);
      roof(out, r, -ox, h, -oz, tw, td, pad, 0);
      roof(out, r, ox, second, oz, tw, td, false, 6 + 10 * r(4));
      break;
    }
    case BuildingStyle.COURT: {
      const wing = 0.32;
      out.stand(BoxRole.BODY, 0, 0, -d * (0.5 - wing / 2), w, h, d * wing);
      out.stand(BoxRole.BODY, -w * (0.5 - wing / 2), 0, d * (wing / 2), w * wing, h * (0.7 + 0.25 * r(2)), d * (1 - wing));
      out.stand(BoxRole.BODY, w * (0.5 - wing / 2), 0, d * (wing / 2), w * wing, h * (0.7 + 0.25 * r(3)), d * (1 - wing));
      roof(out, r, 0, h, -d * (0.5 - wing / 2), w, d * wing, false, 0);
      break;
    }
    case BuildingStyle.HOUSE: {
      const lower = h * (0.55 + 0.2 * r(2));
      const side = r(3) < 0.5 ? -1 : 1;
      out.stand(BoxRole.BODY, 0, 0, 0, w, lower, d);
      out.stand(BoxRole.BODY, side * w * 0.17, lower, 0, w * 0.66, h - lower, d);
      break;
    }
    case BuildingStyle.VERTIPORT: {
      out.stand(BoxRole.DECK, 0, 0, 0, w, h, d);
      const spacing = Math.min(PAD_SPACING, (Math.min(w, d) - 2 * PAD_HALF - 1) / 2);
      const side = 2 * Math.min(PAD_HALF, spacing / 2 - 0.8);
      const mast = spacing > PAD_SPACING - 1.5;
      if (side > 3) {
        for (let k = 0; k < 9; k++) {
          const ix = (k % 3) - 1;
          const iz = Math.floor(k / 3) - 1;
          if (mast && ix === 0 && iz === 0) continue;
          out.stand(BoxRole.HELIPAD, ix * spacing, h, iz * spacing, side, PAD_THICKNESS, side);
        }
      }
      if (mast) {
        out.stand(BoxRole.BODY, 0, h, 0, 3.2, 7, 3.2);
        out.stand(BoxRole.MECHANICAL, 0, h + 7, 0, 5, 3, 5);
        out.stand(BoxRole.ANTENNA, 0, h + 10, 0, 0.5, 6, 0.5);
      }
      break;
    }
    default: {
      out.stand(BoxRole.BODY, 0, 0, 0, w, h, d);
      roof(out, r, 0, h, 0, w, d, pad, h > 45 && r(4) < 0.4 ? 6 + 8 * r(5) : 0);
    }
  }
  return out;
}

/** Height of the podium: a share of the building, at least one storey and never more than half of it. */
function podium(h: number, share: number): number {
  return Math.min(h / 2, clamp(h * share, 4, 18));
}

/** Equips a flat roof with a landing pad and machinery beside it, or with machinery and a mast, as far as they fit. */
function roof(
  out: BoxList, r: (k: number) => number,
  cx: number, top: number, cz: number, w: number, d: number, pad: boolean, mast: number,
): void {
  const along = w >= d;
  const long = (along ? w : d) / 2;
  const short = (along ? d : w) / 2;
  const side = r(10) < 0.5 ? -1 : 1;
  const place = (role: number, offset: number, y0: number, l: number, h: number, s: number): void => {
    out.stand(role, cx + (along ? offset : 0), y0, cz + (along ? 0 : offset), along ? l : s, h, along ? s : l);
  };
  if (pad && short >= PAD_HALF + 0.5) {
    const offset = Math.max(0, long - PAD_HALF - 0.5) * 0.7;
    place(BoxRole.HELIPAD, side * offset, top, 2 * PAD_HALF, PAD_THICKNESS, 2 * PAD_HALF);
    // Machinery fills what is left on the other side, a metre away from the pad and from the edge of the roof.
    const room = long + offset - PAD_HALF - 2;
    if (room > 2.5) {
      const l = Math.min(room, long * 0.9);
      place(BoxRole.MECHANICAL, -side * (long - 1 - l / 2), top, l, 2.4 + 1.4 * r(11), short * 1.1);
    }
    return;
  }
  if (short < 3) return;
  const height = 2.4 + 2.2 * r(11);
  const offset = side * long * 0.25 * r(12);
  place(BoxRole.MECHANICAL, offset, top, long * (0.7 + 0.4 * r(13)), height, short * (0.8 + 0.4 * r(14)));
  if (mast > 0) out.stand(BoxRole.ANTENNA, cx + (along ? offset : 0), top + height, cz + (along ? 0 : offset), 0.7, mast, 0.7);
}

/** Adds the colliders of a building to the static world. */
export function placeBuilding(world: StaticWorld, spec: Readonly<BuildingSpec>, owner: number): void {
  const { count, data, role } = expandBuilding(spec, BOXES);
  const c = Math.cos(spec.yaw);
  const s = Math.sin(spec.yaw);
  for (let k = 0; k < count; k++) {
    const o = k * 6;
    const x = data[o];
    const z = data[o + 2];
    world.addBox(
      spec.x + x * c + z * s, spec.y + data[o + 1], spec.z - x * s + z * c,
      data[o + 3], data[o + 4], data[o + 5],
      spec.yaw, SOLID, owner, role[k],
    );
  }
}

const BOXES = new BoxList();
