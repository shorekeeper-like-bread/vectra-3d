import { BufferAttribute, BufferGeometry } from 'three';

/** What a vertex belongs to. The entity shader gives every kind its material and motion. */
export const Part = {
  /** Its own colour. */
  PLAIN: 0,
  /** Colour of the instance. */
  PAINT: 1,
  GLASS: 2,
  HEADLIGHT: 3,
  TAILLIGHT: 4,
  /** Turns about its pivot. */
  WHEEL: 5,
  /** Turns about its pivot and steers. */
  FRONT_WHEEL: 6,
  /** Blinking light of its own colour. */
  BEACON: 7,
  /** Ring that glows in the colour of the instance. */
  STATUS: 8,
  /** Seen only while the drone carries it. */
  PARCEL: 9,
  /** Street lamp. */
  LAMP: 10,
  RED: 11,
  YELLOW: 12,
  GREEN: 13,
  METAL: 14,
  /** Spinning rotor; the pivot's x is the number of the rotor. */
  ROTOR: 15,
} as const;
export type Part = (typeof Part)[keyof typeof Part];

export interface Finish {
  readonly color: readonly [number, number, number];
  readonly part?: Part;
  readonly roughness?: number;
  readonly pivot?: readonly [number, number, number];
}

type Point = readonly [number, number, number];

/** Builds low-poly models with flat or smooth faces. All sizes in metres. */
export class MeshKit {
  private readonly position: number[] = [];
  private readonly normal: number[] = [];
  private readonly color: number[] = [];
  private readonly part: number[] = [];
  private readonly index: number[] = [];
  private finish: Finish = { color: [1, 1, 1] };

  use(finish: Finish): this {
    this.finish = finish;
    return this;
  }

  private vertex(p: Point, n: Point): number {
    const { color, part = Part.PLAIN, roughness = 0.6, pivot = [0, 0, 0] } = this.finish;
    this.position.push(...p);
    this.normal.push(...n);
    this.color.push(...color, roughness);
    this.part.push(part, ...pivot);
    return this.position.length / 3 - 1;
  }

  /** Flat face with its corners counter-clockwise. */
  face(...corners: Point[]): this {
    const [a, b, c] = corners;
    const n = normalOf(a, b, c);
    const v = corners.map((p) => this.vertex(p, n));
    for (let i = 2; i < v.length; i++) this.index.push(v[0], v[i - 1], v[i]);
    return this;
  }

  /**
   * Box standing on y0, reaching to y1, whose top may be smaller than its bottom.
   * @param z0 rear and @param z1 front of the bottom, tz0 and tz1 those of the top
   */
  hull(hx: number, y0: number, y1: number, z0: number, z1: number, thx = hx, tz0 = z0, tz1 = z1, cx = 0): this {
    const p = (x: number, y: number, z: number): Point => [cx + x, y, z];
    const a = [p(-hx, y0, z0), p(hx, y0, z0), p(hx, y0, z1), p(-hx, y0, z1)];
    const b = [p(-thx, y1, tz0), p(thx, y1, tz0), p(thx, y1, tz1), p(-thx, y1, tz1)];
    this.face(b[3], b[2], b[1], b[0]);
    this.face(a[0], a[1], a[2], a[3]);
    for (let i = 0; i < 4; i++) {
      const j = (i + 1) % 4;
      this.face(a[i], b[i], b[j], a[j]);
    }
    return this;
  }

  box(cx: number, cy: number, cz: number, hx: number, hy: number, hz: number): this {
    return this.hull(hx, cy - hy, cy + hy, cz - hz, cz + hz, hx, cz - hz, cz + hz, cx);
  }

  /** Cone or cylinder from a to b with round sides, and flat ends where the radius is not zero. */
  tube(a: Point, b: Point, ra: number, rb: number, sides: number, caps = true): this {
    const d = sub(b, a);
    const l = Math.hypot(...d);
    const axis = scale(d, 1 / l);
    const u = unit(Math.abs(axis[1]) < 0.9 ? cross(axis, [0, 1, 0]) : cross(axis, [1, 0, 0]));
    const w = cross(axis, u);
    const slope = (ra - rb) / l;
    const ring: { n: Point; from: Point; to: Point }[] = [];
    for (let i = 0; i <= sides; i++) {
      const t = (i / sides) * 2 * Math.PI;
      const r = add(scale(u, Math.cos(t)), scale(w, Math.sin(t)));
      ring.push({ n: unit(add(r, scale(axis, slope))), from: add(a, scale(r, ra)), to: add(b, scale(r, rb)) });
    }
    const v = ring.map((r) => [this.vertex(r.from, r.n), this.vertex(r.to, r.n)]);
    for (let i = 0; i < sides; i++) this.index.push(v[i][0], v[i + 1][0], v[i + 1][1], v[i][0], v[i + 1][1], v[i][1]);
    if (caps && rb > 0) this.face(...ring.slice(0, sides).map((r) => r.to));
    if (caps && ra > 0) this.face(...ring.slice(0, sides).map((r) => r.from).reverse());
    return this;
  }

  /** Lumpy ball: a subdivided octahedron, stretched and pushed in and out by `bump`. */
  ball(c: Point, rx: number, ry: number, rz: number, detail: number, bump: (n: Point) => number = () => 1): this {
    const corners: Point[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1], [-1, 0, 0], [0, -1, 0], [0, 0, -1]];
    let faces = [[0, 1, 2], [2, 1, 3], [3, 1, 5], [5, 1, 0], [2, 4, 0], [3, 4, 2], [5, 4, 3], [0, 4, 5]].map((f) => f.map((i) => corners[i]));
    for (let k = 0; k < detail; k++) {
      faces = faces.flatMap(([p, q, r]) => {
        const pq = unit(add(p, q));
        const qr = unit(add(q, r));
        const rp = unit(add(r, p));
        return [[p, pq, rp], [pq, q, qr], [rp, qr, r], [pq, qr, rp]];
      });
    }
    const seen = new Map<string, number>();
    for (const f of faces) {
      for (const n of f) {
        const key = n.map((x) => x.toFixed(5)).join();
        let i = seen.get(key);
        if (i === undefined) {
          const k = bump(n);
          i = this.vertex([c[0] + n[0] * rx * k, c[1] + n[1] * ry * k, c[2] + n[2] * rz * k], unit([n[0] / rx, n[1] / ry, n[2] / rz]));
          seen.set(key, i);
        }
        this.index.push(i);
      }
    }
    return this;
  }

  /** Copies the triangles made since `from` with x negated. */
  mirrorX(from: number): this {
    const end = this.index.length;
    const first = Math.min(...this.index.slice(from, end));
    const offset = this.position.length / 3 - first;
    const vertices = this.position.length / 3;
    for (let i = first; i < vertices; i++) {
      this.position.push(-this.position[i * 3], this.position[i * 3 + 1], this.position[i * 3 + 2]);
      this.normal.push(-this.normal[i * 3], this.normal[i * 3 + 1], this.normal[i * 3 + 2]);
      this.color.push(...this.color.slice(i * 4, i * 4 + 4));
      const p = this.part.slice(i * 4, i * 4 + 4);
      this.part.push(p[0], -p[1], p[2], p[3]);
    }
    for (let i = from; i < end; i += 3) this.index.push(this.index[i] + offset, this.index[i + 2] + offset, this.index[i + 1] + offset);
    return this;
  }

  get mark(): number {
    return this.index.length;
  }

  build(): BufferGeometry {
    const g = new BufferGeometry();
    g.setAttribute('position', new BufferAttribute(new Float32Array(this.position), 3));
    g.setAttribute('normal', new BufferAttribute(new Float32Array(this.normal), 3));
    g.setAttribute('aColor', new BufferAttribute(new Float32Array(this.color), 4));
    g.setAttribute('aPart', new BufferAttribute(new Float32Array(this.part), 4));
    g.setIndex(this.index);
    return g;
  }
}

const add = (a: Point, b: Point): Point => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a: Point, b: Point): Point => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const scale = (a: Point, s: number): Point => [a[0] * s, a[1] * s, a[2] * s];
const cross = (a: Point, b: Point): Point => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const unit = (a: Point): Point => scale(a, 1 / (Math.hypot(...a) || 1));
const normalOf = (a: Point, b: Point, c: Point): Point => unit(cross(sub(b, a), sub(c, a)));
