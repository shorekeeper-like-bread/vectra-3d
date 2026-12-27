import { BufferGeometry, Float32BufferAttribute } from 'three';
import type { ReadonlyVec3 } from '../core/math/vec3';
import type { Stage } from './stage';
import { Order } from './stage';
import { instanced, InstanceList } from './instances';
import type { Materials } from './materials';

/**
 * Lines with a width in pixels, for debug views, selection and gizmos. WebGL draws lines one pixel wide only, so every
 * line is a quad that the vertex shader turns towards the camera. Two shapes share the code: single lines, optionally
 * with an arrowhead, and the twelve edges of a box.
 */
export const OVERLAY_VERTEX = /* glsl */ `
#ifdef BOX
/** Both ends of an edge as corners of the unit cube, packed into one number each: bits x, y, z. */
in vec2 aEdge;
in vec2 aSide;
in vec4 iCenter;
in vec4 iHalf;
#else
/** x: along the line, y: across, z: 1 for the arrowhead. */
in vec3 aSide;
in vec4 iFrom;
in vec4 iTo;
#endif
in vec4 iColor;
uniform vec2 uViewport;
out vec4 vColor;
out float vAcross;

vec3 corner(float code) {
  int c = int(code + 0.5);
  return vec3(c & 1, (c >> 1) & 1, c >> 2) * 2.0 - 1.0;
}
void main() {
  vColor = iColor;
#ifdef BOX
  float s = sin(iCenter.w);
  float c = cos(iCenter.w);
  vec3 a = corner(aEdge.x) * iHalf.xyz;
  vec3 b = corner(aEdge.y) * iHalf.xyz;
  a = iCenter.xyz + vec3(a.x * c + a.z * s, a.y, a.z * c - a.x * s);
  b = iCenter.xyz + vec3(b.x * c + b.z * s, b.y, b.z * c - b.x * s);
  float width = iHalf.w;
  float along = aSide.x;
  float across = aSide.y;
#else
  vec3 a = iFrom.xyz;
  vec3 b = iTo.xyz;
  float width = iFrom.w;
  float along = aSide.x;
  float across = aSide.y;
#endif
  vec4 va = viewMatrix * vec4(a, 1.0);
  vec4 vb = viewMatrix * vec4(b, 1.0);
  // Ends behind the camera move onto a plane just in front of it, or their projection would be upside down.
  float near = -max(projectionMatrix[3][2] / (projectionMatrix[2][2] - 1.0), 0.01) * 1.01;
  if (va.z > near && vb.z > near) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    vAcross = 0.0;
    return;
  }
  if (va.z > near) va.xyz = mix(va.xyz, vb.xyz, (near - va.z) / (vb.z - va.z));
  else if (vb.z > near) vb.xyz = mix(vb.xyz, va.xyz, (near - vb.z) / (va.z - vb.z));
  vec4 pa = projectionMatrix * va;
  vec4 pb = projectionMatrix * vb;
  vec2 sa = pa.xy / pa.w * uViewport * 0.5;
  vec2 sb = pb.xy / pb.w * uViewport * 0.5;
  vec2 d = sb - sa;
  float l = length(d);
  d = l > 1e-3 ? d / l : vec2(1.0, 0.0);
  vec2 n = vec2(-d.y, d.x);
  vec4 p = mix(pa, pb, along);
  vec2 shift;
  // One pixel more on each side for the soft edge.
  float half_ = 0.5 * width + 1.0;
#ifndef BOX
  float head = min(iTo.w, l * 0.6);
  if (aSide.z > 0.5) {
    p = pb;
    shift = -d * head * (1.0 - along) + n * across * head * 0.42;
    half_ = 1e4;
  } else
#endif
  {
    shift = n * across * half_ + d * (along * 2.0 - 1.0) * 0.5 * width;
#ifndef BOX
    if (along > 0.5) shift -= d * min(head * 0.8 + 0.5 * width, l);
#endif
  }
  vAcross = across * half_;
#ifndef BOX
  if (aSide.z > 0.5) vAcross = 0.0;
#endif
  vColor.a *= min(1.0, width);
  gl_Position = vec4(p.xy + shift * 2.0 / uViewport * p.w, p.z - 1.5e-4 * p.w, p.w);
  // The width for the soft edge travels in the sign-free fraction of the interpolated distance.
  vAcross /= 0.5 * width + 0.5;
}
`;

export const OVERLAY_FRAGMENT = /* glsl */ `
precision highp float;
in vec4 vColor;
in float vAcross;
uniform float uFade;
layout(location = 0) out vec4 outColor;
void main() {
  float a = vColor.a * uFade * clamp((1.0 - abs(vAcross)) / max(fwidth(vAcross), 1e-3) + 0.5, 0.0, 1.0);
  outColor = vec4(vColor.rgb * a, a);
}
`;

const EDGES = [[0, 1], [2, 3], [4, 5], [6, 7], [0, 2], [1, 3], [4, 6], [5, 7], [0, 4], [1, 5], [2, 6], [3, 7]] as const;
const QUAD = [[0, -1], [1, -1], [1, 1], [0, -1], [1, 1], [0, 1]] as const;

function lineShape(): BufferGeometry {
  const side: number[] = [];
  for (const [x, y] of QUAD) side.push(x, y, 0);
  side.push(0, -1, 1, 1, 0, 1, 0, 1, 1);
  return shape(side, 3);
}

function boxShape(): BufferGeometry {
  const side: number[] = [];
  const edge: number[] = [];
  for (const [a, b] of EDGES) for (const [x, y] of QUAD) {
    side.push(x, y);
    edge.push(a, b);
  }
  return shape(side, 2).setAttribute('aEdge', new Float32BufferAttribute(edge, 2));
}

function shape(side: number[], size: number): BufferGeometry {
  const n = side.length / size;
  return new BufferGeometry().setAttribute('aSide', new Float32BufferAttribute(side, size)).setAttribute('position', new Float32BufferAttribute(new Float32Array(n * 3), 3));
}

export type Rgba = readonly [r: number, g: number, b: number, a: number];

/** What becomes of lines behind something else: hidden, a faint line, or shown like the rest. */
export type Behind = 'hidden' | 'faint' | 'shown';

abstract class Shapes {
  protected readonly list: InstanceList;
  private readonly geometry;
  private readonly meshes;

  constructor(private readonly stage: Stage, materials: Materials, box: boolean, capacity: number, behind: Behind) {
    this.geometry = instanced(box ? boxShape() : lineShape());
    this.list = new InstanceList(box ? [['iCenter', 4], ['iHalf', 4], ['iColor', 4]] : [['iFrom', 4], ['iTo', 4], ['iColor', 4]], capacity, [this.geometry]);
    this.meshes = [stage.add(stage.main, this.geometry, box ? materials.box : behind === 'shown' ? materials.lineTop : materials.line, Order.OVERLAY + (behind === 'shown' ? 1 : 0))];
    if (behind === 'faint') this.meshes.push(stage.add(stage.main, this.geometry, box ? materials.boxHidden : materials.lineHidden, Order.OVERLAY));
  }

  get count(): number {
    return this.list.count;
  }

  begin(): void {
    this.list.begin();
  }

  end(): void {
    this.list.end();
    this.visible = this.list.count > 0;
  }

  set visible(on: boolean) {
    for (const m of this.meshes) m.visible = on && this.list.count > 0;
  }

  protected write(ax: number, ay: number, az: number, aw: number, bx: number, by: number, bz: number, bw: number, color: Rgba, fade: number): void {
    const o = this.list.next();
    const { data } = this.list;
    data[o] = ax;
    data[o + 1] = ay;
    data[o + 2] = az;
    data[o + 3] = aw;
    data[o + 4] = bx;
    data[o + 5] = by;
    data[o + 6] = bz;
    data[o + 7] = bw;
    data[o + 8] = color[0];
    data[o + 9] = color[1];
    data[o + 10] = color[2];
    data[o + 11] = color[3] * fade;
  }

  dispose(): void {
    this.stage.remove(new Set<BufferGeometry>([this.geometry]));
    this.geometry.dispose();
  }
}

export class LineShapes extends Shapes {
  constructor(stage: Stage, materials: Materials, capacity = 256, behind: Behind = 'hidden') {
    super(stage, materials, false, capacity, behind);
  }

  /** @param width and @param head (length of the arrowhead) in pixels */
  line(ax: number, ay: number, az: number, bx: number, by: number, bz: number, color: Rgba, width = 1.5, head = 0, fade = 1): void {
    this.write(ax, ay, az, width, bx, by, bz, head, color, fade);
  }

  arrow(from: ReadonlyVec3, by: ReadonlyVec3, scale: number, color: Rgba, width = 2.5, head = 11): void {
    this.write(from.x, from.y, from.z, width, from.x + by.x * scale, from.y + by.y * scale, from.z + by.z * scale, head, color, 1);
  }
}

export class BoxShapes extends Shapes {
  constructor(stage: Stage, materials: Materials, capacity = 64, behind: Exclude<Behind, 'shown'> = 'hidden') {
    super(stage, materials, true, capacity, behind);
  }

  box(x: number, y: number, z: number, yaw: number, hx: number, hy: number, hz: number, color: Rgba, width = 1.5, fade = 1): void {
    this.write(x, y, z, yaw, hx, hy, hz, width, color, fade);
  }
}
