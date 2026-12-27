import type { BufferGeometry, WebGLRenderer } from 'three';
import {
  AddEquation, BufferAttribute, Camera, CustomBlending, HalfFloatType, InstancedBufferAttribute, InstancedBufferGeometry, LinearFilter, Mesh,
  NearestFilter, OneFactor, RawShaderMaterial, RedFormat, Scene, WebGLRenderTarget, GLSL3,
} from 'three';
import type { CityPlan } from '../procedural/cityGenerator';
import type { FullscreenPass } from './fullscreen';
import { FULLSCREEN_VERTEX } from './fullscreen';
import { LAMP_REACH } from './models';
import type { SharedUniforms } from './shared';

const SIZE = 512;
/** Water around the city that the maps cover as well. */
const MARGIN = 60;
const HEAD = 'precision highp float;\nprecision highp int;\nprecision highp sampler2D;\n';

const HEIGHT_VERTEX = `${HEAD}
in vec3 position;
in vec4 iCenter;
in vec4 iHalf;
in vec3 iLook;
uniform vec4 uCity;
out float vHeight;
void main() {
  vec3 p = position * iHalf.xyz;
  vec2 w = iCenter.xz + vec2(p.x * iLook.y + p.z * iLook.x, -p.x * iLook.x + p.z * iLook.y);
  vHeight = iCenter.y + iHalf.y;
  gl_Position = vec4(w * uCity.xy * 2.0, 1.0 - vHeight / 500.0, 1.0);
}`;
const HEIGHT_FRAGMENT = `${HEAD}
in float vHeight;
out vec4 outHeight;
void main() { outHeight = vec4(vHeight, 0.0, 0.0, 1.0); }`;

/** Part of the sky that stays visible from four heights: one minus the mean of sin² of the horizon over 16 directions. */
const VISIBILITY = `${HEAD}
uniform sampler2D uHeights;
uniform vec4 uCity;
out vec4 outColor;
void main() {
  vec2 uv = gl_FragCoord.xy / ${SIZE}.0;
  vec4 from = vec4(0.0, 14.0, 45.0, 110.0);
  vec4 hidden = vec4(0.0);
  for (int k = 0; k < 16; k++) {
    float a = (float(k) + 0.5) * 0.3926991;
    vec2 dir = vec2(cos(a), sin(a)) * uCity.xy;
    vec4 slope = vec4(0.0);
    float d = 3.0;
    for (int i = 0; i < 16; i++) {
      float h = textureLod(uHeights, uv + dir * d, 0.0).r;
      slope = max(slope, (h - from) / d);
      d = d * 1.24 + 1.0;
    }
    hidden += slope * slope / (1.0 + slope * slope);
  }
  outColor = 1.0 - hidden / 16.0;
}`;

const LAMP_VERTEX = `${HEAD}
in vec3 position;
in vec3 iLamp;
uniform vec4 uCity;
out vec2 vAt;
void main() {
  vAt = position.xy * 17.0;
  vec2 w = iLamp.xy + vec2(sin(iLamp.z), cos(iLamp.z)) * ${LAMP_REACH.toFixed(2)} + vAt;
  gl_Position = vec4(w * uCity.xy * 2.0, 0.0, 1.0);
}`;
const LAMP_FRAGMENT = `${HEAD}
in vec2 vAt;
out vec4 outColor;
void main() {
  // Irradiance below a lamp 7 m up, faded to zero at the edge of the splat.
  float r2 = dot(vAt, vAt);
  float c = 49.0 / (49.0 + r2);
  outColor = vec4(c * c * smoothstep(289.0, 100.0, r2));
}`;

export function square(): InstancedBufferGeometry {
  const g = new InstancedBufferGeometry();
  g.setAttribute('position', new BufferAttribute(new Float32Array([-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, 1, 0]), 3));
  g.setIndex([0, 1, 2, 0, 2, 3]);
  return g;
}

/** Textures over the ground plan: how much of the sky buildings hide, and how much light the street lamps give. */
export class CityMaps {
  private readonly heights = new WebGLRenderTarget(SIZE, SIZE, { type: HalfFloatType, format: RedFormat, minFilter: NearestFilter, magFilter: NearestFilter });
  private readonly visibility = new WebGLRenderTarget(SIZE, SIZE, { depthBuffer: false, minFilter: LinearFilter, magFilter: LinearFilter });
  private readonly lamps = new WebGLRenderTarget(SIZE, SIZE, { type: HalfFloatType, format: RedFormat, depthBuffer: false, minFilter: LinearFilter, magFilter: LinearFilter });
  private readonly camera = new Camera();
  private readonly heightMaterial;
  private readonly visibilityMaterial;
  private readonly lampMaterial;

  constructor(private readonly shared: SharedUniforms, private readonly pass: FullscreenPass) {
    const { uCity } = shared;
    this.heightMaterial = new RawShaderMaterial({ glslVersion: GLSL3, vertexShader: HEIGHT_VERTEX, fragmentShader: HEIGHT_FRAGMENT, uniforms: { uCity } });
    this.visibilityMaterial = new RawShaderMaterial({
      glslVersion: GLSL3, vertexShader: `${HEAD}${FULLSCREEN_VERTEX}`, fragmentShader: VISIBILITY, depthTest: false, depthWrite: false,
      uniforms: { uCity, uHeights: { value: this.heights.texture } },
    });
    this.lampMaterial = new RawShaderMaterial({
      glslVersion: GLSL3, vertexShader: LAMP_VERTEX, fragmentShader: LAMP_FRAGMENT, uniforms: { uCity }, depthTest: false, depthWrite: false,
      transparent: true, blending: CustomBlending, blendEquation: AddEquation, blendSrc: OneFactor, blendDst: OneFactor,
    });
    shared.uVisibility.value = this.visibility.texture;
    shared.uLampMap.value = this.lamps.texture;
  }

  drawLamps(renderer: WebGLRenderer, city: CityPlan): void {
    this.shared.uCity.value.set(0.5 / (city.halfX + MARGIN), 0.5 / (city.halfZ + MARGIN), 0, 0);
    const g = square();
    g.setAttribute('iLamp', new InstancedBufferAttribute(city.lamps, 3));
    g.instanceCount = city.lamps.length / 3;
    this.draw(renderer, g, this.lampMaterial, this.lamps);
    g.dispose();
  }

  /** @param boxes the instanced boxes of all buildings */
  drawBuildings(renderer: WebGLRenderer, boxes: BufferGeometry): void {
    this.draw(renderer, boxes, this.heightMaterial, this.heights);
    this.pass.render(renderer, this.visibilityMaterial, this.visibility);
  }

  private draw(renderer: WebGLRenderer, geometry: BufferGeometry, material: RawShaderMaterial, target: WebGLRenderTarget): void {
    const mesh = new Mesh(geometry, material);
    mesh.frustumCulled = false;
    const scene = new Scene();
    scene.add(mesh);
    renderer.setRenderTarget(target);
    renderer.clear();
    renderer.render(scene, this.camera);
  }

  dispose(): void {
    for (const d of [this.heights, this.visibility, this.lamps, this.heightMaterial, this.visibilityMaterial, this.lampMaterial]) d.dispose();
  }
}
