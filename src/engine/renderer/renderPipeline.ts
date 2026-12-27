import type { PerspectiveCamera, ShaderMaterialParameters, WebGLRenderer } from 'three';
import {
  AddEquation, CustomBlending, GLSL3, HalfFloatType, LinearFilter, LinearMipmapLinearFilter, Matrix4, OneFactor, OneMinusSrcAlphaFactor,
  PerspectiveCamera as Camera, RawShaderMaterial, SrcAlphaFactor, Vector2, WebGLRenderTarget,
} from 'three';
import type { FullscreenPass } from './fullscreen';
import { FULLSCREEN_VERTEX } from './fullscreen';
import type { Stage } from './stage';
import type { SharedUniforms, Uniforms } from './shared';
import type { ShadowCascades } from './shadowCascades';

const LEVELS = 5;
const HEAD = 'precision highp float;\nprecision highp sampler2D;\n';

const PREFILTER = `${HEAD}
in vec2 vUv;
uniform sampler2D uSource;
uniform vec2 uTexel;
out vec4 outColor;
vec3 tap(vec2 o) {
  vec4 c = textureLod(uSource, vUv + o * uTexel, 0.0);
  vec3 b = c.rgb * clamp(c.a, 0.0, 1.0);
  // Weighted by brightness, so that a single hot pixel does not flicker through the whole chain.
  return b / (1.0 + max(b.r, max(b.g, b.b)) * 0.5);
}
void main() {
  vec3 c = (tap(vec2(-1.0)) + tap(vec2(1.0, -1.0)) + tap(vec2(-1.0, 1.0)) + tap(vec2(1.0))) * 0.25;
  outColor = vec4(c / max(1.0 - max(c.r, max(c.g, c.b)) * 0.5, 0.05), 1.0);
}`;

/** 13 taps in five overlapping boxes. */
const DOWNSAMPLE = `${HEAD}
in vec2 vUv;
uniform sampler2D uSource;
uniform vec2 uTexel;
out vec4 outColor;
vec3 tap(float x, float y) { return textureLod(uSource, vUv + vec2(x, y) * uTexel, 0.0).rgb; }
void main() {
  vec3 c = tap(0.0, 0.0) * 0.125;
  c += (tap(-1.0, -1.0) + tap(1.0, -1.0) + tap(-1.0, 1.0) + tap(1.0, 1.0)) * 0.125;
  c += (tap(-2.0, 0.0) + tap(2.0, 0.0) + tap(0.0, -2.0) + tap(0.0, 2.0)) * 0.0625;
  c += (tap(-2.0, -2.0) + tap(2.0, -2.0) + tap(-2.0, 2.0) + tap(2.0, 2.0)) * 0.03125;
  outColor = vec4(c, 1.0);
}`;

const UPSAMPLE = `${HEAD}
in vec2 vUv;
uniform sampler2D uSource;
uniform vec2 uTexel;
out vec4 outColor;
vec3 tap(float x, float y) { return textureLod(uSource, vUv + vec2(x, y) * uTexel, 0.0).rgb; }
void main() {
  vec3 c = tap(0.0, 0.0) * 4.0 + (tap(-1.0, 0.0) + tap(1.0, 0.0) + tap(0.0, -1.0) + tap(0.0, 1.0)) * 2.0
    + tap(-1.0, -1.0) + tap(1.0, -1.0) + tap(-1.0, 1.0) + tap(1.0, 1.0);
  outColor = vec4(c / 16.0, 1.0);
}`;

/** Mean logarithmic brightness of the picture, blended into the value of the last frames through the alpha channel. */
const METER = `${HEAD}
in vec2 vUv;
uniform sampler2D uSource;
uniform float uBlend;
out vec4 outColor;
void main() {
  float sum = 0.0;
  float weights = 0.0;
  for (int y = 0; y < 12; y++) for (int x = 0; x < 16; x++) {
    vec2 q = (vec2(x, y) + 0.5) / vec2(16.0, 12.0);
    vec3 c = textureLod(uSource, q, 0.0).rgb;
    float w = exp(-3.0 * dot(q - 0.5, q - 0.5));
    sum += w * log2(clamp(dot(c, vec3(0.2126, 0.7152, 0.0722)), 1e-3, 8.0));
    weights += w;
  }
  outColor = vec4(vec3(sum / weights), uBlend);
}`;

const COMPOSITE = `${HEAD}
in vec2 vUv;
uniform sampler2D uSource;
uniform sampler2D uBloom;
uniform vec2 uTexel;
uniform sampler2D uMeter;
uniform float uExposure;
uniform float uStrength;
uniform float uFrame;
out vec4 outColor;
/** Hill's fit of the ACES reference and output transforms. */
vec3 aces(vec3 c) {
  c = mat3(0.59719, 0.07600, 0.02840, 0.35458, 0.90834, 0.13383, 0.04823, 0.01566, 0.83777) * c;
  c = (c * (c + 0.0245786) - 0.000090537) / (c * (0.983729 * c + 0.4329510) + 0.238081);
  return clamp(mat3(1.60475, -0.10208, -0.00327, -0.53108, 1.10813, -0.07276, -0.07367, -0.00605, 1.07602) * c, 0.0, 1.0);
}
void main() {
  vec3 c = textureLod(uSource, vUv, 0.0).rgb + textureLod(uBloom, vUv, 0.0).rgb * uStrength;
  vec2 q = vUv - 0.5;
  // The eye adapts by half of what would be needed, and only within a stop or so: night stays night.
  float adapted = clamp(exp2(0.5 * (log2(0.16) - textureLod(uMeter, vec2(0.5), 0.0).r)), 0.8, 2.1);
  c *= uExposure * adapted * (1.0 - 0.55 * dot(q, q));
  c = aces(c);
  c = mix(12.92 * c, 1.055 * pow(max(c, 1e-6), vec3(1.0 / 2.4)) - 0.055, step(0.0031308, c));
  // A little contrast around middle grey, and noise of one step of the display against banding.
  c = mix(c, c * c * (3.0 - 2.0 * c), 0.12);
  float n = fract(52.9829189 * fract(dot(gl_FragCoord.xy + 5.588238 * uFrame, vec2(0.06711056, 0.00583715))));
  outColor = vec4(c + (n - 0.5) / 255.0, 1.0);
}`;

function screenMaterial(fragment: string, uniforms: Uniforms, options: ShaderMaterialParameters = {}): RawShaderMaterial {
  return new RawShaderMaterial({
    glslVersion: GLSL3, vertexShader: HEAD + FULLSCREEN_VERTEX, fragmentShader: fragment, uniforms, depthTest: false, depthWrite: false, ...options,
  });
}

/** Matrix from the world to the texture of a camera, and that camera reflected in the ground plane y = 0. */
export function reflectCamera(view: PerspectiveCamera, out: PerspectiveCamera, matrix: Matrix4): void {
  const e = view.matrixWorld.elements;
  // Mirroring turns a right-handed frame into a left-handed one; the negated first axis turns it back. The picture is the
  // other way round, which cancels out because it is looked up through its own matrix.
  out.matrixWorld.set(-e[0], e[4], e[8], e[12], e[1], -e[5], -e[9], -e[13], -e[2], e[6], e[10], e[14], 0, 0, 0, 1);
  out.matrixWorldInverse.copy(out.matrixWorld).invert();
  out.projectionMatrix.copy(view.projectionMatrix);
  out.projectionMatrixInverse.copy(view.projectionMatrixInverse);
  matrix.multiplyMatrices(TO_UNIT, out.projectionMatrix).multiply(out.matrixWorldInverse);
}
const TO_UNIT = new Matrix4().set(0.5, 0, 0, 0.5, 0, 0.5, 0, 0.5, 0, 0, 0.5, 0.5, 0, 0, 0, 1);

export class RenderPipeline {
  exposure = 1.25;
  bloom = 0.32;
  private readonly hdr: WebGLRenderTarget;
  private readonly mirror: WebGLRenderTarget;
  private readonly chain: WebGLRenderTarget[];
  private readonly reflected = new Camera();
  private readonly prefilter = screenMaterial(PREFILTER, { uSource: { value: null }, uTexel: { value: new Vector2() } });
  private readonly down = screenMaterial(DOWNSAMPLE, { uSource: { value: null }, uTexel: { value: new Vector2() } });
  private readonly up = screenMaterial(UPSAMPLE, { uSource: { value: null }, uTexel: { value: new Vector2() } }, {
    transparent: true, blending: CustomBlending, blendEquation: AddEquation, blendSrc: OneFactor, blendDst: OneFactor,
  });
  private readonly meter = screenMaterial(METER, { uSource: { value: null }, uTexel: { value: new Vector2() }, uBlend: { value: 1 } }, {
    transparent: true, blending: CustomBlending, blendEquation: AddEquation, blendSrc: SrcAlphaFactor, blendDst: OneMinusSrcAlphaFactor,
  });
  private readonly metered = new WebGLRenderTarget(1, 1, { type: HalfFloatType, depthBuffer: false });
  private readonly composite = screenMaterial(COMPOSITE, {
    uMeter: { value: this.metered.texture }, uSource: { value: null }, uBloom: { value: null }, uTexel: { value: new Vector2() }, uExposure: { value: 1 }, uStrength: { value: 0 }, uFrame: { value: 0 },
  });
  private frame = 0;
  private shown = 0;

  constructor(private readonly shared: SharedUniforms, private readonly pass: FullscreenPass, samples: number) {
    this.hdr = new WebGLRenderTarget(1, 1, { type: HalfFloatType, samples });
    this.mirror = new WebGLRenderTarget(1, 1, {
      type: HalfFloatType, generateMipmaps: true, minFilter: LinearMipmapLinearFilter, magFilter: LinearFilter,
    });
    this.chain = Array.from({ length: LEVELS }, () => new WebGLRenderTarget(1, 1, { type: HalfFloatType, depthBuffer: false }));
    this.reflected.matrixAutoUpdate = this.reflected.matrixWorldAutoUpdate = false;
    shared.uMirror.value = this.mirror.texture;
  }

  /** Size of the canvas in pixels. */
  resize(width: number, height: number): void {
    this.hdr.setSize(width, height);
    this.mirror.setSize(Math.max(1, width >> 1), Math.max(1, height >> 1));
    this.chain.forEach((t, i) => t.setSize(Math.max(1, width >> (i + 1)), Math.max(1, height >> (i + 1))));
    this.shared.uViewport.value.set(width, height);
  }

  render(renderer: WebGLRenderer, stage: Stage, camera: PerspectiveCamera, shadows: ShadowCascades, nearest: number, delta: number): void {
    const { shared, hdr, mirror, chain, pass } = this;
    shadows.render(renderer, stage.casters, camera, nearest);

    reflectCamera(camera, this.reflected, shared.uMirrorMatrix.value);
    shared.uMirror.value = null;
    renderer.setRenderTarget(mirror);
    renderer.clear(false, true, false);
    renderer.render(stage.mirror, this.reflected);
    shared.uMirror.value = mirror.texture;

    renderer.setRenderTarget(hdr);
    renderer.clear(false, true, false);
    renderer.render(stage.main, camera);

    // The first pictures set the meter at once.
    this.meter.uniforms.uBlend.value = this.shown++ < 2 ? 1 : 1 - Math.exp(-2.2 * delta);
    this.filter(renderer, this.meter, hdr, this.metered);
    this.filter(renderer, this.prefilter, hdr, chain[0]);
    for (let i = 1; i < LEVELS; i++) this.filter(renderer, this.down, chain[i - 1], chain[i]);
    for (let i = LEVELS - 1; i > 0; i--) this.filter(renderer, this.up, chain[i], chain[i - 1]);

    const u = this.composite.uniforms;
    u.uSource.value = hdr.texture;
    u.uBloom.value = chain[0].texture;
    u.uExposure.value = this.exposure;
    u.uStrength.value = this.bloom;
    u.uFrame.value = this.frame = (this.frame + 1) % 64;
    pass.render(renderer, this.composite, null);
  }

  /** The next picture is of something else: adapt to it at once. */
  cut(): void {
    this.shown = 0;
  }

  private filter(renderer: WebGLRenderer, material: RawShaderMaterial, from: WebGLRenderTarget, to: WebGLRenderTarget): void {
    material.uniforms.uSource.value = from.texture;
    (material.uniforms.uTexel.value as Vector2).set(1 / from.width, 1 / from.height);
    this.pass.render(renderer, material, to);
  }

  dispose(): void {
    for (const d of [this.hdr, this.mirror, this.metered, ...this.chain, this.meter, this.prefilter, this.down, this.up, this.composite]) d.dispose();
  }
}
