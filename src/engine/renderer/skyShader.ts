import type { WebGLRenderer } from 'three';
import {
  ClampToEdgeWrapping, DataTexture, DataUtils, HalfFloatType, LinearFilter, Mesh, RGBAFormat, Vector3, WebGLRenderTarget,
} from 'three';
import type { Atmosphere } from './atmosphere';
import { AIR, MULTIPLE_SIZE, TRANSMITTANCE_SIZE } from './atmosphere';
import type { Daylight } from './daylight';
import type { FullscreenPass} from './fullscreen';
import { FULLSCREEN_VERTEX, screenTriangle } from './fullscreen';
import type { SharedUniforms } from './shared';
import { createProgram } from './shared';

export const SKY_SIZE = 128;
/** Samples per view ray; the end-to-end test compares the result with the CPU at the same number. */
export const SKY_STEPS = 32;

const rgb = (v: readonly number[]): string => `vec3(${v.map((x) => x.toExponential(6)).join(', ')})`;
const num = (v: number): string => v.toExponential(6);

/** The same integral as `Atmosphere.radiance`, with the same constants and the same two tables. */
const SCATTERING = /* glsl */ `
in vec2 vUv;
uniform sampler2D uTransmittance;
uniform sampler2D uMultiple;
uniform vec3 uSunlight;
uniform vec3 uMoonlight;

const float RG = ${num(AIR.ground)};
const float RT = ${num(AIR.top)};
const float HORIZON = ${num(Math.sqrt(AIR.top ** 2 - AIR.ground ** 2))};
const vec3 RAYLEIGH = ${rgb(AIR.rayleigh)};
const vec3 OZONE = ${rgb(AIR.ozone)};
const float MIE_SCATTERING = ${num(AIR.mieScattering)};
const float MIE_EXTINCTION = ${num(AIR.mieExtinction)};
const float G = ${num(AIR.mieG)};

vec3 table(sampler2D t, vec2 size, vec2 uv) { return textureLod(t, (clamp(uv, 0.0, 1.0) * (size - 1.0) + 0.5) / size, 0.0).rgb; }

vec3 light(float r, float h, float mu) {
  float s = RG / r;
  float c = -sqrt(max(0.0, 1.0 - s * s));
  float seen = clamp((mu - c) / ${num(2 * AIR.sunRadius)} + 0.5, 0.0, 1.0);
  if (seen == 0.0) return vec3(0.0);
  // r² − RG² in a form that keeps its digits in single precision.
  float rho = sqrt(max(0.0, h * (r + RG)));
  float d = max(0.0, -r * mu + sqrt(max(0.0, r * r * mu * mu + (RT - r) * (RT + r))));
  float near = RT - r;
  return table(uTransmittance, vec2(${TRANSMITTANCE_SIZE.join('.0, ')}.0), vec2((d - near) / (rho + HORIZON - near), rho / HORIZON)) * seen * seen * (3.0 - 2.0 * seen);
}
vec3 multiple(float h, float mu) { return table(uMultiple, vec2(${MULTIPLE_SIZE.join('.0, ')}.0), vec2(mu * 0.5 + 0.5, h / (RT - RG))); }
float mie(float c) {
  float d = 1.0 + G * G - 2.0 * G * c;
  return 3.0 / (8.0 * PI) * (1.0 - G * G) * (1.0 + c * c) / ((2.0 + G * G) * d * sqrt(d));
}

void main() {
  vec2 q = (gl_FragCoord.xy - 0.5) / 127.0;
  float e = q.y * 2.0 - 1.0;
  float elevation = sign(e) * e * e * 0.5 * PI;
  float azimuth = q.x * q.x * PI;
  // The sun lies in the plane z = 0.
  vec3 v = vec3(cos(elevation) * cos(azimuth), sin(elevation), cos(elevation) * sin(azimuth));
  vec3 s = vec3(length(uSun.xz), uSun.y, 0.0);

  const float r0 = RG + ${num(AIR.observer)};
  float ground = r0 * r0 * v.y * v.y - ${num(AIR.observer)} * (r0 + RG);
  float D = v.y < 0.0 && ground >= 0.0
    ? -r0 * v.y - sqrt(ground)
    : -r0 * v.y + sqrt(max(0.0, r0 * r0 * v.y * v.y + (RT - r0) * (RT + r0)));
  float c = dot(v, s);
  float rayleighPhase = 3.0 / (16.0 * PI) * (1.0 + c * c);
  float sunPhase = mie(c);
  float moonPhase = mie(-c);
  vec3 sum = vec3(0.0);
  vec3 through = vec3(1.0);
  float t0 = 0.0;
  for (int i = 0; i < ${SKY_STEPS}; i++) {
    float u = float(i + 1) / ${num(SKY_STEPS)};
    float t1 = D * u * u;
    float dt = t1 - t0;
    float t = t0 + 0.4 * dt;
    t0 = t1;
    // Height above the ground without subtracting two radii of thousands of kilometres.
    float grown = ${num(AIR.observer)} * (r0 + RG) + t * t + 2.0 * r0 * v.y * t;
    float r = sqrt(RG * RG + grown);
    float h = max(0.0, grown / (r + RG));
    float mu = (dot(v, s) * t + r0 * s.y) / r;
    vec3 ray = RAYLEIGH * exp(-h / ${num(AIR.rayleighHeight)});
    float m = exp(-h / ${num(AIR.mieHeight)});
    float ms = MIE_SCATTERING * m;
    vec3 extinction = ray + MIE_EXTINCTION * m + OZONE * max(0.0, 1.0 - abs(h - 25.0) / 15.0);
    vec3 source = uSunlight * (light(r, h, mu) * (ray * rayleighPhase + ms * sunPhase) + multiple(h, mu) * (ray + ms))
      + uMoonlight * (light(r, h, -mu) * (ray * rayleighPhase + ms * moonPhase) + multiple(h, -mu) * (ray + ms));
    vec3 step = exp(-extinction * dt);
    sum += through * source * (1.0 - step) / extinction;
    through *= step;
  }
  outColor = vec4(sum, 1.0);
}
`;

const DOME_VERTEX = /* glsl */ `
in vec3 position;
out vec3 vDirection;
void main() {
  vec4 p = inverse(projectionMatrix) * vec4(position.xy, 1.0, 1.0);
  vDirection = transpose(mat3(viewMatrix)) * (p.xyz / p.w);
  gl_Position = vec4(position.xy, 1.0, 1.0);
}
`;

const DOME = /* glsl */ `
in vec3 vDirection;
uniform vec3 uDisc;

vec3 stars(vec3 d) {
  vec3 p = d * 130.0;
  ivec3 c = ivec3(floor(p));
  float h = hash(c);
  if (h < 0.985) return vec3(0.0);
  vec3 at = floor(p) + 0.3 + 0.4 * vec3(hash(c + 11), hash(c + 23), hash(c + 37));
  float size = max(0.05, fwidth(p.x) + fwidth(p.y) + fwidth(p.z));
  float point = smoothstep(size, 0.0, length(p - at)) * min(1.0, 0.004 / (size * size));
  float twinkle = 0.75 + 0.25 * sin(uTime * (2.0 + 5.0 * hash(c + 5)) + h * 900.0);
  return mix(vec3(1.0, 0.75, 0.55), vec3(0.65, 0.8, 1.0), hash(c + 3)) * (point * twinkle * pow((h - 0.985) / 0.015, 3.0) * 3.0);
}

void main() {
  vec3 d = normalize(vDirection);
  vec3 color = clearSky(d);
  float up = max(d.y, 0.0);
  float above = smoothstep(-0.004, 0.004, d.y);
  float glow = 0.0;

  // Sun and moon. The disc of the sun is larger than the real one by half, so that it covers a few pixels.
  float sun = acos(clamp(dot(d, uSun), -1.0, 1.0));
  float disc = smoothstep(0.0078, 0.0062, sun) * above;
  float moonAngle = acos(clamp(-dot(d, uSun), -1.0, 1.0));
  float moon = smoothstep(0.0142, 0.0130, moonAngle) * above * smoothstep(0.02, -0.06, uSun.y);
  vec3 m = d + uSun;
  float maria = 0.62 + 0.38 * smoothstep(0.35, 0.65, fbm(m.xy * 160.0 + m.z * 90.0));
  float clear = uNight * smoothstep(0.02, 0.25, d.y) * (1.0 - moon);
  color += stars(d) * clear;

  // One layer of clouds, drifting with the wind.
  if (d.y > 0.01 && uCloud < 0.99) {
    vec2 p = d.xz / (d.y + 0.12) * 1.5 + vec2(uTime * 0.0035, uTime * 0.0012);
    float density = fbm(p) + 0.35 * (fbm(p * 5.1 + 7.0) - 0.5);
    float cover = smoothstep(0.52, 0.84, density) * smoothstep(0.01, 0.22, d.y) * 0.85;
    float thick = smoothstep(0.55, 1.0, fbm(p + normalize(uKey.xz + 1e-4) * 0.12) + 0.25);
    float toSun = pow(max(dot(d, uKey), 0.0), 6.0);
    vec3 lit = uKeyLight * (0.10 + 0.22 * toSun) * (1.0 - 0.6 * thick) + ambient(vec3(0.0, 1.0, 0.0)) * 0.9 + uGlow;
    color = mix(color, lit, cover);
    disc *= 1.0 - cover;
    moon *= 1.0 - cover;
  }
  color = mix(color, uDisc, disc);
  color = mix(color, vec3(1.15, 1.12, 1.02) * maria, moon);
  glow = max(disc, moon * 0.5);
  color = coverSky(color, d.y);
  if (uCloud > 0.0 && d.y > 0.0) {
    vec2 p = d.xz / (up + 0.2) * 2.2 + vec2(uTime * 0.012, 0.0);
    color *= 1.0 + uCloud * (fbm(p) - 0.45) * 0.5 * smoothstep(0.0, 0.25, up);
  }
  outColor = vec4(min(color, vec3(40.0)), glow * (1.0 - uCloud));
}
`;

/** Draws the sky-view table whenever the light has changed, and offers the dome for the scenes. */
export class Sky {
  readonly dome: Mesh;
  readonly target: WebGLRenderTarget;
  private readonly disc = { value: new Vector3() };
  private readonly transmittance: DataTexture;
  private readonly multiple: DataTexture;
  private readonly scattering;
  private readonly domeMaterial;
  private readonly geometry = screenTriangle();
  private drawn = -1;

  constructor(private readonly shared: SharedUniforms, air: Atmosphere, private readonly pass: FullscreenPass) {
    this.transmittance = tableTexture(air.transmittance, TRANSMITTANCE_SIZE);
    this.multiple = tableTexture(air.multiple, MULTIPLE_SIZE);
    this.target = new WebGLRenderTarget(SKY_SIZE, SKY_SIZE, { type: HalfFloatType, depthBuffer: false });
    shared.uSkyView.value = this.target.texture;
    this.scattering = createProgram(shared, FULLSCREEN_VERTEX, SCATTERING, {
      uTransmittance: { value: this.transmittance }, uMultiple: { value: this.multiple },
    }, { depthTest: false, depthWrite: false });
    this.domeMaterial = createProgram(shared, DOME_VERTEX, DOME, { uDisc: this.disc }, { depthWrite: false });
    this.dome = new Mesh(this.geometry, this.domeMaterial);
    this.dome.frustumCulled = false;
    this.dome.renderOrder = 50;
  }

  /** Forgets the picture of the sky. */
  invalidate(): void {
    this.drawn = -1;
  }

  update(renderer: WebGLRenderer, light: Daylight): void {
    if (this.drawn === light.version) return;
    this.drawn = light.version;
    const s = this.shared;
    s.uSun.value.copy(light.sun);
    s.uKey.value.copy(light.key);
    s.uKeyLight.value.copy(light.keyLight);
    s.uSunlight.value.copy(light.sunlight);
    s.uMoonlight.value.copy(light.moonlight);
    s.uAmbient.value = light.ambient;
    s.uOvercast.value.copy(light.overcast);
    s.uGlow.value.copy(light.glow);
    s.uCloud.value = light.cloud;
    s.uNight.value = light.night;
    const byDay = light.key.y === light.sun.y;
    this.disc.value.copy(light.keyLight).multiplyScalar(byDay ? 9 : 0);
    // The program must not read the texture it draws into.
    s.uSkyView.value = null;
    this.pass.render(renderer, this.scattering, this.target);
    s.uSkyView.value = this.target.texture;
  }

  dispose(): void {
    for (const d of [this.target, this.transmittance, this.multiple, this.scattering, this.domeMaterial, this.geometry]) d.dispose();
  }
}

function tableTexture(data: Float32Array, [w, h]: readonly [number, number]): DataTexture {
  const half = Uint16Array.from(data, (x) => DataUtils.toHalfFloat(x));
  const t = new DataTexture(half, w, h, RGBAFormat, HalfFloatType);
  t.minFilter = t.magFilter = LinearFilter;
  t.wrapS = t.wrapT = ClampToEdgeWrapping;
  t.needsUpdate = true;
  return t;
}
