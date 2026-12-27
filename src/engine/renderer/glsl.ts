/**
 * Shader library. Every program of the renderer starts with these declarations, so light, shadows, sky and haze are
 * computed in one place. GLSL ES 3.00.
 */

/** Numbers that the vertex and the fragment stage both need. */
const COMMON = /* glsl */ `
precision highp float;
precision highp int;
precision highp sampler2D;
precision highp sampler2DShadow;

const float PI = 3.14159265359;

uniform mat4 viewMatrix;
uniform mat4 projectionMatrix;
uniform vec3 cameraPosition;
uniform float uTime;
uniform int uTick;
uniform float uNight;
uniform float uWet;
uniform float uRain;

uint pcg(uint v) {
  uint s = v * 747796405u + 2891336453u;
  uint w = ((s >> ((s >> 28u) + 4u)) ^ s) * 277803737u;
  return (w >> 22u) ^ w;
}
float unit(uint h) { return float(h >> 8u) / 16777216.0; }
float hash(ivec2 p) { return unit(pcg(uint(p.x) + pcg(uint(p.y)))); }
float hash(ivec3 p) { return unit(pcg(uint(p.x) + pcg(uint(p.y) + pcg(uint(p.z))))); }

float noise(vec2 p) {
  vec2 i = floor(p);
  vec2 f = p - i;
  f = f * f * (3.0 - 2.0 * f);
  ivec2 c = ivec2(i);
  return mix(
    mix(hash(c), hash(c + ivec2(1, 0)), f.x),
    mix(hash(c + ivec2(0, 1)), hash(c + ivec2(1, 1)), f.x), f.y);
}
float noise(vec3 p) {
  vec3 i = floor(p);
  vec3 f = p - i;
  f = f * f * (3.0 - 2.0 * f);
  ivec3 c = ivec3(i);
  return mix(
    mix(mix(hash(c), hash(c + ivec3(1, 0, 0)), f.x), mix(hash(c + ivec3(0, 1, 0)), hash(c + ivec3(1, 1, 0)), f.x), f.y),
    mix(mix(hash(c + ivec3(0, 0, 1)), hash(c + ivec3(1, 0, 1)), f.x), mix(hash(c + ivec3(0, 1, 1)), hash(c + ivec3(1, 1, 1)), f.x), f.y), f.z);
}
float fbm(vec2 p) {
  float s = 0.0;
  float a = 0.5;
  for (int i = 0; i < 4; i++) {
    s += a * noise(p);
    p = mat2(1.6, 1.2, -1.2, 1.6) * p + 17.3;
    a *= 0.5;
  }
  return s;
}
vec3 rotate(vec4 q, vec3 v) { return v + 2.0 * cross(q.xyz, cross(q.xyz, v) + q.w * v); }
`;

const PLACE = /* glsl */ `
out vec3 vWorld;
/** Puts a vertex on the screen, or into the shadow map: casters in front of its near plane are flattened onto it. */
void place(vec3 world) {
  vWorld = world;
  gl_Position = projectionMatrix * viewMatrix * vec4(world, 1.0);
#ifdef CASTER
  gl_Position.z = max(gl_Position.z, -gl_Position.w);
#endif
}
/** Hides an instance or a part of one: all its triangles collapse outside the screen. */
void hide() {
  vWorld = vec3(0.0);
  gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
}
`;

const LIGHT = /* glsl */ `
in vec3 vWorld;
uniform vec2 uViewport;
uniform vec3 uSun;
uniform vec3 uKey;
uniform vec3 uKeyLight;
uniform vec3 uAmbient[9];
uniform vec3 uOvercast;
uniform vec3 uGlow;
uniform float uCloud;
uniform float uOccupancy;
uniform sampler2D uSkyView;
uniform vec2 uHaze;
uniform sampler2DShadow uShadowMap;
uniform mat4 uShadowMatrix[3];
uniform vec3 uShadowTexel;
uniform sampler2D uVisibility;
uniform sampler2D uLampMap;
uniform vec4 uCity;
uniform sampler2D uMirror;
uniform mat4 uMirrorMatrix;

layout(location = 0) out vec4 outColor;

const vec3 LAMP_COLOR = vec3(1.0, 0.72, 0.42);

float luminance(vec3 c) { return dot(c, vec3(0.2126, 0.7152, 0.0722)); }

// ---- sky ----------------------------------------------------------------------------------------------------------

/** The table holds the elevation with a square root around the horizon and the root of the azimuth from the sun. */
vec2 skyUv(vec3 d) {
  float elevation = asin(clamp(d.y, -1.0, 1.0)) / (0.5 * PI);
  float v = 0.5 + 0.5 * sign(elevation) * sqrt(abs(elevation));
  float l = length(d.xz) * length(uSun.xz);
  float c = l > 1e-5 ? clamp(dot(d.xz, uSun.xz) / l, -1.0, 1.0) : 1.0;
  float u = sqrt(acos(c) / PI);
  return (vec2(u, v) * 127.0 + 0.5) / 128.0;
}
vec3 clearSky(vec3 d) { return textureLod(uSkyView, skyUv(d), 0.0).rgb; }
vec3 coverSky(vec3 clear, float y) {
  y = max(y, 0.0);
  return mix(clear, uOvercast * 0.5 * (1.0 + y), uCloud) + uGlow * (0.12 + 0.88 * exp(-4.0 * y));
}
vec3 sky(vec3 d) { return coverSky(clearSky(d), d.y); }

/** Light reflected by a white surface with normal n: ambient irradiance / π. */
vec3 ambient(vec3 n) {
  return max(vec3(0.0), uAmbient[0]
    + uAmbient[1] * n.x + uAmbient[2] * n.y + uAmbient[3] * n.z
    + uAmbient[4] * n.x * n.y + uAmbient[5] * n.y * n.z + uAmbient[6] * n.x * n.z
    + uAmbient[7] * (3.0 * n.y * n.y - 1.0) + uAmbient[8] * (n.x * n.x - n.z * n.z));
}

/** What a mirror sees among buildings: the sky, and a skyline of silhouettes in front of its lowest part. */
vec3 reflected(vec3 r, float roughness, float visibility) {
  vec3 above = sky(vec3(r.x, max(r.y, 0.01), r.z));
  float azimuth = atan(r.z, r.x) * 9.0;
  float edge = mix(0.05, 0.5, 1.0 - visibility) + 0.16 * noise(vec2(floor(azimuth), 3.0));
  float soft = 0.02 + roughness * 0.6;
  vec3 houses = (ambient(vec3(-r.x, 0.2, -r.z)) + uKeyLight * (0.12 * smoothstep(-0.02, 0.25, uKey.y))) * 0.42 + LAMP_COLOR * uNight * 0.05;
  vec3 sharp = mix(houses, above, smoothstep(edge - soft, edge + soft, r.y));
  return mix(sharp, ambient(r) * mix(0.35, 1.0, visibility), smoothstep(0.35, 0.8, roughness));
}

/** Haze between the camera and a point: density falls off with height, integrated along the ray. */
vec3 haze(vec3 color, vec3 world) {
  vec3 v = world - cameraPosition;
  float d = length(v);
  float k = v.y / uHaze.y;
  float mean = abs(k) > 1e-3 ? (1.0 - exp(-k)) / k : 1.0 - 0.5 * k;
  float through = exp(-uHaze.x * d * exp(-max(cameraPosition.y, 0.0) / uHaze.y) * mean);
  vec3 dir = v / max(d, 1e-4);
  dir.y = max(dir.y, 0.015);
  return mix(sky(normalize(dir)), color, through);
}
float hazeThrough(vec3 world) {
  vec3 v = world - cameraPosition;
  float k = v.y / uHaze.y;
  float mean = abs(k) > 1e-3 ? (1.0 - exp(-k)) / k : 1.0 - 0.5 * k;
  return exp(-uHaze.x * length(v) * exp(-max(cameraPosition.y, 0.0) / uHaze.y) * mean);
}

// ---- shadows ------------------------------------------------------------------------------------------------------

const float TILE = 2048.0;

float shadowTap(vec2 uv, float cascade, float z) {
  return textureLod(uShadowMap, vec3((uv.x + cascade) / 3.0, uv.y, z), 0.0);
}
/** 5 × 5 tent filter from nine bilinear comparisons. */
float shadowFilter(vec3 p, float cascade) {
  vec2 uv = p.xy * TILE;
  vec2 base = floor(uv + 0.5);
  vec2 f = uv + 0.5 - base;
  base = (base - 0.5) / TILE;
  vec2 w0 = 4.0 - 3.0 * f;
  vec2 w2 = 1.0 + 3.0 * f;
  vec2 o0 = (3.0 - 2.0 * f) / w0 - 2.0;
  vec2 o1 = (3.0 + f) / 7.0;
  vec2 o2 = f / w2 + 2.0;
  float s = 0.0;
  s += w0.x * w0.y * shadowTap(base + vec2(o0.x, o0.y) / TILE, cascade, p.z);
  s += 7.0 * w0.y * shadowTap(base + vec2(o1.x, o0.y) / TILE, cascade, p.z);
  s += w2.x * w0.y * shadowTap(base + vec2(o2.x, o0.y) / TILE, cascade, p.z);
  s += w0.x * 7.0 * shadowTap(base + vec2(o0.x, o1.y) / TILE, cascade, p.z);
  s += 49.0 * shadowTap(base + vec2(o1.x, o1.y) / TILE, cascade, p.z);
  s += w2.x * 7.0 * shadowTap(base + vec2(o2.x, o1.y) / TILE, cascade, p.z);
  s += w0.x * w2.y * shadowTap(base + vec2(o0.x, o2.y) / TILE, cascade, p.z);
  s += 7.0 * w2.y * shadowTap(base + vec2(o1.x, o2.y) / TILE, cascade, p.z);
  s += w2.x * w2.y * shadowTap(base + vec2(o2.x, o2.y) / TILE, cascade, p.z);
  return s / 144.0;
}
/**
 * Share of the key light that arrives. Uses the first cascade that contains the point; near its edge some of the pixels
 * already take the next one, which hides the change of sharpness for the price of a single lookup.
 */
float shadow(vec3 world, vec3 n) {
  float slope = 1.0 - clamp(dot(n, uKey), 0.0, 1.0);
  float dither = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));
  float cascade = -1.0;
  vec3 at = vec3(0.5, 0.5, 0.0);
  for (int i = 2; i >= 0; i--) {
    vec3 p = (uShadowMatrix[i] * vec4(world + n * uShadowTexel[i] * (0.8 + 2.2 * slope), 1.0)).xyz;
    vec2 e = 0.5 - abs(p.xy - 0.5);
    bool inside = min(e.x, e.y) > 0.004 + 0.03 * dither && p.z <= 1.0;
    at = inside ? p : at;
    cascade = inside ? float(i) : cascade;
  }
  float lit = shadowFilter(vec3(at.xy, max(at.z, 0.0)), max(cascade, 0.0));
  return cascade < 0.0 ? 1.0 : lit;
}

// ---- surfaces -----------------------------------------------------------------------------------------------------

/** Share of the sky that buildings leave open above a point. */
float visibility(vec3 p) {
  vec4 t = textureLod(uVisibility, p.xz * uCity.xy + 0.5, 0.0);
  float y = max(p.y, 0.0);
  float v = y < 14.0 ? mix(t.x, t.y, y / 14.0) : y < 45.0 ? mix(t.y, t.z, (y - 14.0) / 31.0) : mix(t.z, t.w, clamp((y - 45.0) / 65.0, 0.0, 1.0));
  return mix(v, 1.0, smoothstep(110.0, 230.0, y));
}
vec3 lampLight(vec3 p, vec3 n) {
  float map = textureLod(uLampMap, p.xz * uCity.xy + 0.5, 0.0).r;
  return LAMP_COLOR * (map * uNight * exp(-max(p.y - 6.0, 0.0) * 0.4) * (0.55 + 0.45 * n.y) * 1.5);
}
float specular(float nh, float nv, float nl, float roughness) {
  float a = roughness * roughness;
  float a2 = a * a;
  float d = nh * nh * (a2 - 1.0) + 1.0;
  float v = nl * sqrt(nv * nv * (1.0 - a2) + a2) + nv * sqrt(nl * nl * (1.0 - a2) + a2);
  return a2 / (PI * d * d) * 0.5 / max(v, 1e-4);
}
/** Reflectance of the environment for a rough surface (Karis' fit). */
vec3 environment(vec3 f0, float roughness, float nv) {
  vec4 r = roughness * vec4(-1.0, -0.0275, -0.572, 0.022) + vec4(1.0, 0.0425, 1.04, -0.04);
  float a = min(r.x * r.x, exp2(-9.28 * nv)) * r.x + r.y;
  vec2 ab = vec2(-1.04, 1.04) * a + r.zw;
  return f0 * ab.x + ab.y;
}

struct Surface {
  vec3 albedo;
  float roughness;
  float metal;
  vec3 normal;
  /** Occlusion by the object itself. */
  float open;
};

/** Light of sun, sky and lamps reflected towards the camera. */
vec3 shade(Surface s, vec3 world, float lit) {
  vec3 v = normalize(cameraPosition - world);
  vec3 n = s.normal;
  float nl = max(dot(n, uKey), 0.0);
  float nv = max(dot(n, v), 1e-3);
  vec3 h = normalize(uKey + v);
  vec3 f0 = mix(vec3(0.04), s.albedo, s.metal);
  vec3 diffuse = s.albedo * (1.0 - s.metal);
  float seen = visibility(world + n * 4.0);
  vec3 f = f0 + (1.0 - f0) * pow(1.0 - max(dot(v, h), 0.0), 5.0);
  vec3 color = uKeyLight * (lit * nl) * (diffuse / PI * (1.0 - f) + f * min(specular(max(dot(n, h), 0.0), nv, nl, max(s.roughness, 0.06)), 60.0));
  color += diffuse * ambient(n) * (s.open * mix(0.4, 1.0, seen));
  color += environment(f0, s.roughness, nv) * reflected(reflect(-v, n), s.roughness, seen) * s.open;
  color += diffuse * lampLight(world, n) * s.open;
  return color;
}

/** Final colour of an opaque surface: haze, and the bloom weight in the alpha channel. */
void emit(vec3 color, vec3 world, float glow) { outColor = vec4(min(haze(color, world), vec3(40.0)), glow); }

/** Coverage of a line of half width w at distance d, one pixel soft and fading once it is thinner than a pixel. */
float stripe(float d, float w, float pixel) {
  return clamp((w - abs(d)) / pixel + 0.5, 0.0, 1.0) * min(1.0, 2.0 * w / pixel);
}
`;

export const LIBRARY = {
  common: COMMON,
  vertex: COMMON + PLACE,
  fragment: COMMON + LIGHT,
} as const;
