import { CYCLE_TICKS, GREEN_TICKS, YELLOW_TICKS } from '../procedural/trafficLightSystem';
import { KERB_HEIGHT } from './cityMeshBuilder';
import { SIGNAL_LENSES, SIGNAL_REACH } from './models';

/**
 * Glow around lights: squares that face the camera, added to the picture. A light never becomes smaller than a pixel and a
 * half; it gets weaker instead, so distant traffic is a stream of lights and does not flicker.
 */
export const GLOW_VERTEX = /* glsl */ `
in vec3 position;
#ifdef SIGNAL
in vec4 iPlace;
#else
/** Centre and radius. */
in vec4 iGlow;
/** Colour, and seconds between two flashes (0: steady). */
in vec4 iTint;
/** Direction in which the light shines, and how narrow its beam is (0: everywhere). */
in vec4 iFace;
#endif
uniform float uPixel;
out vec2 vUv;
flat out vec3 vTint;
void main() {
#ifdef SIGNAL
  int t = (uTick + int(iPlace.w)) % ${CYCLE_TICKS};
  bool go = t < ${GREEN_TICKS};
  bool wait = !go && t < ${GREEN_TICKS + YELLOW_TICKS};
  vec2 cs = vec2(cos(iPlace.z), sin(iPlace.z));
  float y = go ? ${SIGNAL_LENSES[2].toFixed(2)} : wait ? ${SIGNAL_LENSES[1].toFixed(2)} : ${SIGNAL_LENSES[0].toFixed(2)};
  vec2 at = vec2(${SIGNAL_REACH.toFixed(2)}, -0.3);
  vec3 center = vec3(iPlace.x + at.x * cs.x + at.y * cs.y, ${KERB_HEIGHT} + y, iPlace.y - at.x * cs.y + at.y * cs.x);
  vec4 face = vec4(-cs.y, 0.0, -cs.x, 1.5);
  vec3 tint = (go ? vec3(0.03, 1.0, 0.4) : wait ? vec3(1.0, 0.5, 0.03) : vec3(1.0, 0.05, 0.03)) * mix(0.25, 1.0, uNight);
  float radius = 0.55;
#else
  vec3 center = iGlow.xyz;
  vec4 face = iFace;
  vec3 tint = iTint.rgb;
  float radius = iGlow.w;
  if (iTint.w > 0.0) tint *= exp(-6.0 * fract(uTime / iTint.w + center.x * 0.37));
#endif
  vec3 to = cameraPosition - center;
  float d = length(to);
  to /= d;
  float seen = face.w > 0.0 ? pow(max(dot(face.xyz, to), 0.0), face.w) : 1.0;
  float smallest = 1.5 * uPixel * d;
  float size = max(radius, smallest);
  float weaken = radius / size;
  vTint = tint * seen * weaken * smoothstep(0.4, 2.0, d);
  if (max(vTint.r, max(vTint.g, vTint.b)) < 0.002) {
    hide();
    return;
  }
  vec3 right = vec3(viewMatrix[0][0], viewMatrix[1][0], viewMatrix[2][0]);
  vec3 up = vec3(viewMatrix[0][1], viewMatrix[1][1], viewMatrix[2][1]);
  vUv = position.xy;
  place(center + to * min(0.4, 0.3 * d) + (right * position.x + up * position.y) * size);
}
`;

export const GLOW_FRAGMENT = /* glsl */ `
in vec2 vUv;
flat in vec3 vTint;
void main() {
  float r = length(vUv);
  if (r > 1.0) discard;
  float f = 1.0 - r;
  float shape = f * f * f * 0.55 + smoothstep(0.28, 0.0, r) * 1.2;
  vec3 c = vTint * shape * hazeThrough(vWorld);
  outColor = vec4(c, min(1.0, luminance(c)));
}
`;

/** On the road around a vehicle: the contact shadow under it, and the light of its head lamps in front of it. */
export const GROUND_LIGHT_VERTEX = /* glsl */ `
in vec3 position;
/** x, z, sine and cosine of the heading. */
in vec4 iPlace;
/** Half width, half length, strength of the lamps, strength of the shadow. */
in vec4 iSize;
out vec2 vAt;
flat out vec4 vSize;
const float REACH = 24.0;
void main() {
  float beam = iSize.z * max(uNight, 0.0);
  vec2 lo = -iSize.xy - 0.7;
  vec2 hi = iSize.xy + 0.7;
  if (beam > 0.02) {
    lo.x = min(lo.x, -6.5);
    hi = vec2(max(hi.x, 6.5), iSize.y + REACH);
  }
  vAt = mix(lo, hi, position.xy * 0.5 + 0.5);
  vSize = vec4(iSize.xy, beam, iSize.w);
  place(vec3(iPlace.x + vAt.x * iPlace.w + vAt.y * iPlace.z, 0.02, iPlace.y - vAt.x * iPlace.z + vAt.y * iPlace.w));
}
`;

export const GROUND_LIGHT_FRAGMENT = /* glsl */ `
in vec2 vAt;
flat in vec4 vSize;
void main() {
  vec2 q = abs(vAt) - vSize.xy + 0.35;
  float d = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - 0.35;
  float dark = vSize.w * smoothstep(0.65, -0.55, d) * 0.72;
  float z = vAt.y - vSize.y;
  vec3 light = vec3(0.0);
  if (z > 0.0 && vSize.z > 0.0) {
    float width = 0.9 + 0.2 * z;
    float x = (abs(vAt.x) - 0.55) / width;
    float pool = exp(-x * x * 1.6) * smoothstep(0.0, 3.0, z) * exp(-z * 0.13) * smoothstep(24.0, 14.0, z);
    light = vec3(1.0, 0.93, 0.8) * pool * vSize.z * mix(0.16, 0.08, uWet);
  }
  float through = hazeThrough(vWorld);
  outColor = vec4(light * through, dark * through);
}
`;

/** Streaks of rain in a box around the camera, wrapped so that the same drops serve everywhere. */
export const RAIN_VERTEX = /* glsl */ `
in vec3 position;
/** Place in the box, and a random number. */
in vec4 iDrop;
uniform vec3 uWind;
out vec2 vUv;
flat out float vFade;
const vec3 BOX = vec3(44.0, 26.0, 44.0);
void main() {
  vec3 fall = vec3(uWind.x, -9.0 - 2.5 * iDrop.w, uWind.z);
  vec3 p = iDrop.xyz * BOX + fall * uTime;
  p = mod(p - cameraPosition + BOX * 0.5, BOX) - BOX * 0.5;
  float d = length(p);
  vec3 along = normalize(fall);
  vec3 side = normalize(cross(along, p));
  vUv = position.xy;
  vFade = smoothstep(22.0, 9.0, d) * smoothstep(0.6, 2.5, d) * uRain;
  float width = max(0.004, 0.0009 * d);
  place(cameraPosition + p + along * position.y * 0.34 + side * position.x * width);
}
`;

export const RAIN_FRAGMENT = /* glsl */ `
in vec2 vUv;
flat in float vFade;
void main() {
  float a = vFade * (1.0 - vUv.x * vUv.x) * (1.0 - vUv.y * vUv.y) * 0.34;
  vec3 c = ambient(vec3(0.0, 1.0, 0.0)) * 0.9 + lampLight(vWorld, vec3(0.0, 1.0, 0.0)) * 0.8 + uGlow;
  outColor = vec4(c * a, a);
}
`;

/** No-fly zones: a translucent box with hatched walls and bright edges. */
export const ZONE_VERTEX = /* glsl */ `
in vec3 position;
in vec3 normal;
in vec4 iCenter;
in vec4 iHalf;
out vec3 vLocal;
flat out vec3 vHalf;
flat out vec3 vSide;
void main() {
  vec3 p = position * iHalf.xyz;
  vLocal = p;
  vHalf = iHalf.xyz;
  vSide = abs(normal);
  vec2 cs = vec2(cos(iCenter.w), sin(iCenter.w));
  place(iCenter.xyz + vec3(p.x * cs.x + p.z * cs.y, p.y, -p.x * cs.y + p.z * cs.x));
}
`;

export const ZONE_FRAGMENT = /* glsl */ `
in vec3 vLocal;
flat in vec3 vHalf;
flat in vec3 vSide;
void main() {
  vec3 rim = vHalf - abs(vLocal) + vSide * 1e3;
  float edge = min(rim.x, min(rim.y, rim.z));
  float pixel = max(fwidth(vLocal.x), max(fwidth(vLocal.y), fwidth(vLocal.z))) + 1e-4;
  float line = 1.0 - smoothstep(0.0, max(0.18, pixel * 1.6), edge);
  float s = (vLocal.x + vLocal.y + vLocal.z) / 6.0 - uTime * 0.12;
  float hatch = mix(smoothstep(0.42, 0.46, abs(fract(s) - 0.5)), 0.12, smoothstep(0.15, 0.5, pixel / 6.0 * 2.0));
  float a = 0.055 + 0.1 * hatch + 0.75 * line;
  vec3 c = vec3(1.0, 0.13, 0.07) * (0.55 + 0.8 * luminance(ambient(vec3(0.0, 1.0, 0.0))) + 0.6 * line);
  outColor = vec4(c * a, a);
}
`;
