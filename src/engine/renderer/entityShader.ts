import { DRONE } from '../physics/droneSpec';
import { CYCLE_TICKS, GREEN_TICKS, YELLOW_TICKS } from '../procedural/trafficLightSystem';
import { KERB_HEIGHT } from './cityMeshBuilder';
import { Part } from './meshKit';

const MODEL = /* glsl */ `
in vec3 position;
in vec3 normal;
/** Colour and roughness. */
in vec4 aColor;
/** Part and pivot. */
in vec4 aPart;
out vec3 vNormal;
flat out int vPart;
flat out vec4 vColor;
`;

/**
 * Vehicles and drones. The instance state is
 * vehicle near: distance rolled, steering angle, braking, indicator (−1 right, 1 left); far: width, height, length, braking;
 * drone: carries a parcel, phase of the beacons.
 */
export const MOVER_VERTEX = MODEL + /* glsl */ `
in vec4 iPos;
in vec4 iRot;
in vec4 iColor;
in vec4 iState;
void main() {
  int part = int(aPart.x + 0.5);
  vec3 p = position;
  vec3 n = normal;
#ifdef FAR_VEHICLE
  p *= iState.xyz;
  n = normalize(n / iState.xyz);
#endif
  if (part == ${Part.WHEEL} || part == ${Part.FRONT_WHEEL}) {
    float a = iState.x / aPart.z;
    vec2 cs = vec2(cos(a), sin(a));
    p -= aPart.yzw;
    p.yz = vec2(p.y * cs.x - p.z * cs.y, p.y * cs.y + p.z * cs.x);
    n.yz = vec2(n.y * cs.x - n.z * cs.y, n.y * cs.y + n.z * cs.x);
    if (part == ${Part.FRONT_WHEEL}) {
      cs = vec2(cos(iState.y), sin(iState.y));
      p.xz = vec2(p.x * cs.x + p.z * cs.y, -p.x * cs.y + p.z * cs.x);
      n.xz = vec2(n.x * cs.x + n.z * cs.y, -n.x * cs.y + n.z * cs.x);
    }
    p += aPart.yzw;
  }
  vPart = part;
  vColor = aColor;
  if (part == ${Part.PAINT} || part == ${Part.STATUS}) vColor.rgb *= iColor.rgb;
  if (part == ${Part.TAILLIGHT}) {
    float brake = iState.z;
#ifdef FAR_VEHICLE
    brake = iState.w;
#endif
    vColor.a = 0.25 * uNight + brake;
#ifndef FAR_VEHICLE
    // Turning: the lamp on that side blinks.
    if (iState.w * position.x > 0.0) {
      vColor.rgb = vec3(1.0, 0.32, 0.02);
      vColor.a = step(0.5, fract(uTime * 1.5 + iColor.a));
    }
#endif
  }
  if (part == ${Part.BEACON}) vColor.a = position.z < 0.0 ? step(0.86, fract(uTime * 1.1 + iState.y)) * 3.0 : 1.0;
  if (part == ${Part.PARCEL} && iState.x < 0.5) {
    hide();
    return;
  }
  vNormal = rotate(iRot, n);
  place(iPos.xyz + rotate(iRot, p));
}
`;

/** Trees, lamps and signals: x, z, then heading and phase of the signal, or height and a random number of the tree. */
export const FIXTURE_VERTEX = MODEL + /* glsl */ `
in vec4 iPlace;
void main() {
  int part = int(aPart.x + 0.5);
  vPart = part;
  vColor = aColor;
#ifdef TREE
  float turn = iPlace.w * 40.0;
  float size = iPlace.z;
#else
  float turn = iPlace.z;
  float size = 1.0;
#endif
  vec2 cs = vec2(cos(turn), sin(turn));
  vec3 p = position * size;
  p = vec3(p.x * cs.x + p.z * cs.y, p.y, -p.x * cs.y + p.z * cs.x);
  vNormal = vec3(normal.x * cs.x + normal.z * cs.y, normal.y, -normal.x * cs.y + normal.z * cs.x);
#ifdef TREE
  if (part == ${Part.PAINT}) {
    float t = fract(iPlace.w * 7.3);
    vColor.rgb = mix(vec3(0.05, 0.095, 0.022), vec3(0.115, 0.13, 0.035), t);
    if (iPlace.w > 0.93) vColor.rgb = vec3(0.2, 0.1, 0.025);
    // Normals of the whole crown make the clusters look like one soft volume; the lower side lies in its own shade.
    vec3 c = (position - aPart.yzw) / vec3(0.3, 0.34, 0.3);
    vNormal = normalize(mix(vNormal, vec3(c.x * cs.x + c.z * cs.y, c.y, -c.x * cs.y + c.z * cs.x), 0.55));
    vColor.a = clamp(0.62 + 0.42 * c.y, 0.25, 1.0);
  }
  float sway = p.y * p.y * 0.0016;
  p.xz += sway * vec2(sin(uTime * 1.3 + iPlace.x), cos(uTime * 1.1 + iPlace.y));
#endif
#ifdef SIGNAL
  if (part >= ${Part.RED} && part <= ${Part.GREEN}) {
    int t = (uTick + int(iPlace.w)) % ${CYCLE_TICKS};
    int state = t < ${GREEN_TICKS} ? ${Part.GREEN} : t < ${GREEN_TICKS + YELLOW_TICKS} ? ${Part.YELLOW} : ${Part.RED};
    vColor.a = part == state ? 1.0 : 0.0;
  }
#endif
  place(vec3(iPlace.x, ${KERB_HEIGHT}, iPlace.y) + p);
}
`;

export const ENTITY_FRAGMENT = /* glsl */ `
in vec3 vNormal;
flat in int vPart;
flat in vec4 vColor;

void main() {
  vec3 n = normalize(vNormal);
  if (!gl_FrontFacing) n = -n;
  float lit = shadow(vWorld, n);
  vec3 emission = vec3(0.0);
  float glow = 0.0;
  Surface s = Surface(vColor.rgb, vColor.a, 0.0, n, 1.0);
  vec3 v = normalize(cameraPosition - vWorld);

  if (vPart == ${Part.HEADLIGHT}) {
    float on = max(smoothstep(0.15, 0.4, uNight), 0.35 * uRain);
    float ahead = pow(max(dot(n, v), 0.0), 2.0);
    s.albedo = vec3(0.7);
    s.roughness = 0.15;
    emission = vec3(1.0, 0.94, 0.82) * on * (0.8 + 7.0 * ahead);
    glow = on;
  } else if (vPart == ${Part.TAILLIGHT} || vPart == ${Part.BEACON}) {
    s.roughness = 0.25;
    s.albedo = vColor.rgb * 0.5;
    emission = vColor.rgb * vColor.a * 3.5;
    glow = min(vColor.a, 1.0);
  } else if (vPart == ${Part.STATUS}) {
    emission = vColor.rgb * 2.2;
    s.albedo = vec3(0.05);
    s.roughness = 0.4;
    glow = 0.7;
  } else if (vPart == ${Part.LAMP}) {
    emission = vColor.rgb * uNight * 7.0;
    s.albedo = vec3(0.8);
    s.roughness = 0.4;
    glow = uNight;
  } else if (vPart >= ${Part.RED} && vPart <= ${Part.GREEN}) {
    s.albedo = vColor.rgb * 0.12;
    s.roughness = 0.3;
    emission = vColor.rgb * vColor.a * 4.0;
    glow = vColor.a;
  } else if (vPart == ${Part.METAL}) s.metal = 0.4;
  else if (vPart == ${Part.PAINT}) s.roughness = mix(vColor.a, 0.12, uWet * 0.6);

  emit(shade(s, vWorld, lit) + emission, vWorld, glow);
}
`;

export const TREE_FRAGMENT = /* glsl */ `
in vec3 vNormal;
flat in int vPart;
flat in vec4 vColor;
void main() {
  vec3 n = normalize(vNormal);
  float lit = shadow(vWorld, n);
  if (vPart != ${Part.PAINT}) {
    emit(shade(Surface(vColor.rgb, 0.9, 0.0, n, 0.7), vWorld, lit), vWorld, 0.0);
    return;
  }
  float d = distance(cameraPosition, vWorld);
  float fine = 1.0 - smoothstep(25.0, 90.0, d);
  float leaf = noise(vWorld * 5.0) * 0.6 + noise(vWorld * 13.0) * 0.4;
  vec3 albedo = vColor.rgb * mix(1.0, 0.45 + 1.1 * leaf, 0.35 + 0.65 * fine);
  vec3 v = normalize(cameraPosition - vWorld);
  float seen = visibility(vWorld);
  float nl = dot(n, uKey);
  // Leaves scatter around the terminator and let light through when seen against the sun.
  float front = max((nl + 0.35) / 1.35, 0.0);
  float through = pow(max(-dot(v, uKey), 0.0), 4.0) * 0.55 + 0.12;
  vec3 color = uKeyLight * albedo / PI * (front * mix(0.35, 1.0, lit) + through * vec3(1.3, 1.25, 0.6) * mix(0.3, 1.0, lit));
  color += albedo * ambient(n) * vColor.a * mix(0.2, 1.0, seen);
  color += albedo * lampLight(vWorld, vec3(0.0, 1.0, 0.0)) * vColor.a;
  emit(color, vWorld, 0.0);
}
`;

/** The four rotor discs of a drone: blades that dissolve into a faint disc as they speed up. */
export const ROTOR_VERTEX = /* glsl */ `
in vec3 position;
in vec4 aPart;
in vec4 iPos;
in vec4 iRot;
/** Speeds of the four rotors relative to the fastest possible one. */
in vec4 iRotor;
out vec2 vDisc;
flat out float vSpeed;
flat out float vSpin;
void main() {
  int k = int(aPart.y + 0.5);
  vDisc = (position.xz - aPart.zw) / ${DRONE.rotorRadius.toFixed(3)};
  vSpeed = iRotor[k];
  vSpin = (k % 2 == 0 ? 1.0 : -1.0) * uTime * 21.0 + float(k);
  place(iPos.xyz + rotate(iRot, position));
}
`;

export const ROTOR_FRAGMENT = /* glsl */ `
in vec2 vDisc;
flat in float vSpeed;
flat in float vSpin;
void main() {
  float r = length(vDisc);
  if (r > 1.0) discard;
  float a = atan(vDisc.y, vDisc.x) + (vSpeed > 0.02 ? vSpin : 0.6);
  float across = abs(sin(a)) * r;
  float blade = cos(a) * cos(a) > 0.0 ? smoothstep(0.10, 0.05, across) : 0.0;
  float fast = smoothstep(0.05, 0.35, vSpeed);
  float smear = pow(abs(cos(a)), 6.0);
  float alpha = mix(blade * 0.95, 0.13 + 0.16 * smear + 0.25 * smoothstep(0.93, 0.99, r), fast) * smoothstep(1.0, 0.97, r);
  vec3 up = vec3(0.0, 1.0, 0.0);
  vec3 color = vec3(0.05) * ambient(up) + uKeyLight * 0.03 * max(uKey.y, 0.0);
  outColor = vec4(haze(color, vWorld) * alpha, alpha);
}
`;
