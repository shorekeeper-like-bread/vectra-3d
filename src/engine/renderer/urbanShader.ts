import { BoxRole, BuildingStyle, District } from '../procedural/building';

/** One box of a building: the colliders of the physics, with role, style and seed. */
export const BUILDING_VERTEX = /* glsl */ `
in vec3 position;
in vec3 normal;
/** Centre, and height of the box's base above that of its building. */
in vec4 iCenter;
/** Half size, and number of the box within its building. */
in vec4 iHalf;
/** Sine and cosine of the heading, role + 8 style + 64 district. */
in vec3 iLook;
in int iSeed;
out vec2 vFace;
flat out vec2 vSize;
flat out vec3 vNormal;
flat out vec3 vAcross;
flat out ivec3 vKind;
flat out uint vHouse;
flat out uint vSeed;
flat out float vBase;

vec3 turn(vec3 p) { return vec3(p.x * iLook.y + p.z * iLook.x, p.y, -p.x * iLook.x + p.z * iLook.y); }

void main() {
  vec3 p = position * iHalf.xyz;
  vec3 across = abs(normal.y) > 0.5 ? vec3(1.0, 0.0, 0.0) : cross(vec3(0.0, 1.0, 0.0), normal);
  float width = dot(abs(across), iHalf.xyz);
  vFace = abs(normal.y) > 0.5 ? p.xz + iHalf.xz : vec2(dot(p, across) + width, p.y + iHalf.y);
  vSize = 2.0 * (abs(normal.y) > 0.5 ? iHalf.xz : vec2(width, iHalf.y));
  vNormal = turn(normal);
  vAcross = turn(across);
  int k = int(iLook.z + 0.5);
  vKind = ivec3(k & 7, (k >> 3) & 7, k >> 6);
  vHouse = uint(iSeed);
  vSeed = vHouse + uint(iHalf.w) * 7331u + (abs(normal.y) > 0.5 ? 0u : uint(int(dot(normal, vec3(1.0, 0.0, 2.0)) * 101.0) + 1000));
  vBase = iCenter.w;
  place(iCenter.xyz + turn(p));
}
`;

export const BUILDING_FRAGMENT = /* glsl */ `
in vec2 vFace;
flat in vec2 vSize;
flat in vec3 vNormal;
flat in vec3 vAcross;
flat in ivec3 vKind;
flat in uint vHouse;
flat in uint vSeed;
flat in float vBase;

const int PODIUM = ${BoxRole.PODIUM};
const int BODY = ${BoxRole.BODY};
const int MECHANICAL = ${BoxRole.MECHANICAL};
const int HELIPAD = ${BoxRole.HELIPAD};
const int ANTENNA = ${BoxRole.ANTENNA};

/** Random number of this side of the building, and of the whole building. */
float side(int k) { return unit(pcg(vSeed + uint(k) * 7919u)); }
float house(int k) { return unit(pcg(vHouse + uint(k) * 104729u)); }

struct Facade {
  float pitch;
  float storey;
  vec2 open;
  float recess;
  int span;
  vec3 wall;
  float roughness;
  float metal;
  vec3 glass;
  float f0;
};

Facade facade() {
  float r = house(1);
  float t = house(2);
  int system = vKind.z == ${District.CBD} ? (r < 0.55 ? 0 : r < 0.8 ? 2 : 1)
    : vKind.z == ${District.MIDRISE} ? (r < 0.22 ? 0 : r < 0.58 ? 1 : r < 0.8 ? 2 : 3)
    : vKind.z == ${District.VERTIPORT} ? 1 : (r < 0.2 ? 1 : 3);
  if (vKind.y == ${BuildingStyle.HOUSE}) system = 3;
  if (vKind.y == ${BuildingStyle.SETBACK} && system == 0) system = 2;
  Facade f;
  if (system == 0) {
    vec3 tint = t < 0.4 ? vec3(0.62, 0.78, 0.86) : t < 0.7 ? vec3(0.66, 0.82, 0.78) : t < 0.88 ? vec3(0.8, 0.82, 0.84) : vec3(0.86, 0.72, 0.55);
    f = Facade(1.6, 3.8, vec2(0.93, 0.9), 0.06, 3, mix(vec3(0.12), vec3(0.5), step(0.62, house(3))), 0.4, 0.6, tint, 0.34);
  } else if (system == 1) {
    vec3 wall = house(4) > 0.75 ? vec3(0.5, 0.42, 0.33) : mix(vec3(0.62, 0.61, 0.58), vec3(0.36, 0.37, 0.39), t);
    f = Facade(2.4, 3.6, vec2(0.96, 0.52), 0.22, 2, wall, 0.75, 0.0, vec3(0.72, 0.8, 0.82), 0.14);
  } else if (system == 2) {
    vec3 wall = house(4) > 0.8 ? vec3(0.17, 0.16, 0.16) : mix(vec3(0.58, 0.52, 0.43), vec3(0.44, 0.42, 0.4), t);
    f = Facade(2.9, 3.8, vec2(0.6, 0.82), 0.42, 2, wall, 0.8, 0.0, vec3(0.7, 0.78, 0.82), 0.14);
  } else {
    vec3 wall = t < 0.34 ? vec3(0.36, 0.17, 0.11) : t < 0.52 ? vec3(0.45, 0.27, 0.17) : t < 0.74 ? vec3(0.66, 0.62, 0.54) : t < 0.88 ? vec3(0.56, 0.47, 0.34) : vec3(0.42, 0.45, 0.46);
    f = Facade(3.0, 3.1, vec2(0.46, 0.52), 0.24, 1, wall * (0.85 + 0.3 * house(5)), 0.88, 0.0, vec3(0.75, 0.82, 0.84), 0.08);
  }
  return f;
}

vec3 lampTint(float h) { return h < 0.5 ? vec3(1.0, 0.7, 0.4) : h < 0.85 ? vec3(1.0, 0.82, 0.6) : vec3(0.82, 0.9, 1.0); }

/** Colour of the room behind a window. p: entry point in the room (x across, y up), d: view ray with z pointing inwards. */
vec3 room(vec3 p, vec3 d, vec3 size, ivec2 id, float lit, vec3 tint, vec3 day) {
  vec3 wall = vec3(d.x > 0.0 ? size.x : 0.0, d.y > 0.0 ? size.y : 0.0, size.z);
  vec3 t = (wall - p) / (abs(d) * sign(d + 1e-9) + 1e-6 * sign(d + 1e-9));
  float s = min(t.x, min(t.y, t.z));
  vec3 q = p + d * s;
  float h = hash(ivec3(id, 7));
  vec3 paint = mix(vec3(0.62, 0.6, 0.56), h < 0.5 ? vec3(0.5, 0.42, 0.34) : vec3(0.42, 0.5, 0.55), hash(ivec3(id, 9)));
  vec3 color;
  float lamp = 0.0;
  if (s == t.y) {
    color = d.y > 0.0 ? vec3(0.8) : vec3(0.26, 0.2, 0.15);
    vec2 g = abs(fract(q.xz / vec2(1.6, 1.8)) - 0.5);
    lamp = d.y > 0.0 ? step(g.x, 0.14) * step(g.y, 0.34) : 0.0;
  } else {
    color = paint;
    // Furniture and pictures as flat silhouettes against the walls.
    float along = s == t.z ? q.x : q.z + 7.0;
    float piece = hash(ivec3(id * 13 + int(floor(along / 0.9)), 3));
    if (q.y < 0.5 + piece * 1.3) color *= 0.35;
    else if (piece > 0.7 && q.y > 1.4 && q.y < 2.1 && abs(fract(along / 0.9) - 0.5) < 0.33) color = mix(vec3(0.4), vec3(piece, hash(ivec3(id, 21)), 0.35), 0.45);
  }
  float depth = q.z / size.z;
  vec3 light = tint * (lit * (0.45 + 0.55 * q.y / size.y) * 1.25);
  return color * (light + day * (0.8 * exp(-2.0 * depth))) + tint * (lamp * lit * 3.0);
}

vec4 wallSide(vec3 v) {
  Facade f = facade();
  vec3 n = vNormal;
  float y = vFace.y;
  bool shops = vBase < 0.5 && vSize.y > 7.5 && vKind.y != ${BuildingStyle.HOUSE} && (vKind.x == PODIUM || vKind.z <= ${District.MIDRISE});
  float ground = shops ? 4.4 : 0.0;
  float columns = max(1.0, round(vSize.x / f.pitch));
  float rows = max(1.0, round((vSize.y - ground) / f.storey));
  vec2 cell = vec2(vSize.x / columns, (vSize.y - ground) / rows);
  vec2 c = vec2(vFace.x / cell.x, (y - ground) / cell.y);
  bool shop = shops && y < ground;
  if (shop) {
    cell = vec2(vSize.x / max(1.0, round(vSize.x / 4.0)), ground);
    c = vec2(vFace.x / cell.x, y / ground);
    f.open = vec2(0.9, 0.74);
    f.recess = 0.3;
    f.span = 1;
    f.f0 = 0.06;
  }
  vec2 pixel = vec2(length(vec2(dFdx(vFace.x), dFdy(vFace.x))), length(vec2(dFdx(y), dFdy(y))));
  float footprint = max(pixel.x / cell.x, pixel.y / cell.y);
  float far = smoothstep(0.25, 0.6, footprint);

  ivec2 id = ivec2(floor(c)) + ivec2(0, shop ? -9 : 0);
  vec2 q = (fract(c) - 0.5) * cell;
  if (shop) q.y += 0.25;
  vec2 open = 0.5 * f.open * cell;
  ivec2 key = ivec2(id.x / f.span, id.y) + ivec2(int(vSeed & 65535u), int(vSeed >> 16u));

  // How much of the window is seen through its frame, and the point where the ray meets the glass.
  vec3 d = vec3(dot(-v, vAcross), -v.y, dot(v, n));
  vec2 glassAt = q + d.xy / max(d.z, 0.08) * f.recess;
  vec2 soft = max(pixel, vec2(1e-3));
  vec2 hole = clamp((open - abs(q)) / soft + 0.5, 0.0, 1.0);
  vec2 pane = clamp((open - abs(glassAt)) / soft + 0.5, 0.0, 1.0);
  float opening = mix(hole.x * hole.y, f.open.x * f.open.y, far);
  float glass = mix(hole.x * hole.y * pane.x * pane.y, f.open.x * f.open.y * 0.9, far);
  // A thin frame inside every opening.
  vec2 bar = abs(abs(glassAt) - open + 0.05);
  float frame = far > 0.5 || shop ? 0.0 : (1.0 - far) * max(stripe(bar.x, 0.05, soft.x), stripe(bar.y, 0.05, soft.y));

  float dirt = 0.9 + 0.2 * noise(vFace * vec2(0.4, 0.13) + side(3) * 50.0);
  vec3 albedo = f.wall * dirt * mix(1.0, 0.62, opening * (1.0 - glass));
  if (f.pitch == 3.0 && footprint < 0.12 && f.wall.r > f.wall.g * 1.5) {
    // Brick courses.
    vec2 b = vec2(vFace.x / 0.24 + 0.5 * floor(y / 0.08), y / 0.08);
    float joint = min(1.0, stripe(fract(b.y) - 0.5, 0.42, pixel.y / 0.08) * stripe(fract(b.x) - 0.5, 0.46, pixel.x / 0.24));
    albedo *= mix(1.0, mix(1.25, 0.85 + 0.3 * hash(ivec2(floor(b))), joint), 1.0 - smoothstep(0.04, 0.12, footprint));
  }
  float edge = y < 0.6 && vBase < 0.5 ? 0.7 : 1.0;
  float lit = shadow(vWorld, n);
  vec3 color = vec3(0.0);
  if (glass < 0.999) color = shade(Surface(albedo * edge, f.roughness, f.metal, n, 1.0), vWorld, lit) * (1.0 - glass);
  float weight = 0.0;

  if (glass > 0.001) {
    float h = hash(ivec3(key, 1));
    float busy = shop ? 0.9 : vKind.z == ${District.RESIDENTIAL} || vKind.z == ${District.VERTIPORT} ? uOccupancy : uOccupancy * (0.35 + 1.1 * hash(ivec3(id.y / 2, int(vSeed & 255u), 5)));
    float on = step(hash(ivec3(key, 2)), busy) * smoothstep(h * 0.85, h * 0.85 + 0.12, uNight);
    vec3 tint = lampTint(hash(ivec3(key, 4)));
    vec3 day = ambient(n) * 0.8 + uKeyLight * (0.05 * lit * max(dot(n, uKey), 0.0));
    vec3 mean = tint * on * 0.42 + day * 0.12;
    vec3 inside = mean;
    if (far < 0.99) {
      vec3 size = vec3(cell.x * float(f.span), cell.y, shop ? 7.0 : 4.6);
      vec3 p = vec3((float(id.x % f.span) + 0.5) * cell.x + glassAt.x, glassAt.y + 0.5 * cell.y, 0.0);
      inside = room(clamp(p, vec3(0.01), size - 0.01), normalize(d), size, key, on, tint, day);
      float drop = hash(ivec3(id, 6));
      drop = !shop && drop < 0.4 ? drop * 2.0 : 0.0;
      float down = (open.y - glassAt.y) / (2.0 * open.y);
      if (down < drop) inside = vec3(0.55, 0.53, 0.5) * (0.8 + 0.2 * step(0.5, fract(glassAt.y * 14.0))) * (day * 0.55 + tint * on * 0.5);
      inside = mix(inside, mean, far);
    }
    if (footprint > 0.5) {
      // Neighbouring windows melt into groups that keep some life of their own.
      float group = 0.4 + 1.2 * hash(ivec3(ivec2(c / 6.0), 8));
      vec3 crowd = vec3(1.0, 0.78, 0.52) * (busy * smoothstep(0.1, 0.8, uNight) * 0.42 * mix(group, 1.0, smoothstep(2.0, 5.0, footprint))) + day * 0.12;
      inside = mix(inside, crowd, smoothstep(0.5, 1.0, footprint));
    }
    vec3 bent = normalize(n + (vAcross * (hash(ivec3(id, 14)) - 0.5) + vec3(0.0, hash(ivec3(id, 15)) - 0.5, 0.0)) * 0.022 * (1.0 - far));
    float nv = max(dot(bent, v), 0.02);
    float fresnel = f.f0 + (1.0 - f.f0) * pow(1.0 - nv, 5.0);
    float seen = visibility(vWorld + n * 5.0);
    vec3 r = reflect(-v, bent);
    vec3 half_ = normalize(uKey + v);
    float glint = min(specular(max(dot(bent, half_), 0.0), nv, max(dot(bent, uKey), 1e-3), 0.13), 40.0) * max(dot(bent, uKey), 0.0) * lit;
    vec3 mirror = (reflected(r, 0.05, seen) + uKeyLight * glint * 0.5) * mix(vec3(1.0), f.glass, f.f0 * 3.0);
    vec3 pane3 = inside * f.glass * (1.0 - fresnel) + mirror * fresnel;
    pane3 = mix(pane3, shade(Surface(mix(vec3(0.12), f.wall, 0.4), 0.5, 0.3, n, 1.0), vWorld, lit), frame * 0.9);
    color += pane3 * glass;
    weight = glass * smoothstep(0.25, 1.4, luminance(inside)) * 0.55;
  }
  if (shop) {
    // Signs above the shops.
    float s = hash(ivec3(id.x, int(vSeed & 65535u), 31));
    float band = stripe(y - 3.95, 0.24, pixel.y) * stripe(q.x, open.x * (0.4 + 0.5 * s), pixel.x) * step(0.35, s);
    vec3 sign_ = 0.55 + 0.45 * cos(6.283 * (s * 3.7 + vec3(0.0, 0.33, 0.67)));
    color = mix(color, sign_ * (ambient(n) * 0.5 + (0.1 + uNight) * 1.3), band);
    weight = max(weight, band * uNight * 0.8);
  }
  return vec4(color, weight);
}

vec4 roof(vec3 v) {
  vec3 n = vec3(0.0, 1.0, 0.0);
  float lit = shadow(vWorld, n);
  vec2 e = 0.5 * vSize - abs(vFace - 0.5 * vSize);
  float rim = min(e.x, e.y);
  vec2 px = fwidth(vFace);
  float pixel = max(px.x, px.y);
  vec3 emission = vec3(0.0);
  float weight = 0.0;
  vec3 albedo;
  float roughness = 0.9;
  if (vKind.x == HELIPAD) {
    vec2 p = vFace - 0.5 * vSize;
    float scale = min(vSize.x, vSize.y) / 8.0;
    float r = length(p) / scale;
    pixel /= scale;
    p /= scale;
    float ring = stripe(r - 3.1, 0.17, pixel);
    float h = max(max(stripe(p.x - 0.75, 0.16, pixel), stripe(p.x + 0.75, 0.16, pixel)) * step(abs(p.y), 1.25), stripe(p.y, 0.16, pixel) * step(abs(p.x), 0.75));
    albedo = mix(vec3(0.1, 0.13, 0.16), vec3(0.85, 0.62, 0.08), ring);
    albedo = mix(albedo, vec3(0.85), h);
    albedo = mix(albedo, vec3(0.75), stripe(rim - 0.12, 0.1, pixel * scale));
    float angle = atan(p.y, p.x) / 0.7854;
    float bulb = smoothstep(0.16 + pixel, 0.05, length(vec2(r - 3.65, (fract(angle) - 0.5) * 2.87)));
    emission = vec3(0.15, 1.0, 0.45) * bulb * uNight * 4.0;
    weight = bulb * uNight;
    roughness = 0.7;
  } else if (vKind.x == MECHANICAL) {
    vec2 g = vFace / vec2(vSize.x / max(1.0, round(vSize.x / 2.2)), vSize.y / max(1.0, round(vSize.y / 2.2)));
    float fan = length(fract(g) - 0.5);
    float has = step(0.45, hash(ivec3(ivec2(floor(g)), int(vSeed & 65535u))));
    albedo = vec3(0.3, 0.305, 0.31) * (0.9 + 0.2 * noise(vFace * 0.8));
    albedo = mix(albedo, vec3(0.11), has * smoothstep(0.38, 0.35, fan) * (0.8 + 0.2 * sin(atan(fract(g.y) - 0.5, fract(g.x) - 0.5) * 5.0)));
    roughness = 0.55;
  } else {
    float t = house(6);
    albedo = t < 0.3 ? vec3(0.4, 0.4, 0.39) : t < 0.75 ? vec3(0.2, 0.2, 0.21) : vec3(0.3, 0.26, 0.22);
    albedo *= 0.8 + 0.4 * noise(vFace * 0.7) * noise(vFace * 0.09 + 40.0) + 0.1;
    if (vKind.z >= ${District.RESIDENTIAL} && t > 0.62 && vKind.x == BODY) {
      albedo = mix(vec3(0.07, 0.12, 0.035), vec3(0.14, 0.15, 0.05), noise(vFace * 1.3)) * smoothstep(0.7, 1.0, rim) + 0.3 * smoothstep(1.0, 0.7, rim);
    }
    albedo = mix(albedo, vec3(0.42), stripe(rim - 0.2, 0.22, pixel));
    if (vKind.y == ${BuildingStyle.VERTIPORT}) albedo = mix(vec3(0.27, 0.28, 0.3), vec3(0.8, 0.6, 0.1), stripe(rim - 0.9, 0.12, pixel));
  }
  albedo *= 1.0 - 0.35 * uWet;
  roughness = mix(roughness, 0.3, uWet * smoothstep(0.35, 0.6, noise(vFace * 0.35)));
  return vec4(shade(Surface(albedo, roughness, 0.0, n, smoothstep(-0.8, 1.2, rim)), vWorld, lit) + emission, weight);
}

vec4 plain(vec3 v) {
  float lit = shadow(vWorld, vNormal);
  float pixel = max(fwidth(vFace.y), 1e-4);
  vec3 emission = vec3(0.0);
  float weight = 0.0;
  Surface s = Surface(vec3(0.4), 0.6, 0.2, vNormal, 1.0);
  if (vKind.x == ANTENNA) {
    float band = step(0.5, fract(vFace.y / 5.0));
    s.albedo = mix(vec3(0.75), vec3(0.6, 0.06, 0.04), mix(band, 0.5, smoothstep(0.5, 2.0, pixel)));
  } else if (vKind.x == MECHANICAL) {
    float slat = mix(0.5 + 0.5 * sin(vFace.y * 22.0), 0.5, smoothstep(0.06, 0.16, pixel));
    s.albedo = vec3(0.36, 0.37, 0.38) * (0.55 + 0.6 * slat);
  } else if (vKind.x == HELIPAD) {
    s.albedo = vec3(0.5, 0.42, 0.1);
  } else {
    // Vertiport hall: concrete with a glazed storey and a coloured band.
    s.albedo = vec3(0.5, 0.51, 0.52) * (0.9 + 0.2 * noise(vFace * 0.5));
    float band = stripe(vFace.y - vSize.y + 1.1, 0.35, pixel);
    s.albedo = mix(s.albedo, vec3(0.05, 0.42, 0.5), band);
    emission = vec3(0.05, 0.75, 0.95) * band * uNight * 0.9;
    weight = band * uNight * 0.5;
  }
  return vec4(shade(s, vWorld, lit) + emission, weight);
}

void main() {
  vec3 v = normalize(cameraPosition - vWorld);
  vec4 c = abs(vNormal.y) > 0.5 ? roof(v)
    : vKind.x == PODIUM || vKind.x == BODY ? wallSide(v)
    : vKind.x == ${BoxRole.DECK} && vFace.y < vSize.y - 2.2 ? wallSide(v) : plain(v);
  emit(c.rgb, vWorld, c.a);
}
`;

/** Kinds of ground, stored per vertex. */
export const GroundKind = { ROAD: 0, JUNCTION: 1, BLOCK: 2, KERB: 3, QUAY: 4 } as const;

export const GROUND_VERTEX = /* glsl */ `
in vec3 position;
in vec3 normal;
in vec2 aPlace;
in vec4 aInfo;
in float aKind;
out vec2 vPlace;
out vec3 vNormal;
flat out vec4 vInfo;
flat out int vKind;
void main() {
  vPlace = aPlace;
  vInfo = aInfo;
  vKind = int(aKind + 0.5);
  vNormal = normal;
  place(position);
}
`;

const MIRROR = /* glsl */ `
vec3 mirrored(vec3 world, vec2 shift, float lod) {
  vec4 q = uMirrorMatrix * vec4(world, 1.0);
  return textureLod(uMirror, clamp(q.xy / q.w + shift, 0.002, 0.998), lod).rgb;
}
`;

export const GROUND_FRAGMENT = MIRROR + /* glsl */ `
in vec2 vPlace;
in vec3 vNormal;
flat in vec4 vInfo;
flat in int vKind;
/** Centre lines of the streets that the park has replaced: two along Z, two along X. */
uniform vec4 uPark;

float dash(float along, float on, float period, float pixel) {
  float f = abs(fract(along / period) - 0.5) * period;
  return mix(clamp((on * 0.5 - f) / pixel + 0.5, 0.0, 1.0), on / period, smoothstep(period * 0.3, period, pixel));
}

void main() {
  vec3 n = normalize(vNormal);
  vec2 w = vWorld.xz;
  vec2 pw = fwidth(w);
  float pixel = max(max(pw.x, pw.y), 1e-3);
  float fine = 1.0 - smoothstep(0.05, 0.4, pixel);
  vec3 albedo;
  float roughness = 0.92;
  float flatness = 0.0;
  float paint = 0.0;
  vec3 paintColor = vec3(0.72);

  if (vKind <= ${GroundKind.JUNCTION}) {
    flatness = 1.0;
    float patches = noise(w * 0.09) * 0.6 + noise(w * 0.7) * 0.4;
    albedo = vec3(0.098, 0.099, 0.102) * (0.75 + 0.6 * patches);
    albedo *= 1.0 + fine * 0.55 * (hash(ivec2(floor(w * 24.0))) - 0.5);
  }
  if (vKind == ${GroundKind.ROAD}) {
    // vPlace: metres to the right of the centre line, metres along. vInfo: half width, length, lanes, signals at the ends.
    float x = vPlace.x;
    float s = vPlace.y;
    vec2 pp = fwidth(vPlace);
    float hw = vInfo.x;
    int signals = int(vInfo.w + 0.5);
    float atEnd = x > 0.0 ? vInfo.y - s : s;
    bool signalled = x > 0.0 ? (signals & 1) != 0 : (signals & 2) != 0;
    // Tyre tracks.
    float lane = abs(fract(abs(x) / 3.5) - 0.5) * 3.5;
    albedo *= 1.0 - 0.18 * smoothstep(0.35, 0.0, abs(lane - 0.8));
    float gap = 0.35;
    float solid = max(dash(s, 3.0, 9.0, pp.y), step(min(s, vInfo.y - s), 14.0));
    if (vInfo.z > 1.5) {
      paint = max(stripe(abs(x) - 0.16, 0.06, pp.x), stripe(abs(x) - 3.5, 0.06, pp.x) * solid);
      if (abs(x) < 0.5) paintColor = vec3(0.75, 0.5, 0.08);
    } else paint = stripe(x, 0.06, pp.x) * solid;
    paint = max(paint, stripe(abs(x) - hw + gap, 0.05, pp.x));
    if (signalled) paint = max(paint, stripe(atEnd - 0.5, 0.22, pp.y) * step(abs(x), hw - gap) * step(0.2, abs(x)));
  } else if (vKind == ${GroundKind.JUNCTION}) {
    // vPlace: metres from the centre. vInfo: half widths of the streets, arms, more than two arms.
    vec2 p = vPlace;
    vec2 a = abs(p);
    int arms = int(vInfo.z + 0.5);
    bool alongZ = a.y - vInfo.y > a.x - vInfo.x;
    int arm = alongZ ? (p.y > 0.0 ? 0 : 2) : (p.x > 0.0 ? 1 : 3);
    float out_ = alongZ ? a.y - vInfo.y : a.x - vInfo.x;
    float across = alongZ ? p.x : p.y;
    float hw = alongZ ? vInfo.x : vInfo.y;
    if (vInfo.w > 0.5 && (arms & (1 << arm)) != 0) {
      vec2 pp = fwidth(p);
      paint = dash(across, 0.5, 1.0, max(pp.x, pp.y)) * step(3.8, out_) * step(out_, 6.8) * step(abs(across), hw - 0.3);
    }
  } else if (vKind == ${GroundKind.BLOCK}) {
    // vPlace: metres from the centre of the block. vInfo: half size, district, random number.
    vec2 q = abs(vPlace) - vInfo.xy + 7.0;
    float rim = 7.0 - (length(max(q, 0.0)) + min(max(q.x, q.y), 0.0));
    int district = int(vInfo.z + 0.5);
    float slab = 0.6;
    vec2 t = w / slab;
    float joint = 1.0 - (1.0 - stripe(fract(t.x) - 0.5, 0.02 / slab, pixel / slab)) * (1.0 - stripe(fract(t.y) - 0.5, 0.02 / slab, pixel / slab));
    vec3 pavement = vec3(0.32, 0.315, 0.3) * (0.82 + 0.3 * noise(w * 0.35)) * (1.0 + fine * 0.16 * (hash(ivec2(floor(t))) - 0.5)) * (1.0 - 0.45 * joint * fine);
    vec3 grass = mix(vec3(0.045, 0.085, 0.022), vec3(0.1, 0.125, 0.04), noise(w * 0.23) * 0.6 + noise(w * 1.9) * 0.4) * (1.0 + fine * 0.5 * (noise(w * 9.0) - 0.5));
    if (district == ${District.PARK}) {
      vec2 toX = abs(w.xx - uPark.xy);
      vec2 toZ = abs(w.yy - uPark.zw);
      float dx = min(toX.x, toX.y);
      float dz = min(toZ.x, toZ.y);
      float path = min(min(dx, dz) - 3.1, length(vec2(dx, dz)) - 9.0);
      // A winding footpath through the lawns.
      path = min(path, abs(noise(w * 0.022 + 9.0) - 0.5) * 34.0 - 0.9);
      vec3 gravel = vec3(0.4, 0.34, 0.25) * (0.8 + 0.35 * noise(w * 6.0));
      albedo = mix(gravel, grass, smoothstep(-pixel, pixel + 0.1, path));
      albedo = mix(albedo, pavement, smoothstep(4.0 + pixel, 4.0, rim));
    } else {
      vec3 inner = pavement * vec3(0.88, 0.86, 0.84);
      if (district == ${District.RESIDENTIAL}) inner = mix(grass, pavement * 0.9, smoothstep(0.46, 0.5, noise(w * 0.12 + vInfo.w * 40.0)));
      else if (district == ${District.CBD}) inner = mix(vec3(0.42, 0.39, 0.35), vec3(0.2), step(0.5, fract((w.x + w.y) / 6.0)) * 0.35) * (0.9 + 0.2 * noise(w));
      albedo = mix(inner, pavement, smoothstep(4.0 + pixel, 4.0, rim));
    }
    albedo = mix(albedo, vec3(0.45, 0.44, 0.42), smoothstep(0.32 + pixel, 0.3, rim));
    roughness = 0.86;
    flatness = 0.55;
  } else albedo = vKind == ${GroundKind.KERB} ? vec3(0.38, 0.375, 0.36) : vec3(0.27, 0.26, 0.24) * (0.8 + 0.4 * noise(vec2(w.x + w.y, vWorld.y * 3.0) * 0.8));

  // Worn paint.
  paint *= 0.72 + 0.28 * smoothstep(0.25, 0.5, noise(w * 2.3));
  albedo = mix(albedo, paintColor, paint);

  float puddle = 0.0;
  float film = uWet * flatness;
  if (film > 0.0) {
    puddle = film * smoothstep(0.5, 0.62, fbm(w * 0.16 + 3.0));
    albedo *= 1.0 - 0.45 * film;
    roughness = mix(roughness, 0.45, film);
  }
  float lit = shadow(vWorld, n);
  vec3 color = shade(Surface(albedo * (1.0 - 0.5 * puddle), roughness, 0.0, n, 1.0), vWorld, lit);
  if (film > 0.0) {
    vec3 v = normalize(cameraPosition - vWorld);
    float fresnel = 0.02 + 0.98 * pow(1.0 - max(v.y, 0.0), 5.0);
    float ripple = uRain * fine;
    vec2 wave = vec2(noise(vec3(w * 7.0, uTime * 6.0)), noise(vec3(w * 7.0 + 31.0, uTime * 6.0))) - 0.5;
    vec2 grain = vec2(hash(ivec2(gl_FragCoord.xy)) - 0.5, hash(ivec2(gl_FragCoord.yx) + 7) - 0.5);
    vec3 still = mirrored(vWorld, wave * 0.012 * ripple, 0.0);
    // Wet asphalt smears its reflection along the line of sight.
    vec3 smeared = vec3(0.0);
    for (int i = 0; i < 4; i++) smeared += mirrored(vWorld, vec2(grain.x * 0.008, (float(i) - 1.5 + grain.y) * 0.022), 2.0);
    color += mix(smeared * 0.25 * 0.75, still, puddle) * mix(fresnel, 0.06 + 0.94 * fresnel, 0.6) * film * mix(0.75, 1.0, puddle);
  }
  emit(color, vWorld, 0.0);
}
`;

export const WATER_VERTEX = /* glsl */ `
in vec3 position;
void main() { place(position); }
`;

export const WATER_FRAGMENT = MIRROR + /* glsl */ `
vec2 slope(vec2 p, float t) {
  const float e = 0.35;
  float a = noise(vec3(p, t));
  return vec2(noise(vec3(p + vec2(e, 0.0), t)) - a, noise(vec3(p + vec2(0.0, e), t)) - a) / e;
}
void main() {
  vec2 w = vWorld.xz;
  vec3 v = cameraPosition - vWorld;
  float d = length(v);
  v /= d;
  float detail = exp(-d / 500.0);
  vec2 s = slope(w * 0.06 + uTime * vec2(0.05, 0.03), uTime * 0.18) * 0.10
    + slope(w * 0.23 - uTime * vec2(0.09, 0.05), uTime * 0.35) * 0.11 * mix(0.35, 1.0, detail)
    + slope(w * 0.9 + uTime * vec2(0.2, -0.12), uTime * 0.7) * 0.10 * detail * detail * (1.0 + uRain);
  vec3 n = normalize(vec3(-s.x, 1.0, -s.y));
  float nv = max(dot(n, v), 0.0);
  float fresnel = 0.02 + 0.98 * pow(1.0 - nv, 5.0) * 0.85;
  float lit = shadow(vWorld, vec3(0.0, 1.0, 0.0));
  float seen = visibility(vWorld);
  vec3 body = vec3(0.012, 0.045, 0.055) * (ambient(vec3(0.0, 1.0, 0.0)) * seen + uKeyLight * (0.25 * lit * max(uKey.y, 0.0))) * 2.2;
  vec3 mirror = mirrored(vWorld, s * vec2(0.22, 0.45) * (40.0 / (40.0 + d * 0.25)), 1.0);
  vec3 h = normalize(uKey + v);
  float glint = min(specular(max(dot(n, h), 0.0), max(nv, 0.02), max(dot(n, uKey), 1e-3), 0.22), 30.0) * lit;
  emit(mix(body, mirror, fresnel) + uKeyLight * glint * 0.05 * max(uKey.y, 0.0), vWorld, 0.0);
}
`;
