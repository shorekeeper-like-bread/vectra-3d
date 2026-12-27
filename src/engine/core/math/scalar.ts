export const DEG2RAD = Math.PI / 180;
export const RAD2DEG = 180 / Math.PI;
export const TAU = Math.PI * 2;

export function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

export function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

export function smoothstep(edge0: number, edge1: number, x: number): number {
  const t = clamp((x - edge0) / (edge1 - edge0), 0, 1);
  return t * t * (3 - 2 * t);
}

/** Wraps an angle to (-PI, PI]. */
export function wrapAngle(a: number): number {
  const r = a - TAU * Math.floor((a + Math.PI) / TAU);
  return r === -Math.PI ? Math.PI : r;
}

/** Blend factor of an exact first-order low-pass with time constant `tau` over a step `h`. */
export function lowPassAlpha(h: number, tau: number): number {
  return tau <= 0 ? 1 : 1 - Math.exp(-h / tau);
}
