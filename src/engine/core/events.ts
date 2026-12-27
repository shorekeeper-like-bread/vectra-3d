export const EventType = {
  DRONE_STATIC: 0,
  DRONE_DRONE: 1,
  DRONE_VEHICLE: 2,
  VEHICLE_VEHICLE: 3,
  VEHICLE_STATIC: 4,
  NEAR_MISS: 5,
  DELIVERY: 6,
  DRONE_LOST: 7,
} as const;
export type EventType = (typeof EventType)[keyof typeof EventType];

export const EVENT_LABELS: readonly string[] = [
  'Drone hit structure',
  'Drone hit drone',
  'Drone hit vehicle',
  'Vehicle collision',
  'Vehicle hit structure',
  'Near miss',
  'Delivery completed',
  'Drone lost',
];

const CAPACITY = 256;

/** Fixed ring of the most recent collisions, near misses and mission events. Writing never allocates. */
export class EventRing {
  readonly type = new Uint8Array(CAPACITY);
  readonly tick = new Int32Array(CAPACITY);
  /** Entity indices; `b` is -1 for static geometry without an owner. */
  readonly a = new Int32Array(CAPACITY);
  readonly b = new Int32Array(CAPACITY);
  readonly x = new Float32Array(CAPACITY);
  readonly y = new Float32Array(CAPACITY);
  readonly z = new Float32Array(CAPACITY);
  /** Approach speed in m/s for collisions, separation in metres for near misses, 0 otherwise. */
  readonly magnitude = new Float32Array(CAPACITY);
  /** Events ever written, per type. */
  readonly totals = new Int32Array(EVENT_LABELS.length);
  written = 0;

  push(type: EventType, tick: number, a: number, b: number, x: number, y: number, z: number, magnitude: number): void {
    const i = this.written++ % CAPACITY;
    this.type[i] = type;
    this.tick[i] = tick;
    this.a[i] = a;
    this.b[i] = b;
    this.x[i] = x;
    this.y[i] = y;
    this.z[i] = z;
    this.magnitude[i] = magnitude;
    this.totals[type]++;
  }

  /** Visits up to `limit` events, newest first, passing ring slots. */
  recent(limit: number, fn: (slot: number) => void): void {
    const n = Math.min(limit, this.written, CAPACITY);
    for (let k = 1; k <= n; k++) fn((this.written - k) % CAPACITY);
  }

  clear(): void {
    this.written = 0;
    this.totals.fill(0);
  }
}
