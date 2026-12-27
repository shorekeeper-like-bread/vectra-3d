const ARRAYS = { f64: Float64Array, f32: Float32Array, i32: Int32Array, u8: Uint8Array } as const;

export type FieldType = keyof typeof ARRAYS;
export type Schema = Readonly<Record<string, FieldType>>;
export type FieldArray = Float64Array | Float32Array | Int32Array | Uint8Array;
export type Fields<S extends Schema> = { [K in keyof S]: InstanceType<(typeof ARRAYS)[S[K]]> };

/** Type-erased view of a store, used by the world for generic work (growth, snapshots, hashing). */
export interface StoreBase {
  readonly name: string;
  readonly schema: Schema;
  readonly fieldNames: readonly string[];
  /** Absent from hashes and saved scenes because it can be derived from other state. */
  readonly transient: boolean;
  present: Uint8Array;
  field(name: string): FieldArray;
  grow(capacity: number): void;
}

/**
 * Structure-of-arrays component storage addressed directly by entity index: `store.px[index]`. The arrays are replaced
 * when the world grows, so systems read them from the store at the start of every run.
 */
export type SoAStore<S extends Schema> = StoreBase & Fields<S>;

export function createStore<S extends Schema>(name: string, schema: S, capacity: number, transient: boolean): SoAStore<S> {
  const fields: Record<string, FieldArray> = {};
  const fieldNames = Object.keys(schema);
  for (const f of fieldNames) fields[f] = new ARRAYS[schema[f]](capacity);
  const store = {
    name,
    schema,
    fieldNames,
    transient,
    present: new Uint8Array(capacity),
    field: (f: string): FieldArray => (store as unknown as Record<string, FieldArray>)[f],
    grow(next: number): void {
      const self = store as unknown as Record<string, FieldArray>;
      for (const f of fieldNames) {
        const bigger = new ARRAYS[schema[f]](next);
        bigger.set(self[f]);
        self[f] = bigger;
      }
      const present = new Uint8Array(next);
      present.set(store.present);
      store.present = present;
    },
    ...fields,
  };
  return store as unknown as SoAStore<S>;
}

export type Json = null | boolean | number | string | Json[] | { [key: string]: Json };

export interface MapCodec<T> {
  encode(value: T): Json;
  decode(data: Json): T;
}

/** Sparse component for variable-length data such as paths and routes. */
export class MapStore<T> {
  readonly data = new Map<number, T>();

  constructor(readonly name: string, readonly codec: MapCodec<T>) {}

  get(index: number): T | undefined {
    return this.data.get(index);
  }

  set(index: number, value: T): void {
    this.data.set(index, value);
  }

  delete(index: number): void {
    this.data.delete(index);
  }
}

/** JSON cannot represent −0, ∞ or NaN; they are written as strings so a round trip is bit exact. */
export function encodeNumber(v: number): number | string {
  return Object.is(v, -0) || !Number.isFinite(v) ? (Object.is(v, -0) ? '-0' : String(v)) : v;
}

export function decodeNumber(v: Json | undefined): number {
  if (typeof v === 'number') return v;
  if (typeof v === 'string') {
    const n = Number(v);
    if (v === 'NaN' || !Number.isNaN(n)) return n;
  }
  throw new Error(`Invalid number in scene data: ${JSON.stringify(v)}`);
}
