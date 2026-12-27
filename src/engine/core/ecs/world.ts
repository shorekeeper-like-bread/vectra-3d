import { Hasher } from '../hash';
import type { Json, MapCodec, Schema, SoAStore, StoreBase } from './store';
import { createStore, decodeNumber, encodeNumber, MapStore } from './store';

/** `generation << 20 | index`, always a non-negative 31-bit integer. */
export type Entity = number;
export const NULL_ENTITY: Entity = -1;

const INDEX_BITS = 20;
const INDEX_MASK = (1 << INDEX_BITS) - 1;
const GENERATION_MASK = 0x7ff;

export function indexOf(e: Entity): number {
  return e & INDEX_MASK;
}

export interface EntitySnapshot {
  readonly entity: Entity;
  readonly stores: Readonly<Record<string, readonly (number | string)[]>>;
  readonly maps: Readonly<Record<string, Json>>;
}

export interface WorldData {
  readonly entities: readonly number[];
  readonly generations: readonly (readonly [number, number])[];
  readonly stores: Readonly<Record<string, { readonly ids: readonly number[]; readonly fields: Readonly<Record<string, readonly (number | string)[]>> }>>;
  readonly maps: Readonly<Record<string, readonly (readonly [number, Json])[]>>;
}

/** Ascending list of the entity indices that own every store of the query. Allocation free unless the world changed. */
export class Query {
  indices = new Int32Array(64);
  count = 0;
  private seen = -1;

  constructor(private readonly world: World, private readonly stores: readonly StoreBase[]) {}

  refresh(): this {
    if (this.seen === this.world.version) return this;
    this.seen = this.world.version;
    this.count = 0;
    const { alive, highWater } = this.world;
    scan: for (let i = 0; i < highWater; i++) {
      if (alive[i] === 0) continue;
      for (const s of this.stores) if (s.present[i] === 0) continue scan;
      if (this.count === this.indices.length) {
        const next = new Int32Array(this.indices.length * 2);
        next.set(this.indices);
        this.indices = next;
      }
      this.indices[this.count++] = i;
    }
    return this;
  }
}

/**
 * Entity registry and component stores. The lowest free index is always reused, so entity ids depend only on which
 * entities exist, not on the order in which others were deleted. Undo, redo and scene loading rely on that.
 */
export class World {
  capacity: number;
  alive: Uint8Array;
  generation: Uint16Array;
  /** One past the highest index ever used. */
  highWater = 0;
  /** Bumped by every structural change; queries compare against it. */
  version = 0;
  private freeHint = 0;
  private readonly stores: StoreBase[] = [];
  private readonly maps: MapStore<unknown>[] = [];

  constructor(capacity = 1024) {
    this.capacity = capacity;
    this.alive = new Uint8Array(capacity);
    this.generation = new Uint16Array(capacity);
  }

  defineStore<S extends Schema>(name: string, schema: S, options: { transient?: boolean } = {}): SoAStore<S> {
    if (this.stores.some((s) => s.name === name)) throw new Error(`Store "${name}" is already defined`);
    const store = createStore(name, schema, this.capacity, options.transient ?? false);
    this.stores.push(store);
    return store;
  }

  defineMap<T>(name: string, codec: MapCodec<T>): MapStore<T> {
    const store = new MapStore(name, codec);
    this.maps.push(store);
    return store;
  }

  query(...stores: StoreBase[]): Query {
    return new Query(this, stores);
  }

  create(): Entity {
    let i = this.freeHint;
    while (i < this.capacity && this.alive[i] === 1) i++;
    if (i === this.capacity) this.grow(this.capacity * 2);
    this.freeHint = i + 1;
    return this.activate(i);
  }

  /** Removes an entity and invalidates every handle to it. */
  destroy(e: Entity): boolean {
    if (!this.revertCreate(e)) return false;
    const i = indexOf(e);
    this.generation[i] = (this.generation[i] + 1) & GENERATION_MASK;
    return true;
  }

  /** Undoes `create` completely: unlike `destroy` the slot keeps its generation, as if it had never been used. */
  revertCreate(e: Entity): boolean {
    if (!this.isAlive(e)) return false;
    const i = indexOf(e);
    for (const s of this.stores) s.present[i] = 0;
    for (const m of this.maps) m.delete(i);
    this.alive[i] = 0;
    this.freeHint = Math.min(this.freeHint, i);
    this.version++;
    return true;
  }

  isAlive(e: Entity): boolean {
    if (e < 0) return false;
    const i = indexOf(e);
    return i < this.capacity && this.alive[i] === 1 && this.generation[i] === e >>> INDEX_BITS;
  }

  /** Full id of the live entity at `index`. */
  entityAt(index: number): Entity {
    return (this.generation[index] << INDEX_BITS) | index;
  }

  /** Attaches a zeroed component and returns the entity index. */
  add(store: StoreBase, e: Entity): number {
    if (!this.isAlive(e)) throw new Error(`Entity ${e} is not alive`);
    const i = indexOf(e);
    store.present[i] = 1;
    for (const f of store.fieldNames) store.field(f)[i] = 0;
    this.version++;
    return i;
  }

  has(store: StoreBase, e: Entity): boolean {
    return this.isAlive(e) && store.present[indexOf(e)] === 1;
  }

  /** Copies every component of an entity, so a deletion can be reverted exactly. */
  snapshot(e: Entity): EntitySnapshot {
    if (!this.isAlive(e)) throw new Error(`Entity ${e} is not alive`);
    const i = indexOf(e);
    const stores: Record<string, (number | string)[]> = {};
    for (const s of this.stores) {
      if (s.present[i] === 1) stores[s.name] = s.fieldNames.map((f) => encodeNumber(s.field(f)[i]));
    }
    const maps: Record<string, Json> = {};
    for (const m of this.maps) {
      const v = m.get(i);
      if (v !== undefined) maps[m.name] = m.codec.encode(v);
    }
    return { entity: e, stores, maps };
  }

  /** Recreates or overwrites the entity of a snapshot under its original id. */
  restore(snap: EntitySnapshot): Entity {
    const i = indexOf(snap.entity);
    while (i >= this.capacity) this.grow(this.capacity * 2);
    if (this.alive[i] === 1 && this.entityAt(i) !== snap.entity) {
      throw new Error(`Cannot restore entity ${snap.entity}: its slot is in use`);
    }
    this.generation[i] = snap.entity >>> INDEX_BITS;
    this.activate(i);
    for (const s of this.stores) {
      const row = snap.stores[s.name];
      s.present[i] = row ? 1 : 0;
      if (row) s.fieldNames.forEach((f, k) => (s.field(f)[i] = decodeNumber(row[k])));
    }
    for (const m of this.maps) {
      const v = snap.maps[m.name];
      if (v === undefined) m.delete(i);
      else m.set(i, m.codec.decode(v));
    }
    return snap.entity;
  }

  clear(): void {
    this.alive.fill(0);
    this.generation.fill(0);
    for (const s of this.stores) s.present.fill(0);
    for (const m of this.maps) m.data.clear();
    this.highWater = 0;
    this.freeHint = 0;
    this.version++;
  }

  serialize(): WorldData {
    const entities: number[] = [];
    const generations: [number, number][] = [];
    for (let i = 0; i < this.highWater; i++) {
      if (this.alive[i] === 1) entities.push(this.entityAt(i));
      // Free slots keep their generation: a stale handle must stay stale after loading.
      else if (this.generation[i] > 0) generations.push([i, this.generation[i]]);
    }
    const stores: Record<string, { ids: number[]; fields: Record<string, (number | string)[]> }> = {};
    for (const s of this.stores) {
      if (s.transient) continue;
      const ids: number[] = [];
      for (let i = 0; i < this.highWater; i++) if (s.present[i] === 1) ids.push(i);
      const fields: Record<string, (number | string)[]> = {};
      for (const f of s.fieldNames) {
        const a = s.field(f);
        fields[f] = ids.map((i) => encodeNumber(a[i]));
      }
      stores[s.name] = { ids, fields };
    }
    const maps: Record<string, [number, Json][]> = {};
    for (const m of this.maps) {
      maps[m.name] = [...m.data.entries()].sort((a, b) => a[0] - b[0]).map(([i, v]) => [i, m.codec.encode(v)]);
    }
    return { entities, generations, stores, maps };
  }

  deserialize(data: WorldData): void {
    this.clear();
    for (const e of data.entities) {
      const i = indexOf(e);
      while (i >= this.capacity) this.grow(this.capacity * 2);
      this.generation[i] = e >>> INDEX_BITS;
      this.activate(i);
    }
    for (const [i, g] of data.generations) {
      while (i >= this.capacity) this.grow(this.capacity * 2);
      this.generation[i] = g;
      this.highWater = Math.max(this.highWater, i + 1);
    }
    for (const s of this.stores) {
      const src = data.stores[s.name];
      if (!src) continue;
      for (const i of src.ids) {
        if (this.alive[i] !== 1) throw new Error(`Scene data: component ${s.name} on missing entity ${i}`);
        s.present[i] = 1;
      }
      for (const f of s.fieldNames) {
        const column = src.fields[f];
        if (!column) throw new Error(`Scene data: missing column ${s.name}.${f}`);
        const a = s.field(f);
        src.ids.forEach((i, k) => (a[i] = decodeNumber(column[k])));
      }
    }
    for (const m of this.maps) {
      for (const [i, v] of data.maps[m.name] ?? []) m.set(i, m.codec.decode(v));
    }
    this.version++;
  }

  /** Hash of all persistent state. Equal hashes mean byte-identical worlds. */
  hash(h: Hasher = new Hasher()): string {
    for (let i = 0; i < this.highWater; i++) {
      if (this.alive[i] === 0) continue;
      h.u32(this.entityAt(i));
      for (let s = 0; s < this.stores.length; s++) {
        const store = this.stores[s];
        if (store.transient || store.present[i] === 0) continue;
        h.u32(0x1000 + s);
        for (const f of store.fieldNames) {
          const type = store.schema[f];
          const v = store.field(f)[i];
          if (type === 'i32' || type === 'u8') h.u32(v);
          else h.f64(v);
        }
      }
      for (const m of this.maps) {
        const v = m.get(i);
        if (v !== undefined) h.str(m.name).str(JSON.stringify(m.codec.encode(v)));
      }
    }
    return h.digest();
  }

  private activate(i: number): Entity {
    this.alive[i] = 1;
    this.highWater = Math.max(this.highWater, i + 1);
    this.version++;
    return this.entityAt(i);
  }

  private grow(capacity: number): void {
    if (capacity > INDEX_MASK + 1) throw new Error('World capacity exceeded');
    const alive = new Uint8Array(capacity);
    alive.set(this.alive);
    this.alive = alive;
    const generation = new Uint16Array(capacity);
    generation.set(this.generation);
    this.generation = generation;
    for (const s of this.stores) s.grow(capacity);
    this.capacity = capacity;
    this.version++;
  }
}
