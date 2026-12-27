/**
 * Binary min-heap of integer ids with decrease-key. Keys live in `key[id]` and are written by the caller before `update`,
 * so no number crosses a call. Equal keys are ordered by id, which makes every search deterministic.
 */
export class IndexedHeap {
  key: Float64Array;
  size = 0;
  /** 1-based slot of each id, 0 when absent. */
  private slot: Int32Array;
  private heap: Int32Array;

  constructor(capacity: number) {
    this.key = new Float64Array(capacity);
    this.slot = new Int32Array(capacity);
    this.heap = new Int32Array(capacity + 1);
  }

  /** Makes room for ids below `capacity`. The heap must be empty. */
  reserve(capacity: number): void {
    if (capacity <= this.key.length) return;
    const n = Math.max(capacity, this.key.length * 2);
    this.key = new Float64Array(n);
    this.slot = new Int32Array(n);
    this.heap = new Int32Array(n + 1);
  }

  clear(): void {
    for (let i = 1; i <= this.size; i++) this.slot[this.heap[i]] = 0;
    this.size = 0;
  }

  /** Inserts `id`, or moves it up after its key was lowered. */
  update(id: number): void {
    const { heap, slot, key } = this;
    let i = slot[id];
    if (i === 0) i = ++this.size;
    const k = key[id];
    while (i > 1) {
      const p = heap[i >> 1];
      if (key[p] < k || (key[p] === k && p < id)) break;
      heap[i] = p;
      slot[p] = i;
      i >>= 1;
    }
    heap[i] = id;
    slot[id] = i;
  }

  /** Removes and returns the id with the smallest key, or -1. */
  pop(): number {
    if (this.size === 0) return -1;
    const { heap, slot, key } = this;
    const top = heap[1];
    slot[top] = 0;
    const last = heap[this.size--];
    if (this.size === 0) return top;
    const k = key[last];
    let i = 1;
    for (;;) {
      let c = i * 2;
      if (c > this.size) break;
      let child = heap[c];
      if (c < this.size) {
        const other = heap[c + 1];
        if (key[other] < key[child] || (key[other] === key[child] && other < child)) {
          child = other;
          c++;
        }
      }
      if (k < key[child] || (k === key[child] && last < child)) break;
      heap[i] = child;
      slot[child] = i;
      i = c;
    }
    heap[i] = last;
    slot[last] = i;
    return top;
  }
}
