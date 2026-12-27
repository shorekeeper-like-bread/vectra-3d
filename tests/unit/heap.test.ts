import { describe, expect, it } from 'vitest';
import { IndexedHeap } from '../../src/engine/core/heap';
import { Rng } from '../../src/engine/core/math/rng';

describe('IndexedHeap', () => {
  it('returns the same order as a sorted list under random inserts, decreases and pops', () => {
    const rng = new Rng(3);
    const heap = new IndexedHeap(400);
    for (let round = 0; round < 50; round++) {
      const truth = new Map<number, number>();
      const best = (): number => {
        let id = -1;
        for (const [k, v] of truth) {
          const w = truth.get(id) ?? Infinity;
          if (v < w || (v === w && k < id)) id = k;
        }
        return id;
      };
      heap.clear();
      for (let step = 0; step < 400; step++) {
        if (rng.next() < 0.65) {
          const id = rng.int(0, 399);
          // Coarse keys on purpose: many ties, which must be broken by id.
          const key = Math.min(truth.get(id) ?? Infinity, rng.int(0, 60));
          truth.set(id, key);
          heap.key[id] = key;
          heap.update(id);
        } else {
          const id = best();
          expect(heap.pop()).toBe(id);
          truth.delete(id);
        }
        expect(heap.size).toBe(truth.size);
      }
      while (truth.size > 0) {
        const id = best();
        expect(heap.pop()).toBe(id);
        truth.delete(id);
      }
      expect(heap.pop()).toBe(-1);
    }
  });
});
