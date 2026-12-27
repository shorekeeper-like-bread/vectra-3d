/** Growable Int32 list. Clearing keeps the storage, so reuse across ticks allocates nothing. */
export class IntList {
  data: Int32Array;
  length = 0;

  constructor(capacity = 64) {
    this.data = new Int32Array(capacity);
  }

  clear(): this {
    this.length = 0;
    return this;
  }

  push(v: number): void {
    if (this.length === this.data.length) {
      const next = new Int32Array(this.data.length * 2);
      next.set(this.data);
      this.data = next;
    }
    this.data[this.length++] = v;
  }

  /** Removes and returns the last value. The list must not be empty. */
  pop(): number {
    return this.data[--this.length];
  }

  /** Ascending in-place sort of the used part (insertion sort: lists are short and mostly ordered). */
  sort(): this {
    const d = this.data;
    for (let i = 1; i < this.length; i++) {
      const v = d[i];
      let j = i - 1;
      while (j >= 0 && d[j] > v) {
        d[j + 1] = d[j];
        j--;
      }
      d[j + 1] = v;
    }
    return this;
  }
}
