const F64 = new Float64Array(1);
const U32 = new Uint32Array(F64.buffer);

/** Streaming 64-bit state hash (two independent FNV-1a lanes over 32-bit words). Bit-exact: −0 and 0 differ. */
export class Hasher {
  private a = 0x811c9dc5;
  private b = 0x01000193;

  reset(): this {
    this.a = 0x811c9dc5;
    this.b = 0x01000193;
    return this;
  }

  u32(v: number): this {
    this.a = Math.imul(this.a ^ v, 0x01000193);
    this.a ^= this.a >>> 15;
    this.b = Math.imul(this.b ^ v, 0x5bd1e995);
    this.b ^= this.b >>> 13;
    return this;
  }

  f64(v: number): this {
    F64[0] = v;
    return this.u32(U32[0]).u32(U32[1]);
  }

  str(s: string): this {
    this.u32(s.length);
    for (let i = 0; i < s.length; i++) this.u32(s.charCodeAt(i));
    return this;
  }

  digest(): string {
    return (this.a >>> 0).toString(16).padStart(8, '0') + (this.b >>> 0).toString(16).padStart(8, '0');
  }
}
