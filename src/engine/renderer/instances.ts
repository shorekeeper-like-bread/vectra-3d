import type { BufferGeometry } from 'three';
import { DynamicDrawUsage, InstancedBufferGeometry, InstancedInterleavedBuffer, InterleavedBufferAttribute } from 'three';

/** Copies a model into a geometry that can be drawn many times. The model is not needed afterwards. */
export function instanced(model: BufferGeometry): InstancedBufferGeometry {
  const g = new InstancedBufferGeometry();
  g.setIndex(model.getIndex());
  for (const name of Object.keys(model.attributes)) g.setAttribute(name, model.getAttribute(name));
  g.instanceCount = 0;
  return g;
}

/**
 * Instance data that is written anew every frame, for one or more geometries that are drawn with the same instances.
 *
 *     list.begin(); const o = list.next(); list.data[o] = …; list.end();
 */
export class InstanceList {
  data: Float32Array<ArrayBuffer>;
  count = 0;
  readonly stride: number;
  private buffer: InstancedInterleavedBuffer;
  private capacity: number;

  /** @param layout name and number of components of each attribute, in the order in which they are written */
  constructor(private readonly layout: readonly (readonly [name: string, size: number])[], capacity: number, readonly geometries: readonly InstancedBufferGeometry[]) {
    this.stride = layout.reduce((sum, [, size]) => sum + size, 0);
    this.capacity = capacity;
    this.data = new Float32Array(capacity * this.stride);
    this.buffer = this.attach();
  }

  begin(): void {
    this.count = 0;
  }

  /** Offset at which the values of the next instance have to be written. May replace `data`. */
  next(): number {
    if (this.count === this.capacity) {
      const old = this.data;
      this.capacity *= 2;
      this.data = new Float32Array(this.capacity * this.stride);
      this.data.set(old);
      for (const g of this.geometries) g.dispose();
      this.buffer = this.attach();
    }
    return this.count++ * this.stride;
  }

  end(): void {
    const { buffer, count, geometries } = this;
    if (count > 0) {
      buffer.clearUpdateRanges();
      buffer.addUpdateRange(0, count * this.stride);
      buffer.needsUpdate = true;
    }
    for (let i = 0; i < geometries.length; i++) geometries[i].instanceCount = count;
  }

  private attach(): InstancedInterleavedBuffer {
    const buffer = new InstancedInterleavedBuffer(this.data, this.stride);
    buffer.setUsage(DynamicDrawUsage);
    let offset = 0;
    for (const [name, size] of this.layout) {
      const attribute = new InterleavedBufferAttribute(buffer, size, offset);
      for (const g of this.geometries) g.setAttribute(name, attribute);
      offset += size;
    }
    return buffer;
  }

  dispose(): void {
    for (const g of this.geometries) g.dispose();
  }
}
