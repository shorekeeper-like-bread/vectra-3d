import v8 from 'node:v8';
import vm from 'node:vm';

v8.setFlagsFromString('--expose-gc');
const gc = vm.runInNewContext('gc') as () => void;

/**
 * Median heap growth per call after warm-up, in bytes. Several short batches are measured and the median taken, so a
 * scavenge or a lazy compilation inside one batch does not distort the result.
 */
export function bytesPerCall(fn: () => void, warmup = 3000, batch = 200, batches = 15): number {
  for (let i = 0; i < warmup; i++) fn();
  const samples: number[] = [];
  for (let b = 0; b < batches; b++) {
    gc();
    const before = process.memoryUsage().heapUsed;
    for (let i = 0; i < batch; i++) fn();
    samples.push((process.memoryUsage().heapUsed - before) / batch);
  }
  samples.sort((x, y) => x - y);
  return samples[batches >> 1];
}
