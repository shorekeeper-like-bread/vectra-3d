import type { Query, World } from './ecs/world';
import type { FieldArray } from './ecs/store';
import type { Quat } from './math/quat';
import type { Vec3 } from './math/vec3';

const STRIDE = 7;

interface Poses {
  readonly px: FieldArray;
  readonly py: FieldArray;
  readonly pz: FieldArray;
  readonly qx: FieldArray;
  readonly qy: FieldArray;
  readonly qz: FieldArray;
  readonly qw: FieldArray;
}

/**
 * Poses of the last two ticks of everything that moves, in single precision and indexed by entity. The renderer blends
 * between them, so it never looks at the simulation's own arrays while they change.
 */
export class TransformHistory {
  /** x y z qx qy qz qw per entity index. */
  prev = new Float32Array(1024 * STRIDE);
  curr = new Float32Array(1024 * STRIDE);
  private who = new Int32Array(1024).fill(-1);
  private when = new Int32Array(1024).fill(-2);
  private stamp = 0;

  /** Records the current poses. Entities that were not there last time start without any motion. */
  capture(world: World, movers: Query, t: Poses): void {
    if (this.who.length < world.capacity) this.grow(world.capacity);
    const { prev: curr, curr: prev, who, when } = this;
    this.prev = prev;
    this.curr = curr;
    const now = ++this.stamp;
    const { indices, count } = movers.refresh();
    for (let k = 0; k < count; k++) {
      const i = indices[k];
      const o = i * STRIDE;
      curr[o] = t.px[i];
      curr[o + 1] = t.py[i];
      curr[o + 2] = t.pz[i];
      curr[o + 3] = t.qx[i];
      curr[o + 4] = t.qy[i];
      curr[o + 5] = t.qz[i];
      curr[o + 6] = t.qw[i];
      const e = world.entityAt(i);
      if (who[i] !== e || when[i] !== now - 1) for (let n = 0; n < STRIDE; n++) prev[o + n] = curr[o + n];
      who[i] = e;
      when[i] = now;
    }
  }

  /** Records the pose of one entity that has been created or moved between two ticks. It starts without any motion. */
  place(world: World, i: number, t: Poses): void {
    if (this.who.length < world.capacity) this.grow(world.capacity);
    const o = i * STRIDE;
    const pose = [t.px[i], t.py[i], t.pz[i], t.qx[i], t.qy[i], t.qz[i], t.qw[i]];
    this.prev.set(pose, o);
    this.curr.set(pose, o);
    this.who[i] = world.entityAt(i);
    this.when[i] = this.stamp;
  }

  /** Pose of entity `i` between the last two ticks: position blended linearly, rotation normalised along the short way. */
  sample(i: number, alpha: number, position: Vec3, rotation: Quat): void {
    const { prev: a, curr: b } = this;
    const o = i * STRIDE;
    const beta = 1 - alpha;
    position.x = a[o] * beta + b[o] * alpha;
    position.y = a[o + 1] * beta + b[o + 1] * alpha;
    position.z = a[o + 2] * beta + b[o + 2] * alpha;
    const dot = a[o + 3] * b[o + 3] + a[o + 4] * b[o + 4] + a[o + 5] * b[o + 5] + a[o + 6] * b[o + 6];
    const to = dot < 0 ? -alpha : alpha;
    rotation.set(
      a[o + 3] * beta + b[o + 3] * to,
      a[o + 4] * beta + b[o + 4] * to,
      a[o + 5] * beta + b[o + 5] * to,
      a[o + 6] * beta + b[o + 6] * to,
    ).normalize();
  }

  private grow(capacity: number): void {
    const f32 = (from: Float32Array): Float32Array<ArrayBuffer> => {
      const to = new Float32Array(capacity * STRIDE);
      to.set(from);
      return to;
    };
    const i32 = (from: Int32Array, fill: number): Int32Array<ArrayBuffer> => {
      const to = new Int32Array(capacity).fill(fill);
      to.set(from);
      return to;
    };
    this.prev = f32(this.prev);
    this.curr = f32(this.curr);
    this.who = i32(this.who, -1);
    this.when = i32(this.when, -2);
  }
}
