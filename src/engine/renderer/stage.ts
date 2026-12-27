import type { BufferGeometry, Material } from 'three';
import { Mesh, Scene } from 'three';
import { CASCADES } from './shared';

/** The three pictures that are drawn of the city: for the camera, for the mirror and for the shadow maps. */
export class Stage {
  readonly main = new Scene();
  readonly mirror = new Scene();
  readonly casters = new Scene();

  constructor() {
    // Nothing in these scenes has a transform of its own.
    for (const s of [this.main, this.mirror, this.casters]) s.matrixWorldAutoUpdate = false;
  }

  add(scene: Scene, geometry: BufferGeometry, material: Material, order = 0): Mesh {
    const mesh = new Mesh(geometry, material);
    mesh.frustumCulled = false;
    mesh.renderOrder = order;
    scene.add(mesh);
    return mesh;
  }

  /** Casts shadows into the first `cascades` cascades. */
  cast(geometry: BufferGeometry, material: Material, cascades = CASCADES): Mesh {
    const mesh = this.add(this.casters, geometry, material);
    for (let i = 0; i < CASCADES; i++) if (i < cascades) mesh.layers.enable(i);
      else mesh.layers.disable(i);
    return mesh;
  }

  /** Takes a layer's meshes out again. */
  remove(geometries: ReadonlySet<BufferGeometry>): void {
    for (const scene of [this.main, this.mirror, this.casters]) {
      for (const child of [...scene.children]) if (child instanceof Mesh && geometries.has(child.geometry as BufferGeometry)) scene.remove(child);
    }
  }
}

export const Order = { SKY: 50, GROUND_LIGHT: 60, ROTOR: 70, ZONE: 75, RAIN: 80, GLOW: 90, OVERLAY: 100 } as const;
