import type { Material, WebGLRenderer, WebGLRenderTarget } from 'three';
import { BufferAttribute, BufferGeometry, Camera, Mesh, Scene } from 'three';

/** Vertex stage of a pass over the whole target; writes `vUv`. */
export const FULLSCREEN_VERTEX = /* glsl */ `
in vec3 position;
out vec2 vUv;
void main() {
  vUv = position.xy * 0.5 + 0.5;
  gl_Position = vec4(position.xy, 0.0, 1.0);
}
`;

/** One triangle that covers the whole target: unlike two, it has no diagonal along which pixels are shaded twice. */
export function screenTriangle(): BufferGeometry {
  const g = new BufferGeometry();
  g.setAttribute('position', new BufferAttribute(new Float32Array([-1, -1, 0, 3, -1, 0, -1, 3, 0]), 3));
  return g;
}

export class FullscreenPass {
  private readonly scene = new Scene();
  private readonly camera = new Camera();
  private readonly geometry = screenTriangle();
  private readonly mesh = new Mesh(this.geometry);

  constructor() {
    this.mesh.frustumCulled = false;
    this.scene.matrixWorldAutoUpdate = false;
    this.scene.add(this.mesh);
  }

  render(renderer: WebGLRenderer, material: Material, target: WebGLRenderTarget | null): void {
    this.mesh.material = material;
    renderer.setRenderTarget(target);
    renderer.render(this.scene, this.camera);
  }

  dispose(): void {
    this.geometry.dispose();
  }
}
