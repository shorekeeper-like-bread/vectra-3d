import type { PerspectiveCamera, Scene, WebGLRenderer } from 'three';
import {
  DepthTexture, LessEqualCompare, LinearFilter, Matrix4, OrthographicCamera, RedFormat, UnsignedIntType, Vector3, WebGLRenderTarget,
} from 'three';
import type { SharedUniforms } from './shared';
import { CASCADES } from './shared';

/** Side of the square that each cascade has in the atlas; the shader uses the same number. */
export const TILE = 2048;
const LAMBDA = 0.7;
/** Ratio between the steps in which the nearest depth changes, so that the cascades keep their size most of the time. */
const STEP = 1.3;

/** Smallest sphere around the part of a symmetric view frustum between two depths. `k` is the slope of its corner rays. */
export function sliceSphere(near: number, far: number, k: number): { depth: number; radius: number } {
  const depth = Math.min(far, ((near + far) / 2) * (1 + k * k));
  return { depth, radius: Math.hypot(far - depth, far * k) };
}

/** Depths at which the view is split, from `near` to `far`, ends included. */
export function splitDepths(near: number, far: number, count: number): number[] {
  return Array.from({ length: count + 1 }, (_, i) => {
    const t = i / count;
    return LAMBDA * near * Math.pow(far / near, t) + (1 - LAMBDA) * (near + (far - near) * t);
  });
}

export class ShadowCascades {
  readonly target: WebGLRenderTarget;
  private readonly cameras = Array.from({ length: CASCADES }, (_, i) => {
    const c = new OrthographicCamera();
    c.layers.set(i);
    return c;
  });
  private nearest = 1;

  constructor(private readonly shared: SharedUniforms) {
    const depth = new DepthTexture(TILE * CASCADES, TILE, UnsignedIntType);
    depth.compareFunction = LessEqualCompare;
    depth.minFilter = depth.magFilter = LinearFilter;
    this.target = new WebGLRenderTarget(TILE * CASCADES, TILE, { format: RedFormat, depthTexture: depth });
  }

  /** @param nearest distance from the camera to the nearest surface in view */
  render(renderer: WebGLRenderer, casters: Scene, view: PerspectiveCamera, nearest: number): void {
    const { shared, cameras, target } = this;
    const wanted = Math.max(1.5, nearest * 0.8);
    if (wanted < this.nearest || wanted > this.nearest * STEP * STEP) {
      this.nearest = Math.pow(STEP, Math.floor(Math.log(wanted) / Math.log(STEP)));
    }
    const near = this.nearest;
    const far = Math.min(1700, Math.max(520, near * 5));
    const splits = splitDepths(near, far, CASCADES);
    const tan = Math.tan((view.fov * Math.PI) / 360) / view.zoom;
    const k = tan * Math.hypot(1, view.aspect);
    view.getWorldDirection(FORWARD);

    BASIS_Z.copy(shared.uKey.value);
    BASIS_X.set(0, 1, 0).cross(BASIS_Z);
    if (BASIS_X.lengthSq() < 1e-6) BASIS_X.set(1, 0, 0);
    BASIS_X.normalize();
    BASIS_Y.crossVectors(BASIS_Z, BASIS_X);
    BASIS.makeBasis(BASIS_X, BASIS_Y, BASIS_Z);

    shared.uShadowMap.value = null;
    renderer.setRenderTarget(target);
    target.viewport.set(0, 0, TILE * CASCADES, TILE);
    renderer.clear(true, true, false);
    for (let i = 0; i < CASCADES; i++) {
      const camera = cameras[i];
      const sphere = sliceSphere(splits[i], splits[i + 1], k);
      const radius = Math.ceil(sphere.radius * 4) / 4 * (1 + 8 / TILE);
      const texel = (2 * radius) / TILE;
      CENTER.copy(view.position).addScaledVector(FORWARD, sphere.depth);
      const x = Math.round(CENTER.dot(BASIS_X) / texel) * texel;
      const y = Math.round(CENTER.dot(BASIS_Y) / texel) * texel;
      const z = Math.round((CENTER.dot(BASIS_Z) + radius) / texel) * texel;
      camera.position.set(0, 0, 0).addScaledVector(BASIS_X, x).addScaledVector(BASIS_Y, y).addScaledVector(BASIS_Z, z);
      camera.quaternion.setFromRotationMatrix(BASIS);
      camera.left = camera.bottom = -radius;
      camera.right = camera.top = radius;
      camera.near = 0;
      camera.far = 2 * radius + 1;
      camera.updateProjectionMatrix();
      camera.updateMatrixWorld();
      shared.uShadowMatrix.value[i].multiplyMatrices(TO_UNIT, camera.projectionMatrix).multiply(camera.matrixWorldInverse);
      shared.uShadowTexel.value.setComponent(i, texel);
      target.viewport.set(TILE * i, 0, TILE, TILE);
      renderer.setRenderTarget(target);
      renderer.render(casters, camera);
    }
    shared.uShadowMap.value = target.depthTexture;
  }

  dispose(): void {
    this.target.depthTexture?.dispose();
    this.target.dispose();
  }
}

const FORWARD = new Vector3();
const CENTER = new Vector3();
const BASIS_X = new Vector3();
const BASIS_Y = new Vector3();
const BASIS_Z = new Vector3();
const BASIS = new Matrix4();
/** Clip space to the unit cube. */
const TO_UNIT = new Matrix4().set(0.5, 0, 0, 0.5, 0, 0.5, 0, 0.5, 0, 0, 0.5, 0.5, 0, 0, 0, 1);
