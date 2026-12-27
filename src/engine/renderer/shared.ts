import type { IUniform, Texture } from 'three';
import { GLSL3, Matrix4, RawShaderMaterial, Vector2, Vector3, Vector4 } from 'three';
import type { ShaderMaterialParameters } from 'three';
import { HARMONICS } from './daylight';
import { LIBRARY } from './glsl';

export const CASCADES = 3;

const uniform = <T>(value: T): IUniform<T> => ({ value });
const texture = (): IUniform<Texture | null> => ({ value: null });

/** Uniform objects that every program of one renderer refers to. A value written here once reaches all of them. */
export class SharedUniforms {
  /** Seconds of simulated time since the scene was opened, for everything that waves, blinks or flows. */
  readonly uTime = uniform(0);
  readonly uTick = uniform(0);
  /** Width and height of the target of the main pass in pixels. */
  readonly uViewport = uniform(new Vector2(1, 1));

  readonly uSun = uniform(new Vector3(0, 1, 0));
  readonly uSunlight = uniform(new Vector3());
  readonly uMoonlight = uniform(new Vector3());
  readonly uKey = uniform(new Vector3(0, 1, 0));
  readonly uKeyLight = uniform(new Vector3());
  readonly uAmbient = uniform(new Float32Array(HARMONICS * 3));
  readonly uOvercast = uniform(new Vector3());
  readonly uGlow = uniform(new Vector3());
  readonly uCloud = uniform(0);
  readonly uNight = uniform(0);
  /** Share of the rooms with somebody in them who would switch on the light. */
  readonly uOccupancy = uniform(0.5);
  readonly uSkyView = texture();

  /** Density of the haze per metre at the ground and its scale height. */
  readonly uHaze = uniform(new Vector2(1.5e-4, 240));
  /** 0 dry, 1 wet ground. */
  readonly uWet = uniform(0);
  readonly uRain = uniform(0);

  readonly uShadowMap = texture();
  readonly uShadowMatrix = uniform(Array.from({ length: CASCADES }, () => new Matrix4()));
  /** Size of a texel of each cascade in metres. */
  readonly uShadowTexel = uniform(new Vector3(1, 1, 1));

  /** Sky visibility and lamp light over the city; xy: 1 / size in metres. */
  readonly uVisibility = texture();
  readonly uLampMap = texture();
  readonly uCity = uniform(new Vector4(1, 1, 0, 0));

  readonly uMirror = texture();
  readonly uMirrorMatrix = uniform(new Matrix4());
}

export type Uniforms = Record<string, IUniform>;

/** A program made of the shader library and its own two stages; see glsl.ts for what the library offers. */
export function createProgram(
  shared: SharedUniforms, vertex: string, fragment: string, own: Uniforms = {}, options: ShaderMaterialParameters = {},
): RawShaderMaterial {
  return new RawShaderMaterial({
    glslVersion: GLSL3,
    vertexShader: LIBRARY.vertex + vertex,
    fragmentShader: LIBRARY.fragment + fragment,
    uniforms: { ...(shared as unknown as Uniforms), ...own },
    ...options,
  });
}

/** A program that has nothing to do with light: debug views, selection, gizmos. */
export function createOverlay(
  shared: SharedUniforms, vertex: string, fragment: string, own: Uniforms, options: ShaderMaterialParameters,
): RawShaderMaterial {
  return new RawShaderMaterial({
    glslVersion: GLSL3, vertexShader: LIBRARY.common + vertex, fragmentShader: fragment, uniforms: { ...(shared as unknown as Uniforms), ...own }, ...options,
  });
}

/** The same vertex stage, but only for the depth of a shadow map. */
export function createCaster(shared: SharedUniforms, vertex: string, own: Uniforms = {}): RawShaderMaterial {
  return new RawShaderMaterial({
    glslVersion: GLSL3,
    defines: { CASTER: 1 },
    vertexShader: LIBRARY.vertex + vertex,
    fragmentShader: 'void main() {}',
    uniforms: { ...(shared as unknown as Uniforms), ...own },
    colorWrite: false,
    polygonOffset: true,
    polygonOffsetFactor: 1.6,
    polygonOffsetUnits: 3,
  });
}
