import type { ShaderMaterialParameters } from 'three';
import { AddEquation, CustomBlending, DoubleSide, GreaterDepth, OneFactor, RawShaderMaterial, OneMinusSrcAlphaFactor, Vector3, Vector4, ZeroFactor } from 'three';
import {
  GLOW_FRAGMENT, GLOW_VERTEX, GROUND_LIGHT_FRAGMENT, GROUND_LIGHT_VERTEX, RAIN_FRAGMENT, RAIN_VERTEX, ZONE_FRAGMENT, ZONE_VERTEX,
} from './effects';
import { ENTITY_FRAGMENT, FIXTURE_VERTEX, MOVER_VERTEX, ROTOR_FRAGMENT, ROTOR_VERTEX, TREE_FRAGMENT } from './entityShader';
import { OVERLAY_FRAGMENT, OVERLAY_VERTEX } from './overlay';
import type { SharedUniforms } from './shared';
import { createCaster, createOverlay, createProgram } from './shared';
import {
  BUILDING_FRAGMENT, BUILDING_VERTEX, GROUND_FRAGMENT, GROUND_VERTEX, WATER_FRAGMENT, WATER_VERTEX,
} from './urbanShader';

/** Colours arrive multiplied by their coverage. The bloom weight of what lies behind stays as it is. */
const OVER: ShaderMaterialParameters = {
  transparent: true, depthWrite: false, blending: CustomBlending, blendEquation: AddEquation,
  blendSrc: OneFactor, blendDst: OneMinusSrcAlphaFactor, blendSrcAlpha: ZeroFactor, blendDstAlpha: OneFactor,
};
const ADD: ShaderMaterialParameters = {
  transparent: true, depthWrite: false, blending: CustomBlending, blendEquation: AddEquation,
  blendSrc: OneFactor, blendDst: OneFactor, blendSrcAlpha: OneFactor, blendDstAlpha: OneFactor,
};
const define = (name: string, source: string): string => `#define ${name}\n${source}`;

/** Every program of the scene. They outlive the cities, so that another city needs no compilation. */
export class Materials {
  /** Centre lines of the paths in the park. */
  readonly park = { value: new Vector4(1e6, 1e6, 1e6, 1e6) };
  /** Size of a pixel at a distance of one metre. */
  readonly pixel = { value: 0.001 };
  readonly wind = { value: new Vector3() };

  readonly building;
  readonly ground;
  readonly water;
  readonly fixture;
  readonly signal;
  readonly tree;
  readonly vehicle;
  readonly farVehicle;
  readonly drone;
  readonly rotor;
  readonly glow;
  readonly signalGlow;
  readonly groundLight;
  readonly rain;
  readonly zone;
  readonly line;
  readonly box;
  /** The same lines where something else covers them. */
  readonly lineHidden;
  readonly boxHidden;
  /** Lines in front of everything. */
  readonly lineTop;
  readonly casters;

  constructor(shared: SharedUniforms) {
    this.building = createProgram(shared, BUILDING_VERTEX, BUILDING_FRAGMENT);
    this.ground = createProgram(shared, GROUND_VERTEX, GROUND_FRAGMENT, { uPark: this.park });
    this.water = createProgram(shared, WATER_VERTEX, WATER_FRAGMENT);
    this.fixture = createProgram(shared, FIXTURE_VERTEX, ENTITY_FRAGMENT);
    this.signal = createProgram(shared, define('SIGNAL', FIXTURE_VERTEX), ENTITY_FRAGMENT);
    this.tree = createProgram(shared, define('TREE', FIXTURE_VERTEX), TREE_FRAGMENT);
    this.vehicle = createProgram(shared, MOVER_VERTEX, ENTITY_FRAGMENT);
    this.farVehicle = createProgram(shared, define('FAR_VEHICLE', MOVER_VERTEX), ENTITY_FRAGMENT);
    this.drone = this.vehicle;
    this.rotor = createProgram(shared, ROTOR_VERTEX, ROTOR_FRAGMENT, {}, { ...OVER, side: DoubleSide });
    this.glow = createProgram(shared, GLOW_VERTEX, GLOW_FRAGMENT, { uPixel: this.pixel }, ADD);
    this.signalGlow = createProgram(shared, define('SIGNAL', GLOW_VERTEX), GLOW_FRAGMENT, { uPixel: this.pixel }, ADD);
    this.groundLight = createProgram(shared, GROUND_LIGHT_VERTEX, GROUND_LIGHT_FRAGMENT, {}, {
      ...OVER, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -8,
    });
    this.rain = createProgram(shared, RAIN_VERTEX, RAIN_FRAGMENT, { uWind: this.wind }, { ...OVER, side: DoubleSide });
    this.zone = createProgram(shared, ZONE_VERTEX, ZONE_FRAGMENT, {}, { ...OVER, side: DoubleSide });
    const boxes = define('BOX', OVERLAY_VERTEX);
    const lines: ShaderMaterialParameters = { ...OVER, side: DoubleSide };
    const hidden: ShaderMaterialParameters = { ...lines, depthFunc: GreaterDepth };
    this.line = createOverlay(shared, OVERLAY_VERTEX, OVERLAY_FRAGMENT, { uFade: { value: 1 } }, lines);
    this.box = createOverlay(shared, boxes, OVERLAY_FRAGMENT, { uFade: { value: 1 } }, lines);
    this.lineTop = createOverlay(shared, OVERLAY_VERTEX, OVERLAY_FRAGMENT, { uFade: { value: 1 } }, { ...lines, depthTest: false });
    this.lineHidden = createOverlay(shared, OVERLAY_VERTEX, OVERLAY_FRAGMENT, { uFade: { value: 0.22 } }, hidden);
    this.boxHidden = createOverlay(shared, boxes, OVERLAY_FRAGMENT, { uFade: { value: 0.22 } }, hidden);
    this.casters = {
      building: createCaster(shared, BUILDING_VERTEX),
      fixture: createCaster(shared, FIXTURE_VERTEX),
      tree: createCaster(shared, define('TREE', FIXTURE_VERTEX)),
      mover: createCaster(shared, MOVER_VERTEX),
      farVehicle: createCaster(shared, define('FAR_VEHICLE', MOVER_VERTEX)),
    };
  }

  dispose(): void {
    for (const group of [this, this.casters] as object[]) {
      for (const m of Object.values(group) as unknown[]) if (m instanceof RawShaderMaterial) m.dispose();
    }
  }
}
