import { create } from 'zustand';
import type { CameraMode } from '../../engine/renderer/cameraRigs';
import type { DebugLayer } from '../../engine/renderer/debugVisualizer';
import { DEBUG_LAYERS } from '../../engine/renderer/debugVisualizer';
import type { Entity } from '../../engine/core/ecs/world';
import type { Settings } from '../commands';
import type { EntityKind, EntityView } from '../entities';
import type { GizmoMode } from '../gizmo';
import type { SeriesName, Summary } from '../metrics';

export const TOOLS = ['select', 'building', 'zone', 'drone', 'vehicle', 'waypoint'] as const;
export type Tool = (typeof TOOLS)[number];

export interface TreeRow {
  readonly entity: Entity;
  readonly kind: EntityKind;
  readonly name: string;
  /** Mission state of a drone, otherwise -1. */
  readonly state: number;
}

export interface Message {
  readonly id: number;
  readonly kind: 'info' | 'error';
  readonly text: string;
}

export interface EventRow {
  readonly key: number;
  readonly type: number;
  readonly label: string;
  /** Simulated seconds. */
  readonly time: number;
  readonly magnitude: number;
  readonly at: readonly [number, number, number];
}

/** What the simulation looks like, taken 12 times per second. */
export interface Snapshot {
  readonly tick: number;
  readonly fps: number;
  readonly frame: number;
  readonly tickTime: number;
  readonly calls: number;
  readonly triangles: number;
  readonly drones: number;
  readonly airborne: number;
  /** Pads that drones can live on: the largest fleet. */
  readonly homes: number;
  readonly vehicles: number;
  readonly standing: number;
  readonly delivered: number;
  readonly lost: number;
  readonly hits: number;
  readonly misses: number;
  /** Distance between the two drones closest to each other. */
  readonly closest: number;
  readonly settings: Readonly<Settings>;
  readonly selected: EntityView | null;
  readonly summaries: Readonly<Record<SeriesName, Summary>> | null;
}

export interface EditorState {
  ready: boolean;
  /** Why the engine could not start. */
  failure: string | null;
  snapshot: Snapshot | null;
  /** Refreshed once per second. */
  tree: readonly TreeRow[];
  events: readonly EventRow[];

  paused: boolean;
  timeScale: number;
  camera: CameraMode;
  seed: number;
  blocks: number;
  capacity: number;
  undoLabel: string | null;
  redoLabel: string | null;

  tool: Tool;
  gizmo: GizmoMode;
  snap: boolean;
  grid: number;
  /** What the tools for buildings and vehicles make. */
  style: number;
  model: number;
  layers: Readonly<Record<DebugLayer, boolean>>;

  drawer: boolean;
  /** Toasts on the screen, and everything that has been said so far, newest first. */
  toasts: readonly Message[];
  log: readonly Message[];
}

export const useEditor = create<EditorState>()(() => ({
  ready: false,
  failure: null,
  snapshot: null,
  tree: [],
  events: [],
  paused: false,
  timeScale: 1,
  camera: 'orbit',
  seed: 0,
  blocks: 0,
  capacity: 400,
  undoLabel: null,
  redoLabel: null,
  tool: 'select',
  gizmo: 'translate',
  snap: true,
  grid: 1,
  style: 1,
  model: 0,
  layers: Object.fromEntries(DEBUG_LAYERS.map((l) => [l, false])) as Record<DebugLayer, boolean>,
  drawer: true,
  toasts: [],
  log: [],
}));
