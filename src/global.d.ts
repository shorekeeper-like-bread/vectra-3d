import type { Studio } from './editor/studio';
import type { Engine } from './engine/engine';

declare global {
  interface Window {
    /** For the end-to-end tests and for curious people at the console. */
    __VECTRA__?: Engine;
    __STUDIO__?: Studio;
  }
}
