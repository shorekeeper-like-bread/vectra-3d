import type { NavState } from '../../engine/ai/missionManager';
import { NAV_COLORS } from '../../engine/renderer/fleetLayer';

/** The colour that a drone in this state has in the view, for the page. */
export function navColor(state: number): string {
  const c = NAV_COLORS[state as NavState];
  return `color(srgb-linear ${c[0]} ${c[1]} ${c[2]})`;
}
