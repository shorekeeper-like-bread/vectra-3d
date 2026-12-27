import { TIME_SCALES } from '../engine/core/loop';
import { CAMERA_MODES } from '../engine/renderer/cameraRigs';
import { GIZMO_MODES } from './gizmo';
import type { Tool } from './state/store';
import { useEditor } from './state/store';
import type { Studio } from './studio';

/** Pixels that the pointer may move during a click. */
const CLICK_SLOP = 4;
const FLIGHT_KEYS = new Set(['KeyW', 'KeyA', 'KeyS', 'KeyD', 'KeyQ', 'KeyE', 'ShiftLeft', 'ShiftRight']);
const ARROWS = new Set(['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight']);
const TOOL_KEYS: Readonly<Record<string, Tool>> = { KeyQ: 'select', KeyB: 'building', KeyN: 'zone', KeyK: 'drone', KeyV: 'vehicle', KeyP: 'waypoint' };

export interface Shortcuts {
  save(): void;
  open(): void;
  help(): void;
}

/** Connects the pointer over the canvas and the keyboard to the camera and the studio. Returns what undoes it. */
export function connectViewport(studio: Studio, shortcuts: Shortcuts): () => void {
  const { canvas, engine } = studio;
  const { input } = engine;
  let press: { x: number; y: number; button: number; moved: boolean; gizmo: boolean } | null = null;
  const off = new AbortController();
  const options = { signal: off.signal };

  canvas.addEventListener('pointerdown', (e) => {
    if (press) return;
    canvas.focus({ preventScroll: true });
    canvas.setPointerCapture(e.pointerId);
    press = { x: e.offsetX, y: e.offsetY, button: e.button, moved: false, gizmo: e.button === 0 && studio.grab(e.offsetX, e.offsetY) };
    if (e.button === 1) e.preventDefault();
  }, options);

  canvas.addEventListener('pointermove', (e) => {
    if (!press) {
      studio.pointer = { x: e.offsetX, y: e.offsetY };
      return;
    }
    if (!press.moved && Math.hypot(e.offsetX - press.x, e.offsetY - press.y) <= CLICK_SLOP) return;
    press.moved = true;
    if (press.gizmo) {
      studio.dragTo(e.offsetX, e.offsetY);
      return;
    }
    studio.pointer = null;
    const shift = engine.rigs.mode === 'orbit' && (press.button !== 0 || e.shiftKey);
    if (shift) {
      input.shiftX += e.movementX;
      input.shiftY += e.movementY;
    } else {
      input.turnX += e.movementX;
      input.turnY += e.movementY;
    }
  }, options);

  const finish = (e: PointerEvent, cancelled: boolean): void => {
    const p = press;
    if (!p || (!cancelled && e.button !== p.button)) return;
    press = null;
    if (p.gizmo) {
      if (cancelled) studio.cancelDrag();
      else studio.release();
    } else if (!cancelled && !p.moved && p.button === 0) studio.click(e.offsetX, e.offsetY, e.shiftKey);
    studio.pointer = e.pointerType === 'mouse' && !cancelled ? { x: e.offsetX, y: e.offsetY } : null;
  };
  canvas.addEventListener('pointerup', (e) => finish(e, false), options);
  canvas.addEventListener('pointercancel', (e) => finish(e, true), options);
  canvas.addEventListener('pointerleave', () => {
    if (!press) studio.pointer = null;
  }, options);
  canvas.addEventListener('dblclick', () => {
    if (useEditor.getState().tool === 'select') studio.frame();
  }, options);
  canvas.addEventListener('contextmenu', (e) => e.preventDefault(), options);
  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    // Lines and pages instead of pixels come from some mice.
    input.wheel += e.deltaY * (e.deltaMode === 1 ? 0.33 : e.deltaMode === 2 ? 1 : 0.01);
  }, { ...options, passive: false });

  window.addEventListener('keydown', (e) => {
    const target = e.target instanceof HTMLElement ? e.target : null;
    if (target?.closest('dialog, [popover]')) return;
    const typing = target?.matches('input:not([type=range], [type=checkbox]), textarea, select') === true;
    const onCanvas = target === null || target === canvas || target === document.body;
    if (e.ctrlKey || e.metaKey) {
      const action = typing ? null : e.code === 'KeyZ' ? (e.shiftKey ? 'redo' : 'undo') : e.code === 'KeyY' ? 'redo' : null;
      if (action === 'undo') studio.undo();
      else if (action === 'redo') studio.redo();
      else if (e.code === 'KeyS') shortcuts.save();
      else if (e.code === 'KeyO') shortcuts.open();
      else return;
      e.preventDefault();
      return;
    }
    if (typing || e.altKey) return;
    const flying = engine.rigs.mode === 'fly';
    if ((flying && FLIGHT_KEYS.has(e.code)) || (onCanvas && ARROWS.has(e.code))) {
      input.keys.add(e.code);
      e.preventDefault();
      return;
    }
    if (e.key === '?') {
      shortcuts.help();
      return;
    }
    switch (e.code) {
      case 'Space':
        // Buttons are pressed with it.
        if (target?.matches('button, input, summary') === true) return;
        if (!e.repeat) studio.setPaused(!useEditor.getState().paused);
        break;
      case 'Period': studio.step(); break;
      case 'BracketLeft':
      case 'BracketRight': {
        const k = TIME_SCALES.findIndex((s) => s === useEditor.getState().timeScale);
        studio.setTimeScale(k + (e.code === 'BracketRight' ? 1 : -1));
        break;
      }
      case 'KeyW': studio.setGizmo(GIZMO_MODES[0]); break;
      case 'KeyE': studio.setGizmo(GIZMO_MODES[1]); break;
      case 'KeyR': studio.setGizmo(GIZMO_MODES[2]); break;
      case 'KeyF': studio.frame(); break;
      case 'KeyG': useEditor.setState((s) => ({ snap: !s.snap })); break;
      case 'Delete':
      case 'KeyX': studio.remove(); break;
      case 'Escape':
        if (studio.dragging) studio.cancelDrag();
        else if (useEditor.getState().tool !== 'select') studio.setTool('select');
        else studio.select(-1);
        break;
      default: {
        const digit = /^(?:Digit|Numpad)([1-4])$/.exec(e.code);
        if (digit) studio.setCamera(CAMERA_MODES[Number(digit[1]) - 1]);
        else if (e.code in TOOL_KEYS) studio.setTool(TOOL_KEYS[e.code]);
        else return;
      }
    }
    e.preventDefault();
  }, options);
  window.addEventListener('keyup', (e) => input.keys.delete(e.code), options);
  window.addEventListener('blur', () => input.keys.clear(), options);
  return () => off.abort();
}
