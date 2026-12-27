import type { Metrics, SeriesName } from './metrics';
import { SAMPLES } from './metrics';

export interface ChartSpec {
  readonly title: string;
  readonly unit: string;
  readonly series: readonly { readonly name: SeriesName; readonly label: string; readonly color: string }[];
  readonly format: (v: number) => string;
  /** The top of the scale is never lower than this. */
  readonly least: number;
  /** Fits the scale to the values instead of starting at zero. */
  readonly floating?: boolean;
  /** A line to stay below, for example the time that a frame may take. */
  readonly limit?: number;
}

const INK = '#8b95a5';
const TEXT = '#dfe5ee';
const GRID = 'rgba(139, 149, 165, 0.16)';
const LIMIT = 'rgba(139, 149, 165, 0.5)';
const SURFACE = '#14171c';
const FONT = '10px ui-sans-serif, system-ui, sans-serif';
const TOP = 6;
const BOTTOM = 5;
const RIGHT = 38;

/** Rolling line chart on a 2D canvas. Draws only when told to, so it costs nothing while the drawer is closed. */
export class Chart {
  private readonly ctx: CanvasRenderingContext2D;
  /** Where the pointer is, in pixels from the left, or -1. */
  private pointer = -1;

  constructor(private readonly canvas: HTMLCanvasElement, readonly spec: ChartSpec) {
    const ctx = canvas.getContext('2d');
    if (!ctx) throw new Error('No 2D canvas');
    this.ctx = ctx;
    canvas.addEventListener('pointermove', this.move);
    canvas.addEventListener('pointerleave', this.leave);
  }

  dispose(): void {
    this.canvas.removeEventListener('pointermove', this.move);
    this.canvas.removeEventListener('pointerleave', this.leave);
  }

  private readonly move = (e: PointerEvent): void => {
    this.pointer = e.offsetX;
  };

  private readonly leave = (): void => {
    this.pointer = -1;
  };

  draw(metrics: Metrics): void {
    const { canvas, ctx, spec } = this;
    const w = canvas.clientWidth;
    const h = canvas.clientHeight;
    if (w === 0 || h === 0) return;
    const ratio = window.devicePixelRatio;
    if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
      canvas.width = Math.round(w * ratio);
      canvas.height = Math.round(h * ratio);
    }
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, w, h);
    ctx.font = FONT;
    ctx.textBaseline = 'middle';
    ctx.lineJoin = 'round';

    const [low, high] = this.scale(metrics);
    const right = w - RIGHT;
    const y = (v: number): number => TOP + (1 - (v - low) / (high - low)) * (h - TOP - BOTTOM);
    const x = (age: number): number => right - (age / (SAMPLES - 1)) * right;

    ctx.lineWidth = 1;
    ctx.fillStyle = INK;
    ctx.textAlign = 'left';
    for (const v of [low, (low + high) / 2, high]) {
      this.line(0, right, y(v), GRID);
      ctx.fillText(spec.format(v), right + 5, y(v));
    }
    if (spec.limit !== undefined && spec.limit < high) {
      ctx.setLineDash([3, 3]);
      this.line(0, right, y(spec.limit), LIMIT);
      ctx.setLineDash([]);
    }

    ctx.lineWidth = 2;
    for (const s of spec.series) {
      ctx.strokeStyle = s.color;
      ctx.beginPath();
      let on = false;
      for (let age = SAMPLES - 1; age >= 0; age--) {
        const v = metrics.at(s.name, age);
        if (Number.isNaN(v)) on = false;
        else if (on) ctx.lineTo(x(age), y(v));
        else {
          ctx.moveTo(x(age), y(v));
          on = true;
        }
      }
      ctx.stroke();
    }
    if (this.pointer >= 0 && this.pointer <= right) this.tip(metrics, right, h, y);
  }

  private line(x0: number, x1: number, y: number, color: string): void {
    const { ctx } = this;
    ctx.strokeStyle = color;
    ctx.beginPath();
    ctx.moveTo(x0, Math.round(y) + 0.5);
    ctx.lineTo(x1, Math.round(y) + 0.5);
    ctx.stroke();
  }

  private tip(metrics: Metrics, right: number, h: number, y: (v: number) => number): void {
    const { ctx, spec, pointer } = this;
    const age = Math.round((1 - pointer / right) * (SAMPLES - 1));
    const values = spec.series.map((s) => ({ ...s, v: metrics.at(s.name, age) })).filter((s) => !Number.isNaN(s.v));
    if (values.length === 0) return;
    ctx.lineWidth = 1;
    ctx.strokeStyle = LIMIT;
    ctx.beginPath();
    ctx.moveTo(Math.round(pointer) + 0.5, 0);
    ctx.lineTo(Math.round(pointer) + 0.5, h);
    ctx.stroke();
    for (const s of values) {
      ctx.fillStyle = SURFACE;
      ctx.beginPath();
      ctx.arc(pointer, y(s.v), 6, 0, 7);
      ctx.fill();
      ctx.fillStyle = s.color;
      ctx.beginPath();
      ctx.arc(pointer, y(s.v), 4, 0, 7);
      ctx.fill();
    }
    const rows = values.map((s) => (values.length > 1 ? `${s.label}  ` : '') + `${spec.format(s.v)} ${spec.unit}`.trim());
    const width = Math.max(...rows.map((r) => ctx.measureText(r).width)) + 22;
    const height = rows.length * 14 + 6;
    const left = pointer + width + 12 < right ? pointer + 10 : pointer - width - 10;
    ctx.fillStyle = 'rgba(32, 37, 45, 0.96)';
    ctx.strokeStyle = 'rgba(139, 149, 165, 0.35)';
    ctx.beginPath();
    ctx.roundRect(left, 2, width, height, 4);
    ctx.fill();
    ctx.stroke();
    rows.forEach((r, k) => {
      ctx.fillStyle = values[k].color;
      ctx.fillRect(left + 6, 11 + k * 14, 6, 2);
      ctx.fillStyle = TEXT;
      ctx.fillText(r, left + 16, 12 + k * 14);
    });
  }

  private scale(metrics: Metrics): readonly [number, number] {
    const { spec } = this;
    let low = Infinity;
    let high = -Infinity;
    for (const s of spec.series) {
      for (const v of metrics.series[s.name]) {
        if (v < low) low = v;
        if (v > high) high = v;
      }
    }
    if (high === -Infinity) return [0, spec.least];
    if (!spec.floating) return [0, nice(Math.max(high, spec.least))];
    const step = nice(Math.max(high - low, spec.least) / 2);
    low = Math.floor(low / step) * step;
    return [low, Math.max(low + 2 * step, Math.ceil(high / step) * step)];
  }
}

/** The next larger of 1, 2, 4, 5 and 10 times a power of ten. */
export function nice(v: number): number {
  const p = Math.pow(10, Math.floor(Math.log10(v)));
  for (const m of [1, 2, 4, 5]) if (v <= m * p * (1 + 1e-9)) return m * p;
  return 10 * p;
}
