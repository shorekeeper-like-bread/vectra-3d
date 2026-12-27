import type { Engine } from '../engine/engine';
import { NAV_LABELS } from '../engine/ai/missionManager';
import { Quat, Vec3 } from '../engine/core/math';
import { DEG2RAD, RAD2DEG } from '../engine/core/math/scalar';
import { DRONE } from '../engine/physics/droneSpec';
import { attitude, setPoint } from './entities';
import { project } from './picking';

const INK = 'rgba(190, 255, 225, 0.92)';
const SHADE = 'rgba(4, 12, 10, 0.55)';
const WARN = '#ffb454';
const FONT = '12px ui-monospace, "Cascadia Mono", Consolas, monospace';

/** Flight display of the camera in the nose: horizon, speed, height, heading, battery and the way to go. */
export class Hud {
  private readonly ctx: CanvasRenderingContext2D;
  private blank = true;

  constructor(private readonly canvas: HTMLCanvasElement) {
    const ctx = canvas.getContext('2d');
    if (!ctx) throw new Error('No 2D canvas');
    this.ctx = ctx;
  }

  draw(engine: Engine): void {
    const { canvas, ctx } = this;
    const { rigs, sim, loop } = engine;
    const i = rigs.mode === 'fpv' ? rigs.subject : -1;
    if (i < 0) {
      if (!this.blank) ctx.clearRect(0, 0, canvas.width, canvas.height);
      this.blank = true;
      return;
    }
    this.blank = false;
    const w = canvas.clientWidth;
    const h = canvas.clientHeight;
    const ratio = window.devicePixelRatio;
    if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
      canvas.width = Math.round(w * ratio);
      canvas.height = Math.round(h * ratio);
    }
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, w, h);
    ctx.font = FONT;
    ctx.textBaseline = 'middle';
    ctx.lineWidth = 1.5;
    ctx.strokeStyle = ctx.fillStyle = INK;
    ctx.shadowColor = SHADE;
    ctx.shadowBlur = 3;

    const { transform: t, body: b, nav, rotor, control: c } = sim.c;
    sim.history.sample(i, loop.alpha, P, Q);
    const [roll, , yaw] = attitude(Q);

    // Pitch ladder: lines of equal elevation, projected with the same camera as the picture.
    const centerX = w / 2;
    const centerY = h / 2;
    ctx.save();
    ctx.beginPath();
    ctx.rect(centerX - 210, centerY - 150, 420, 300);
    ctx.clip();
    for (let e = -60; e <= 60; e += 10) {
      const half = (e === 0 ? 11 : 5) * DEG2RAD;
      if (!this.sky(engine, yaw * DEG2RAD + half, e * DEG2RAD, w, h, A) || !this.sky(engine, yaw * DEG2RAD - half, e * DEG2RAD, w, h, B)) continue;
      ctx.setLineDash(e < 0 ? [6, 5] : []);
      this.line(A.x, A.y, B.x, B.y);
      if (e !== 0) this.text(B.x + 8, B.y, String(Math.abs(e)), 'left');
    }
    ctx.restore();
    ctx.setLineDash([]);

    // The aircraft itself.
    this.line(centerX - 34, centerY, centerX - 12, centerY);
    this.line(centerX + 12, centerY, centerX + 34, centerY);
    this.line(centerX, centerY - 4, centerX, centerY + 4);

    const speed = Math.hypot(b.vx[i], b.vy[i], b.vz[i]);
    this.readout(centerX - 250, centerY, 'SPD', speed.toFixed(1), 'm/s', 'right');
    this.readout(centerX + 250, centerY, 'ALT', t.py[i].toFixed(1), 'm', 'left');
    this.text(centerX - 250, centerY + 38, `VS ${b.vy[i] >= 0 ? '+' : '−'}${Math.abs(b.vy[i]).toFixed(1)}`, 'right');
    this.text(centerX + 250, centerY + 38, `TGT ${setPoint(sim, i, P).y.toFixed(1)}`, 'left');

    // Compass clockwise from +Z.
    const course = bearing(yaw * DEG2RAD);
    this.compass(centerX, Math.max(28, centerY - 200), course);

    const charge = rotor.energy[i] / DRONE.battery;
    ctx.fillStyle = charge < 0.25 ? WARN : INK;
    this.text(centerX - 250, centerY + 170, `BAT ${(charge * 100).toFixed(0)}%`, 'left');
    ctx.fillStyle = INK;
    this.text(centerX, centerY + 170, NAV_LABELS[nav.state[i]].toUpperCase(), 'center');
    this.text(centerX + 250, centerY + 170, `ROLL ${roll.toFixed(0)}°`, 'right');

    // Where it is going.
    P.set(nav.gx[i], nav.gy[i], nav.gz[i]);
    if (c.mode[i] !== 0 && project(rigs.camera, P, w, h, A) && A.x > 0 && A.x < w && A.y > 0 && A.y < h) {
      ctx.beginPath();
      ctx.moveTo(A.x, A.y - 8);
      ctx.lineTo(A.x + 8, A.y);
      ctx.lineTo(A.x, A.y + 8);
      ctx.lineTo(A.x - 8, A.y);
      ctx.closePath();
      ctx.stroke();
      this.text(A.x + 13, A.y, `${Math.hypot(P.x - t.px[i], P.y - t.py[i], P.z - t.pz[i]).toFixed(0)} m`, 'left');
    }
    ctx.shadowBlur = 0;
  }

  /** Projects a direction given by heading and elevation. */
  private sky(engine: Engine, heading: number, elevation: number, w: number, h: number, out: { x: number; y: number }): boolean {
    const { camera } = engine.rigs;
    const k = 1000 * Math.cos(elevation);
    D.set(camera.position.x + Math.sin(heading) * k, camera.position.y + 1000 * Math.sin(elevation), camera.position.z + Math.cos(heading) * k);
    return project(camera, D, w, h, out);
  }

  private compass(x: number, y: number, course: number): void {
    const { ctx } = this;
    const perDegree = 3;
    ctx.save();
    ctx.beginPath();
    ctx.rect(x - 130, y - 20, 260, 34);
    ctx.clip();
    for (let d = Math.ceil((course - 45) / 5) * 5; d <= course + 45; d += 5) {
      const at = x + (d - course) * perDegree;
      const name = (d + 720) % 360;
      this.line(at, y + 6, at, y + (name % 15 === 0 ? 0 : 3));
      if (name % 30 === 0) this.text(at, y - 9, NAMES[name] ?? String(name), 'center');
    }
    ctx.restore();
    ctx.beginPath();
    ctx.moveTo(x, y + 9);
    ctx.lineTo(x + 5, y + 16);
    ctx.lineTo(x - 5, y + 16);
    ctx.fill();
  }

  private readout(x: number, y: number, name: string, value: string, unit: string, align: 'left' | 'right'): void {
    const { ctx } = this;
    const side = align === 'left' ? 1 : -1;
    ctx.font = `600 20px ${FONT.slice(5)}`;
    this.text(x, y, value, align, 24);
    ctx.font = FONT;
    this.text(x, y - 20, `${name} ${unit}`, align);
    this.line(x - side * 8, y - 12, x - side * 8, y + 12);
  }

  /** Text on a dark plate: what lies behind it can have any colour. */
  private text(x: number, y: number, s: string, align: CanvasTextAlign, height = 16): void {
    const { ctx } = this;
    const color = ctx.fillStyle;
    const width = ctx.measureText(s).width;
    const left = align === 'left' ? x : align === 'right' ? x - width : x - width / 2;
    ctx.fillStyle = SHADE;
    ctx.fillRect(left - 4, y - height / 2, width + 8, height);
    ctx.fillStyle = color;
    ctx.textAlign = align;
    ctx.fillText(s, x, y);
  }

  private line(x0: number, y0: number, x1: number, y1: number): void {
    const { ctx } = this;
    ctx.beginPath();
    ctx.moveTo(x0, y0);
    ctx.lineTo(x1, y1);
    ctx.stroke();
  }
}

/** Compass bearing in degrees of a heading about +Y in radians: +Z is north, −X east, so that a right turn counts up. */
export function bearing(heading: number): number {
  return (((-heading * RAD2DEG) % 360) + 360) % 360;
}

const NAMES: Readonly<Record<number, string>> = { 0: 'N', 90: 'E', 180: 'S', 270: 'W' };
const P = new Vec3();
const D = new Vec3();
const Q = new Quat();
const A = { x: 0, y: 0 };
const B = { x: 0, y: 0 };
