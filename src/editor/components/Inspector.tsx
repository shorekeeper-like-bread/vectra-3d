import { useEffect, useRef, useState } from 'react';
import type { DroneGains } from '../../engine/physics/droneController';
import { HOVER_SPEED, DRONE } from '../../engine/physics/droneSpec';
import { NavState } from '../../engine/ai/missionManager';
import { Vec3 } from '../../engine/core/math';
import { DEG2RAD, RAD2DEG } from '../../engine/core/math/scalar';
import { MIN_FOOTPRINT, MIN_HEIGHT, STYLE_LABELS } from '../../engine/procedural/building';
import type { DebugLayer } from '../../engine/renderer/debugVisualizer';
import type { BoxView, DroneView, Triple, VehicleView } from '../entities';
import { bearing } from '../hud';
import type { Pose } from '../gizmo';
import { useEditor } from '../state/store';
import { navColor } from './colors';
import { useStudio } from './context';
import { Button, Check, Meter, NumberField, Section, Slider } from './controls';

const TABS = ['selection', 'environment'] as const;
type Tab = (typeof TABS)[number];
const TAB_LABELS: Readonly<Record<Tab, string>> = { selection: 'Inspector', environment: 'Environment' };

export function Inspector(): React.JSX.Element {
  const [tab, setTab] = useState<Tab>('environment');
  const entity = useEditor((s) => s.snapshot?.selected?.entity ?? -1);
  const last = useRef(-1);
  useEffect(() => {
    if (entity !== last.current && entity >= 0) setTab('selection');
    last.current = entity;
  }, [entity]);
  return (
    <aside aria-label="Properties" className="flex min-h-0 flex-col border-l border-edge bg-panel" style={{ gridArea: 'right' }}>
      <div
        role="tablist" aria-label="Properties" className="flex border-b border-edge select-none" onKeyDown={(e) => {
          if (e.key !== 'ArrowLeft' && e.key !== 'ArrowRight') return;
          const to = tab === 'selection' ? 'environment' : 'selection';
          setTab(to);
          document.getElementById(`tab-${to}`)?.focus();
        }}
      >
        {TABS.map((t) => (
          <button
            key={t} id={`tab-${t}`} type="button" role="tab" aria-selected={tab === t} aria-controls="properties" tabIndex={tab === t ? 0 : -1} onClick={() => setTab(t)}
            className="h-8 grow border-b-2 border-transparent text-dim aria-selected:border-accent aria-selected:font-semibold aria-selected:text-ink"
          >
            {TAB_LABELS[t]}
          </button>
        ))}
      </div>
      <div id="properties" role="tabpanel" aria-labelledby={`tab-${tab}`} className="min-h-0 grow overflow-y-auto">
        {tab === 'selection' ? <Selection /> : <Environment />}
      </div>
    </aside>
  );
}

function Selection(): React.JSX.Element {
  const view = useEditor((s) => s.snapshot?.selected ?? null);
  if (!view) return <p className="p-3 text-dim">Nothing is selected. Click something in the city or in the list on the left.</p>;
  if (view.kind === 'drone') return <DronePanel view={view} />;
  if (view.kind === 'vehicle') return <VehiclePanel view={view} />;
  return <BoxPanel view={view} />;
}

function Title({ name, detail, children }: { name: string; detail: React.ReactNode; children?: React.ReactNode }): React.JSX.Element {
  const studio = useStudio();
  return (
    <div className="grid gap-2 border-b border-edge px-3 py-2.5">
      <div className="flex items-baseline justify-between gap-2">
        <h2 className="text-sm font-semibold">{name}</h2>
        <span className="flex items-center gap-1.5 text-dim">{detail}</span>
      </div>
      <div className="flex flex-wrap gap-1">
        <Button icon="frame" label="Frame" shortcut="F" text className="solid" onClick={() => studio.frame()} />
        {children}
        <Button icon="trash" label="Delete" shortcut="Del" className="solid danger" onClick={() => studio.remove()} />
      </div>
    </div>
  );
}

function Row({ label, values, unit, digits = 1 }: { label: string; values: readonly number[]; unit: string; digits?: number }): React.JSX.Element {
  return (
    <div className="grid grid-cols-[4.5rem_repeat(3,1fr)_1.75rem] items-baseline gap-1">
      <dt className="text-dim">{label}</dt>
      <dd className="contents">
        {values.map((v, k) => <span key={k} className="text-right font-mono tabular-nums">{fixed(v, digits)}</span>)}
        {Array.from({ length: 3 - values.length }, (_, k) => <span key={`empty${k}`} />)}
        <span className="text-dim">{unit}</span>
      </dd>
    </div>
  );
}

/** Without a minus sign in front of a zero. */
function fixed(v: number, digits: number): string {
  const s = v.toFixed(digits);
  return Number(s) === 0 ? s.replace('-', '') : s.replace('-', '−');
}

const GAINS: readonly { title: string; rows: readonly { key: keyof DroneGains; label: string; min: number; max: number; step: number }[] }[] = [
  { title: 'Position', rows: [{ key: 'posP', label: 'Kp', min: 0.2, max: 3, step: 0.05 }] },
  { title: 'Velocity', rows: [{ key: 'velP', label: 'Kp', min: 0.5, max: 6, step: 0.1 }, { key: 'velI', label: 'Ki', min: 0, max: 4, step: 0.05 }, { key: 'velD', label: 'Kd', min: 0, max: 1, step: 0.01 }] },
  { title: 'Attitude', rows: [{ key: 'attP', label: 'Kp', min: 1, max: 15, step: 0.1 }] },
  { title: 'Body rate', rows: [{ key: 'rateP', label: 'Kp', min: 4, max: 40, step: 0.5 }, { key: 'rateI', label: 'Ki', min: 0, max: 40, step: 0.5 }, { key: 'rateD', label: 'Kd', min: 0, max: 1, step: 0.01 }] },
];
const ROTORS = ['Front left', 'Front right', 'Rear right', 'Rear left'] as const;
const MAX_RPM = (DRONE.maxSpeed * 60) / (2 * Math.PI);
const HOVER_RPM = (HOVER_SPEED * 60) / (2 * Math.PI);

function DronePanel({ view }: { view: DroneView }): React.JSX.Element {
  const studio = useStudio();
  return (
    <>
      <Title
        name={view.name} detail={<>
          <span className="size-2 rounded-full" style={{ background: navColor(view.state) }} />
          {view.stateLabel}
        </>}
      >
        <Button icon="follow" label="Follow" text className="solid" onClick={() => studio.setCamera('follow')} />
        <Button icon="fpv" label="Cockpit" text className="solid" onClick={() => studio.setCamera('fpv')} />
      </Title>
      <Section title="Flight">
        <dl className="grid gap-1">
          <Row label="Position" values={view.position} unit="m" />
          <Row label="Velocity" values={view.velocity} unit="m/s" />
          <Row label="Attitude" values={view.attitude} unit="°" />
          <Row label="Error" values={[view.error]} unit="m" digits={2} />
          <Row label="Delivered" values={[view.delivered]} unit="" digits={0} />
        </dl>
        <div className="grid grid-cols-[4.5rem_1fr_3rem] items-center gap-1">
          <span className="text-dim">Battery</span>
          <Meter label="Battery" value={view.battery} text={`${(view.battery * 100).toFixed(0)} %`} color={view.battery < 0.25 ? 'var(--color-alert)' : 'var(--color-data)'} />
          <span className="text-right tabular-nums">{(view.battery * 100).toFixed(0)} %</span>
        </div>
      </Section>
      <Section title="Rotors" action={<Button icon="gust" label={view.gust ? 'Gust …' : 'Gust'} text className="solid" disabled={view.gust || view.state === NavState.LOST} onClick={() => studio.gust()} />}>
        {ROTORS.map((name, k) => (
          <div key={name} className="grid gap-0.5">
            <div className="grid grid-cols-[5rem_1fr_4rem] items-center gap-1.5">
              <span className="text-dim">{name}</span>
              <Meter label={`${name} speed`} value={view.rpm[k] / MAX_RPM} text={`${view.rpm[k].toFixed(0)} rpm`} color="var(--color-data)" />
              <span className="text-right tabular-nums">{view.rpm[k].toFixed(0)} rpm</span>
            </div>
            <Slider label="Efficiency" value={view.efficiency[k]} min={0} max={1} step={0.01} format={(v) => `${(v * 100).toFixed(0)} %`} onChange={(v) => studio.fields(`Rotor ${name.toLowerCase()}`, 'rotor', { [`e${k}`]: v }, true)} />
          </div>
        ))}
        <p className="text-dim">Hovers at {HOVER_RPM.toFixed(0)} rpm in still air.</p>
      </Section>
      <Section title="Controller" action={<Button label="Reset" text className="solid" onClick={() => studio.resetGains()} />}>
        {GAINS.map((g) => (
          <fieldset key={g.title} className="grid">
            <legend className="font-medium">{g.title}</legend>
            {g.rows.map((r) => (
              <Slider
                key={r.key} label={r.label} labelWidth="1.5rem" value={view.gains[r.key]} min={r.min} max={r.max} step={r.step} format={(v) => v.toFixed(2)}
                onChange={(v) => studio.setGains({ [r.key]: v }, true)}
              />
            ))}
          </fieldset>
        ))}
      </Section>
      <Waypoint key={view.entity} view={view} />
    </>
  );
}

function Waypoint({ view }: { view: DroneView }): React.JSX.Element {
  const studio = useStudio();
  const [draft, setDraft] = useState<Triple | null>(null);
  const shown = draft ?? view.goal;
  const change = (k: number, v: number): void => setDraft([k === 0 ? v : shown[0], k === 1 ? v : shown[1], k === 2 ? v : shown[2]]);
  return (
    <Section title={view.manual ? 'Waypoint' : 'Destination'} action={view.manual && <Button label="Resume mission" text className="solid" onClick={() => studio.setWaypoint(null)} />}>
      <div className="grid grid-cols-3 gap-1.5">
        {(['X', 'Y', 'Z'] as const).map((axis, k) => <NumberField key={axis} label={axis} value={shown[k]} onCommit={(v) => change(k, v)} />)}
      </div>
      <Button
        icon="waypoint" label="Fly there" text className="solid" onClick={() => {
          studio.setWaypoint(new Vec3(...shown));
          setDraft(null);
        }}
      />
    </Section>
  );
}

function VehiclePanel({ view }: { view: VehicleView }): React.JSX.Element {
  return (
    <>
      <Title name={view.name} detail={view.speed < 0.1 ? 'Standing' : 'Driving'} />
      <Section title="Motion">
        <dl className="grid gap-1">
          <Row label="Position" values={view.position} unit="m" />
          <Row label="Speed" values={[view.speed * 3.6]} unit="km/h" />
          <Row label="Acceler." values={[view.acceleration]} unit="m/s²" />
          <Row label="Heading" values={[bearing(view.heading * DEG2RAD)]} unit="°" />
          <Row label="Standing" values={[view.waiting]} unit="s" />
        </dl>
      </Section>
    </>
  );
}

function BoxPanel({ view }: { view: BoxView }): React.JSX.Element {
  const studio = useStudio();
  const zone = view.kind === 'zone';
  const field = (key: keyof Pose, label: string, min?: number): React.JSX.Element => <NumberField label={label} value={view[key]} min={min} onCommit={(v) => studio.setPose({ [key]: v })} />;
  return (
    <>
      <Title name={view.name} detail={zone ? 'Closed airspace' : `${view.h.toFixed(0)} m high`} />
      <Section title="Position">
        <div className="grid grid-cols-3 gap-1.5">
          {field('x', 'X')}
          {field('y', 'Y', 0)}
          {field('z', 'Z')}
        </div>
        <Slider label="Rotation" value={view.yaw * RAD2DEG} min={-180} max={180} step={1} format={(v) => `${v.toFixed(0)}°`} onChange={(v) => studio.setPose({ yaw: v * DEG2RAD }, true)} />
      </Section>
      <Section title="Size">
        <div className="grid grid-cols-3 gap-1.5">
          {field('w', 'Width', zone ? 2 : MIN_FOOTPRINT)}
          {field('h', 'Height', zone ? 2 : MIN_HEIGHT)}
          {field('d', 'Depth', zone ? 2 : MIN_FOOTPRINT)}
        </div>
        <Slider label="Height" value={view.h} min={zone ? 2 : MIN_HEIGHT} max={300} step={1} format={(v) => `${v.toFixed(0)} m`} onChange={(v) => studio.setPose({ h: v }, true)} />
      </Section>
      {!zone && (
        <Section title="Style">
          <select aria-label="Style" className="field" value={view.style} onChange={(e) => studio.fields('Change style', 'building', { style: Number(e.currentTarget.value) })}>
            {STYLE_LABELS.map((l, k) => <option key={l} value={k}>{l}</option>)}
          </select>
        </Section>
      )}
    </>
  );
}

const LAYERS: readonly { layer: DebugLayer; label: string }[] = [
  { layer: 'bvh', label: 'BVH boxes' },
  { layer: 'octreeOccupied', label: 'Octree: occupied' },
  { layer: 'octreeFree', label: 'Octree: free' },
  { layer: 'paths', label: 'Flight paths' },
  { layer: 'lidar', label: 'LiDAR fan' },
  { layer: 'vectors', label: 'Forces and velocity' },
  { layer: 'roads', label: 'Lanes and signals' },
  { layer: 'wind', label: 'Wind field' },
];

function Environment(): React.JSX.Element | null {
  const studio = useStudio();
  const s = useEditor((e) => e.snapshot);
  const capacity = useEditor((e) => e.capacity);
  const layers = useEditor((e) => e.layers);
  if (!s) return null;
  const { settings } = s;
  return (
    <>
      <Section title="Wind">
        <Slider label="Speed" value={settings.windSpeed} min={0} max={12} step={0.1} format={(v) => `${v.toFixed(1)} m/s`} onChange={(v) => studio.settings('Wind', { windSpeed: v }, true)} />
        <Slider label="Blows towards" value={bearing(settings.windHeading)} min={0} max={359} step={1} format={(v) => `${v.toFixed(0)}°`} onChange={(v) => studio.settings('Wind', { windHeading: -v * DEG2RAD }, true)} />
        <Slider label="Turbulence" value={settings.turbulence} min={0} max={0.6} step={0.01} format={(v) => `${(v * 100).toFixed(0)} %`} onChange={(v) => studio.settings('Wind', { turbulence: v }, true)} />
      </Section>
      <Section title="Population">
        <Slider label="Vehicles" value={settings.vehicles} min={0} max={capacity} step={5} format={String} onChange={(v) => studio.settings('Number of vehicles', { vehicles: v }, true)} />
        <Slider label="Drones" value={settings.drones} min={0} max={Math.max(s.homes, settings.drones)} step={1} format={String} onChange={(v) => studio.settings('Number of drones', { drones: v }, true)} />
        <dl className="grid grid-cols-[1fr_auto] gap-x-2 gap-y-0.5 tabular-nums">
          {([
            ['Drones in the air', `${s.airborne} of ${s.drones}`],
            ['Pads for drones', String(s.homes)],
            ['Closest pair', Number.isFinite(s.closest) ? `${s.closest.toFixed(1)} m` : '–'],
            ['Deliveries', String(s.delivered)],
            ['Drones lost', String(s.lost)],
            ['Vehicles standing', `${s.standing} of ${s.vehicles}`],
          ] as const).map(([k, v]) => (
            <div key={k} className="contents">
              <dt className="text-dim">{k}</dt>
              <dd className="text-right">{v}</dd>
            </div>
          ))}
        </dl>
      </Section>
      <Section title="Overlays">
        <div className="grid">
          {LAYERS.map((l) => <Check key={l.layer} label={l.label} checked={layers[l.layer]} onChange={(on) => studio.setLayer(l.layer, on)} />)}
        </div>
      </Section>
    </>
  );
}
