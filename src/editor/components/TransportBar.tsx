import { useState } from 'react';
import { TIME_SCALES } from '../../engine/core/loop';
import type { CameraMode } from '../../engine/renderer/cameraRigs';
import { useEditor } from '../state/store';
import { useStudio } from './context';
import { Button, Divider, Slider, Toolbar } from './controls';
import type { IconName } from './Icon';

const CAMERAS: readonly { mode: CameraMode; label: string; icon: IconName }[] = [
  { mode: 'orbit', label: 'Orbit', icon: 'orbit' },
  { mode: 'fly', label: 'Free flight', icon: 'fly' },
  { mode: 'follow', label: 'Follow drone', icon: 'follow' },
  { mode: 'fpv', label: 'Drone cockpit', icon: 'fpv' },
];

/** Blocks along each side. */
const CITY_SIZES = [8, 12, 14, 16, 18, 20];

export function clock(hours: number): string {
  const m = Math.floor(hours * 60 + 1e-6) % 1440;
  return `${String(Math.floor(m / 60)).padStart(2, '0')}:${String(m % 60).padStart(2, '0')}`;
}

export function TransportBar({ onSave, onOpen, onHelp, onGenerate }: { onSave: () => void; onOpen: () => void; onHelp: () => void; onGenerate: (seed: number, blocks: number) => void }): React.JSX.Element {
  const studio = useStudio();
  const paused = useEditor((s) => s.paused);
  const scale = useEditor((s) => s.timeScale);
  const camera = useEditor((s) => s.camera);
  const undo = useEditor((s) => s.undoLabel);
  const redo = useEditor((s) => s.redoLabel);
  return (
    <header className="flex flex-wrap items-center gap-x-1 gap-y-1 border-b border-edge bg-panel px-2 py-1.5 select-none" style={{ gridArea: 'bar' }}>
      <h1 className="mr-2 text-[0.8125rem] font-bold tracking-wide">VECTRA<span className="text-accent">-3D</span></h1>
      <Toolbar label="Simulation">
        <Button icon={paused ? 'play' : 'pause'} label={paused ? 'Play' : 'Pause'} shortcut="Space" onClick={() => studio.setPaused(!paused)} />
        <Button icon="step" label="Step one tick" shortcut="." onClick={() => studio.step()} />
      </Toolbar>
      <div className="w-32">
        <Slider label="Time scale" hideLabel value={TIME_SCALES.findIndex((s) => s === scale)} min={0} max={TIME_SCALES.length - 1} step={1} format={(k) => `${TIME_SCALES[k]}×`} onChange={(k) => studio.setTimeScale(k)} />
      </div>
      <Divider />
      <DayAndWeather />
      <Divider />
      <Toolbar label="Camera">
        {CAMERAS.map((c, k) => <Button key={c.mode} icon={c.icon} label={c.label} shortcut={String(k + 1)} pressed={camera === c.mode} onClick={() => studio.setCamera(c.mode)} />)}
      </Toolbar>
      <Divider />
      <Seed onGenerate={onGenerate} />
      <Toolbar label="Scene" className="ml-auto">
        <Button icon="undo" label={undo ? `Undo ${undo.toLowerCase()}` : 'Undo'} shortcut="Ctrl+Z" disabled={!undo} onClick={() => studio.undo()} />
        <Button icon="redo" label={redo ? `Redo ${redo.toLowerCase()}` : 'Redo'} shortcut="Ctrl+Shift+Z" disabled={!redo} onClick={() => studio.redo()} />
        <Divider />
        <Button icon="save" label="Save scene" shortcut="Ctrl+S" onClick={onSave} />
        <Button icon="open" label="Open scene" shortcut="Ctrl+O" onClick={onOpen} />
        <Button icon="help" label="Controls" shortcut="?" onClick={onHelp} />
      </Toolbar>
    </header>
  );
}

function DayAndWeather(): React.JSX.Element {
  const studio = useStudio();
  const time = useEditor((s) => s.snapshot?.settings.time ?? 0);
  const cycle = useEditor((s) => s.snapshot?.settings.cycle ?? false);
  const rain = useEditor((s) => s.snapshot?.settings.rain ?? false);
  const night = time < 5.5 || time > 19;
  return (
    <>
      <div className="w-44">
        <Slider label="Time of day" hideLabel value={time} min={0} max={24} step={0.05} format={clock} onChange={(v) => studio.settings('Time of day', { time: v % 24 }, true)} />
      </div>
      <Toolbar label="Day and weather">
        <Button label="Auto" text pressed={cycle} onClick={() => studio.settings(cycle ? 'Stop the day' : 'Let the day go by', { cycle: !cycle })} />
        <Divider />
        <Button icon="clear" label="Clear day" pressed={!rain && !night} onClick={() => studio.settings('Clear weather', { rain: false, time: night ? 11 : time })} />
        <Button icon="night" label="Night" pressed={!rain && night} onClick={() => studio.settings('Night', { rain: false, time: night ? time : 21.5 })} />
        <Button icon="rain" label="Rain" pressed={rain} onClick={() => studio.settings('Rain', { rain: true })} />
      </Toolbar>
    </>
  );
}

function Seed({ onGenerate }: { onGenerate: (seed: number, blocks: number) => void }): React.JSX.Element {
  const seed = useEditor((s) => s.seed);
  const blocks = useEditor((s) => s.blocks);
  const [draft, setDraft] = useState<string | null>(null);
  const [size, setSize] = useState<number | null>(null);
  const go = (to: number): void => {
    setDraft(null);
    setSize(null);
    onGenerate(to, size ?? blocks);
  };
  return (
    <form
      className="flex items-center gap-1" onSubmit={(e) => {
        e.preventDefault();
        go(Number(draft ?? seed));
      }}
    >
      <label className="flex items-center gap-1.5 text-dim">
        Seed
        <input type="number" className="field w-24 text-ink" required min={0} max={4294967295} step={1} value={draft ?? String(seed)} onChange={(e) => setDraft(e.currentTarget.value)} />
      </label>
      <select aria-label="Size of the city" title="Size of the city in blocks" className="field w-auto! px-1!" value={size ?? blocks} onChange={(e) => setSize(Number(e.currentTarget.value))}>
        {[...new Set([...CITY_SIZES, blocks])].sort((a, b) => a - b).map((n) => <option key={n} value={n}>{n} × {n}</option>)}
      </select>
      <button type="submit" className="button solid">Generate</button>
      <Button icon="dice" label="Random city" onClick={() => go(Math.floor(Math.random() * 1e6))} />
    </form>
  );
}
