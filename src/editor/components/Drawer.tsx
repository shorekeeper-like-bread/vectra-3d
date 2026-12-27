import { useEffect, useRef, useState } from 'react';
import type { ChartSpec } from '../chart';
import { Chart } from '../chart';
import { useEditor } from '../state/store';
import { useStudio } from './context';
import { Button } from './controls';
import { clockTime } from './format';
import { Icon } from './Icon';

const BLUE = '#3987e5';
const ORANGE = '#d95926';
const ms = (v: number): string => v.toFixed(v < 10 ? 1 : 0);
const whole = (v: number): string => v.toFixed(Number.isInteger(v) ? 0 : 1);
const count = (v: number): string => (v >= 1e6 ? `${(v / 1e6).toFixed(2)}M` : v >= 1000 ? `${(v / 1000).toFixed(0)}k` : v.toFixed(0));

const CHARTS: readonly ChartSpec[] = [
  { title: 'Frame time', unit: 'ms', least: 20, limit: 1000 / 60, format: ms, series: [{ name: 'frame', label: 'Frame', color: BLUE }] },
  { title: 'Physics tick', unit: 'ms', least: 2, format: ms, series: [{ name: 'tick', label: 'Tick', color: BLUE }] },
  { title: 'Draw calls', unit: '', least: 50, limit: 150, format: whole, series: [{ name: 'calls', label: 'Calls', color: BLUE }] },
  { title: 'Triangles', unit: '', least: 1000, format: count, series: [{ name: 'triangles', label: 'Triangles', color: BLUE }] },
  { title: 'Contacts', unit: 'per s', least: 4, format: whole, series: [{ name: 'hits', label: 'Collisions', color: BLUE }, { name: 'misses', label: 'Near', color: ORANGE }] },
  { title: 'Position error', unit: 'm', least: 1, format: ms, series: [{ name: 'error', label: 'Error', color: BLUE }] },
  { title: 'Altitude', unit: 'm', least: 4, floating: true, format: whole, series: [{ name: 'altitude', label: 'Actual', color: BLUE }, { name: 'target', label: 'Target', color: ORANGE }] },
];

type View = 'charts' | 'table' | 'events' | 'messages';
const VIEWS: readonly { view: View; label: string }[] = [
  { view: 'charts', label: 'Charts' }, { view: 'table', label: 'Table' }, { view: 'events', label: 'Events' }, { view: 'messages', label: 'Messages' },
];

export function Drawer(): React.JSX.Element {
  const open = useEditor((s) => s.drawer);
  const [view, setView] = useState<View>('charts');
  return (
    <section aria-label="Profiler" className="min-w-0 border-t border-edge bg-panel" style={{ gridArea: 'drawer' }}>
      <div className="flex flex-wrap items-center gap-x-3 px-2 py-1 select-none">
        <button type="button" className="button font-semibold" aria-expanded={open} aria-controls="profiler" onClick={() => useEditor.setState({ drawer: !open })}>
          <Icon name={open ? 'down' : 'right'} />
          Profiler
        </button>
        <Headline />
        {open && (
          <div role="group" aria-label="View" className="ml-auto flex gap-0.5">
            {VIEWS.map((v) => <Button key={v.view} label={v.label} text pressed={view === v.view} onClick={() => setView(v.view)} />)}
          </div>
        )}
      </div>
      {open && (
        <div id="profiler" className="h-36 overflow-y-auto px-2 pb-2">
          {view === 'charts' && <Charts />}
          {view === 'table' && <Table />}
          {view === 'events' && <Events />}
          {view === 'messages' && <Messages />}
        </div>
      )}
    </section>
  );
}

function Headline(): React.JSX.Element | null {
  const s = useEditor((e) => e.snapshot);
  if (!s) return null;
  const items = [
    [s.fps.toFixed(0), 'FPS'], [`${s.tickTime.toFixed(2)} ms`, 'tick'], [s.calls.toFixed(0), 'draw calls'], [count(s.triangles), 'triangles'], [clockTime(s.tick / 60), 'simulated'],
  ] as const;
  return (
    <p className="flex flex-wrap gap-x-3 tabular-nums">
      {items.map(([v, unit]) => <span key={unit}><strong className="font-semibold">{v}</strong> <span className="text-dim">{unit}</span></span>)}
    </p>
  );
}

function Charts(): React.JSX.Element {
  const drone = useEditor((s) => s.snapshot?.selected?.kind === 'drone');
  return (
    <div className="grid h-full grid-flow-col gap-3 overflow-x-auto" style={{ gridAutoColumns: 'minmax(8.25rem, 1fr)' }}>
      {CHARTS.map((c) => {
        const flight = c.series[0].name === 'error' || c.series[0].name === 'altitude';
        return <ChartView key={c.title} spec={c} empty={flight && !drone ? 'Select a drone' : null} />;
      })}
    </div>
  );
}

function ChartView({ spec, empty }: { spec: ChartSpec; empty: string | null }): React.JSX.Element {
  const studio = useStudio();
  const canvas = useRef<HTMLCanvasElement>(null);
  useEffect(() => {
    if (!canvas.current || empty) return;
    const chart = new Chart(canvas.current, spec);
    studio.charts.add(chart);
    return () => {
      studio.charts.delete(chart);
      chart.dispose();
    };
  }, [studio, spec, empty]);
  return (
    <figure className="flex min-h-0 min-w-0 flex-col">
      <figcaption className="flex flex-wrap items-baseline gap-x-2">
        <span className="font-medium">{spec.title}</span>
        {spec.unit && <span className="text-dim">{spec.unit}</span>}
        {spec.series.length > 1 && (
          <span className="flex basis-full gap-2 whitespace-nowrap text-dim">
            {spec.series.map((s) => (
              <span key={s.name} className="flex items-center gap-1">
                <span className="h-0.5 w-2.5" style={{ background: s.color }} />
                {s.label}
              </span>
            ))}
          </span>
        )}
      </figcaption>
      {empty ? <p className="grid grow place-items-center text-dim">{empty}</p> : <canvas ref={canvas} role="img" aria-label={`${spec.title}, last 8 seconds. The numbers are in the table view.`} className="min-h-0 w-full grow" />}
    </figure>
  );
}

function Table(): React.JSX.Element | null {
  const summaries = useEditor((s) => s.snapshot?.summaries);
  if (!summaries) return null;
  return (
    <table className="w-full max-w-2xl text-right tabular-nums">
      <thead className="text-dim">
        <tr>
          <th scope="col" className="text-left font-medium">Last 480 frames</th>
          {['Now', 'Lowest', 'Mean', 'Highest'].map((h) => <th key={h} scope="col" className="font-medium">{h}</th>)}
        </tr>
      </thead>
      <tbody>
        {CHARTS.flatMap((c) => c.series.map((s) => {
          const v = summaries[s.name];
          return (
            <tr key={s.name} className="border-t border-edge">
              <th scope="row" className="text-left font-normal">{c.title}{c.series.length > 1 ? `: ${s.label.toLowerCase()}` : ''}{c.unit ? ` (${c.unit})` : ''}</th>
              {[v.now, v.min, v.mean, v.max].map((x, k) => <td key={k}>{Number.isNaN(x) ? '–' : c.format(x)}</td>)}
            </tr>
          );
        }))}
      </tbody>
    </table>
  );
}

function Events(): React.JSX.Element {
  const studio = useStudio();
  const events = useEditor((s) => s.events);
  if (events.length === 0) return <p className="text-dim">Nothing has happened yet. Deliveries, near misses and collisions appear here.</p>;
  return (
    <ul className="grid gap-px">
      {events.map((e) => (
        <li key={e.key}>
          <button type="button" className="grid w-full max-w-2xl grid-cols-[3.5rem_1fr_auto] gap-2 rounded px-1 text-left leading-6 tabular-nums hover:bg-hover" title="Show the place" onClick={() => studio.lookAt(e.at)}>
            <span className="text-dim">{clockTime(e.time)}</span>
            <span>{e.label}</span>
            <span className="text-dim">{e.type <= 4 ? `${e.magnitude.toFixed(1)} m/s` : e.type === 5 ? `${e.magnitude.toFixed(1)} m apart` : ''}</span>
          </button>
        </li>
      ))}
    </ul>
  );
}

function Messages(): React.JSX.Element {
  const log = useEditor((s) => s.log);
  if (log.length === 0) return <p className="text-dim">No messages so far.</p>;
  return <ul className="grid gap-1">{log.map((m) => <li key={m.id} className={m.kind === 'error' ? 'text-alert' : ''}>{m.kind === 'error' ? 'Error: ' : ''}{m.text}</li>)}</ul>;
}
