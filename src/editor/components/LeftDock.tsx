import { useDeferredValue, useEffect, useMemo, useRef, useState } from 'react';
import { NAV_LABELS } from '../../engine/ai/missionManager';
import { VEHICLES } from '../../engine/physics/vehiclePhysics';
import { STYLE_LABELS } from '../../engine/procedural/building';
import type { EntityKind } from '../entities';
import type { GizmoMode } from '../gizmo';
import type { Tool, TreeRow } from '../state/store';
import { useEditor } from '../state/store';
import { useStudio } from './context';
import { Button, Toolbar } from './controls';
import type { IconName } from './Icon';
import { Icon } from './Icon';
import { navColor } from './colors';

const MODES: readonly { mode: GizmoMode; label: string; shortcut: string }[] = [
  { mode: 'translate', label: 'Move', shortcut: 'W' },
  { mode: 'rotate', label: 'Turn', shortcut: 'E' },
  { mode: 'scale', label: 'Size', shortcut: 'R' },
];
const MAKERS: readonly { tool: Tool; icon: IconName; label: string; shortcut: string }[] = [
  { tool: 'building', icon: 'building', label: 'Building', shortcut: 'B' },
  { tool: 'zone', icon: 'zone', label: 'No-fly zone', shortcut: 'N' },
  { tool: 'drone', icon: 'drone', label: 'Drone', shortcut: 'K' },
  { tool: 'vehicle', icon: 'vehicle', label: 'Vehicle', shortcut: 'V' },
  { tool: 'waypoint', icon: 'waypoint', label: 'Waypoint', shortcut: 'P' },
];
const HINTS: Readonly<Record<Tool, string>> = {
  select: 'Click to select, drag to look around.',
  building: 'Click on the ground to build. Shift keeps the tool.',
  zone: 'Click on the ground to close the airspace above.',
  drone: 'Click where a drone should appear.',
  vehicle: 'Click near a lane.',
  waypoint: 'Click where the selected drone should fly.',
};

export function LeftDock(): React.JSX.Element {
  return (
    <aside aria-label="Tools and scene" className="flex min-h-0 flex-col border-r border-edge bg-panel" style={{ gridArea: 'left' }}>
      <Tools />
      <Tree />
    </aside>
  );
}

function Tools(): React.JSX.Element {
  const studio = useStudio();
  const tool = useEditor((s) => s.tool);
  const gizmo = useEditor((s) => s.gizmo);
  const snap = useEditor((s) => s.snap);
  const grid = useEditor((s) => s.grid);
  const style = useEditor((s) => s.style);
  const model = useEditor((s) => s.model);
  return (
    <div className="grid gap-2 border-b border-edge p-2 select-none">
      <Toolbar label="Transform">
        <Button icon="select" label="Select" shortcut="Q" pressed={tool === 'select'} onClick={() => studio.setTool('select')} />
        {MODES.map((m) => <Button key={m.mode} icon={m.mode} label={m.label} shortcut={m.shortcut} pressed={tool === 'select' && gizmo === m.mode} onClick={() => studio.setGizmo(m.mode)} />)}
        <Button icon="magnet" label="Snap to grid" shortcut="G" pressed={snap} onClick={() => useEditor.setState({ snap: !snap })} />
        <select
          aria-label="Grid" className="field ml-auto w-16! shrink px-1!" value={grid}
          onChange={(e) => useEditor.setState({ grid: Number(e.currentTarget.value) })}
        >
          {[0.5, 1, 2, 5, 10].map((g) => <option key={g} value={g}>{g} m</option>)}
        </select>
      </Toolbar>
      <Toolbar label="Add" className="grid! grid-cols-2 gap-1!">
        {MAKERS.map((m) => <Button key={m.tool} icon={m.icon} label={m.label} shortcut={m.shortcut} text className="solid justify-start!" pressed={tool === m.tool} onClick={() => studio.setTool(tool === m.tool ? 'select' : m.tool)} />)}
      </Toolbar>
      {tool === 'building' && (
        <select aria-label="Style of the building" className="field" value={style} onChange={(e) => useEditor.setState({ style: Number(e.currentTarget.value) })}>
          {STYLE_LABELS.map((l, k) => <option key={l} value={k}>{l}</option>)}
        </select>
      )}
      {tool === 'vehicle' && (
        <select aria-label="Type of the vehicle" className="field" value={model} onChange={(e) => useEditor.setState({ model: Number(e.currentTarget.value) })}>
          {VEHICLES.map((v, k) => <option key={v.name} value={k}>{v.name}</option>)}
        </select>
      )}
      <p className="text-dim">{HINTS[tool]}</p>
    </div>
  );
}

const GROUPS: readonly { kind: EntityKind; label: string; icon: IconName }[] = [
  { kind: 'drone', label: 'Drones', icon: 'drone' },
  { kind: 'vehicle', label: 'Vehicles', icon: 'vehicle' },
  { kind: 'zone', label: 'No-fly zones', icon: 'zone' },
  { kind: 'vertiport', label: 'Vertiports', icon: 'frame' },
  { kind: 'building', label: 'Buildings', icon: 'building' },
];
const ROW = 24;
const SPARE = 6;

type Line =
  | { readonly key: string; readonly group: (typeof GROUPS)[number]; readonly count: number; readonly open: boolean }
  | { readonly key: string; readonly row: TreeRow; readonly at: number; readonly of: number };

/** All entities by kind. Only the lines in view exist in the document: a city has more than a thousand buildings. */
function Tree(): React.JSX.Element {
  const studio = useStudio();
  const rows = useEditor((s) => s.tree);
  const selected = useEditor((s) => s.snapshot?.selected?.entity ?? -1);
  const [query, setQuery] = useState('');
  const [closed, setClosed] = useState<ReadonlySet<EntityKind>>(new Set(['vehicle', 'building']));
  const [active, setActive] = useState('drone');
  const [view, setView] = useState({ top: 0, height: 400 });
  const box = useRef<HTMLDivElement>(null);
  const wanted = useDeferredValue(query.trim().toLowerCase());

  const lines = useMemo(() => {
    const out: Line[] = [];
    for (const group of GROUPS) {
      const found = rows.filter((r) => r.kind === group.kind && (wanted === '' || r.name.toLowerCase().includes(wanted) || (r.state >= 0 && NAV_LABELS[r.state].toLowerCase().includes(wanted))));
      if (wanted !== '' && found.length === 0) continue;
      const open = wanted !== '' || !closed.has(group.kind);
      out.push({ key: group.kind, group, count: found.length, open });
      if (open) found.forEach((row, k) => out.push({ key: `e${row.entity}`, row, at: k + 1, of: found.length }));
    }
    return out;
  }, [rows, wanted, closed]);

  useEffect(() => {
    const el = box.current;
    if (!el) return;
    const observer = new ResizeObserver(() => setView((v) => ({ ...v, height: el.clientHeight })));
    observer.observe(el);
    return () => observer.disconnect();
  }, []);

  const reveal = (k: number): void => {
    const el = box.current;
    if (!el || k < 0) return;
    if (k * ROW < el.scrollTop) el.scrollTop = k * ROW;
    else if ((k + 1) * ROW > el.scrollTop + el.clientHeight) el.scrollTop = (k + 1) * ROW - el.clientHeight;
  };
  // Opens the group of what has been selected in the view, and scrolls to it.
  const [seen, setSeen] = useState(-1);
  if (seen !== selected) {
    setSeen(selected);
    const row = rows.find((r) => r.entity === selected);
    if (row) {
      setActive(`e${selected}`);
      if (closed.has(row.kind)) setClosed(new Set([...closed].filter((k) => k !== row.kind)));
    }
  }
  const shown = useRef('');
  useEffect(() => {
    if (shown.current === active) return;
    shown.current = active;
    reveal(lines.findIndex((l) => l.key === active));
  }, [active, lines]);

  const toggle = (kind: EntityKind, open: boolean): void => {
    const next = new Set(closed);
    if (open) next.delete(kind);
    else next.add(kind);
    setClosed(next);
  };
  const at = Math.max(0, lines.findIndex((l) => l.key === active));
  const go = (k: number): void => {
    const to = Math.min(lines.length - 1, Math.max(0, k));
    if (!lines[to]) return;
    setActive(lines[to].key);
    reveal(to);
  };
  const keydown = (e: React.KeyboardEvent): void => {
    const line = lines[at] as Line | undefined;
    if (!line || e.ctrlKey || e.metaKey) return;
    const page = Math.max(1, Math.floor(view.height / ROW) - 1);
    if (e.key === 'ArrowDown') go(at + 1);
    else if (e.key === 'ArrowUp') go(at - 1);
    else if (e.key === 'PageDown') go(at + page);
    else if (e.key === 'PageUp') go(at - page);
    else if (e.key === 'Home') go(0);
    else if (e.key === 'End') go(lines.length - 1);
    else if (e.key === 'Enter') {
      if ('row' in line) studio.select(line.row.entity);
      else toggle(line.group.kind, !line.open);
    } else if (e.key === 'ArrowRight' && 'group' in line) toggle(line.group.kind, true);
    else if (e.key === 'ArrowLeft') {
      if ('group' in line) toggle(line.group.kind, false);
      else go(lines.findIndex((l) => 'group' in l && l.group.kind === line.row.kind));
    } else return;
    e.preventDefault();
    e.stopPropagation();
  };

  const first = Math.max(0, Math.floor(view.top / ROW) - SPARE);
  const last = Math.min(lines.length, Math.ceil((view.top + view.height) / ROW) + SPARE);
  return (
    <div className="flex min-h-0 grow flex-col">
      <div className="p-2 pb-1">
        <input type="search" className="field" placeholder="Filter by name or state" aria-label="Filter the scene" value={query} onChange={(e) => setQuery(e.currentTarget.value)} />
      </div>
      <div
        ref={box} role="tree" aria-label="Scene" tabIndex={0} aria-activedescendant={lines[at] ? `tree-${lines[at].key}` : undefined}
        className="group min-h-0 grow overflow-y-auto outline-offset-[-2px]" onKeyDown={keydown} onScroll={(e) => setView({ top: e.currentTarget.scrollTop, height: e.currentTarget.clientHeight })}
      >
        <div role="none" className="relative" style={{ height: lines.length * ROW }}>
          {lines.slice(first, last).map((line, k) => {
            const mark = line.key === lines[at]?.key ? ' group-focus-visible:outline-1 group-focus-visible:-outline-offset-1 group-focus-visible:outline-accent' : '';
            const place = { top: (first + k) * ROW, height: ROW };
            if ('group' in line) {
              return (
                <div
                  key={line.key} id={`tree-${line.key}`} role="treeitem" aria-level={1} aria-expanded={line.open} aria-selected={false} style={place}
                  className={`absolute flex w-full cursor-pointer items-center gap-1.5 px-2 font-semibold hover:bg-hover${mark}`} onClick={() => {
                    setActive(line.key);
                    toggle(line.group.kind, !line.open);
                  }}
                >
                  <Icon name={line.open ? 'down' : 'right'} />
                  <Icon name={line.group.icon} />
                  <span className="grow">{line.group.label}</span>
                  <span className="font-normal text-dim tabular-nums">{line.count}</span>
                </div>
              );
            }
            const { row } = line;
            const on = row.entity === selected;
            return (
              <div
                key={line.key} id={`tree-${line.key}`} role="treeitem" aria-level={2} aria-selected={on} aria-posinset={line.at} aria-setsize={line.of} style={place}
                className={`absolute flex w-full cursor-pointer items-center gap-2 pr-2 pl-8 ${on ? 'bg-accent/20 text-[#ffd59b]' : 'hover:bg-hover'}${mark}`}
                onClick={() => {
                  setActive(line.key);
                  studio.select(row.entity);
                }} onDoubleClick={() => studio.frame()}
              >
                <span className="grow truncate">{row.name}</span>
                {row.state >= 0 && (
                  <span className="flex items-center gap-1 text-dim">
                    {NAV_LABELS[row.state]}
                    <span className="size-2 rounded-full" style={{ background: navColor(row.state) }} />
                  </span>
                )}
              </div>
            );
          })}
        </div>
        {lines.length === 0 && <p className="px-3 py-2 text-dim">Nothing matches “{query}”.</p>}
      </div>
    </div>
  );
}
