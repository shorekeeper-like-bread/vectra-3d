import { useEffect, useId, useRef, useState } from 'react';
import type { CSSProperties, ReactNode } from 'react';
import { useStudio } from './context';
import type { IconName } from './Icon';
import { Icon } from './Icon';

/**
 * Row or column of buttons with one stop in the tab order. Arrow keys move inside it: natively where the browser knows
 * `focusgroup`, otherwise by moving the tab stop along.
 */
export function Toolbar({ label, vertical = false, className = '', children }: { label: string; vertical?: boolean; className?: string; children: ReactNode }): React.JSX.Element {
  const bar = useRef<HTMLDivElement>(null);
  useEffect(() => {
    const el = bar.current;
    if (!el || 'focusGroup' in HTMLElement.prototype) return;
    const items = (): HTMLElement[] => [...el.querySelectorAll<HTMLElement>('button')];
    const activate = (to: HTMLElement | undefined): void => items().forEach((b, k) => (b.tabIndex = (to ? b === to : k === 0) ? 0 : -1));
    const focusin = (e: FocusEvent): void => activate(items().find((b) => b === e.target));
    const keydown = (e: KeyboardEvent): void => {
      const list = items();
      const at = list.findIndex((b) => b === document.activeElement);
      const by = { [vertical ? 'ArrowDown' : 'ArrowRight']: at + 1, [vertical ? 'ArrowUp' : 'ArrowLeft']: at - 1, Home: 0, End: list.length - 1 }[e.key];
      if (by === undefined || at < 0) return;
      e.preventDefault();
      e.stopPropagation();
      list[(by + list.length) % list.length].focus();
    };
    activate(undefined);
    el.addEventListener('focusin', focusin);
    el.addEventListener('keydown', keydown);
    return () => {
      el.removeEventListener('focusin', focusin);
      el.removeEventListener('keydown', keydown);
    };
  }, [vertical]);
  return (
    <div
      ref={bar} role="toolbar" aria-label={label} aria-orientation={vertical ? 'vertical' : 'horizontal'}
      className={`flex ${vertical ? 'flex-col' : 'items-center'} gap-0.5 ${className}`}
      {...{ focusgroup: vertical ? 'toolbar wrap block' : 'toolbar wrap' }}
    >
      {children}
    </div>
  );
}

interface ButtonProps {
  icon?: IconName;
  label: string;
  /** Shown in the tooltip after the label. */
  shortcut?: string;
  /** Shows the label beside the icon. */
  text?: boolean;
  pressed?: boolean;
  disabled?: boolean;
  className?: string;
  onClick: () => void;
}

export function Button({ icon, label, shortcut, text = false, pressed, disabled = false, className = '', onClick }: ButtonProps): React.JSX.Element {
  return (
    <button
      type="button" className={`button ${className}`} aria-label={text ? undefined : label} aria-pressed={pressed} aria-disabled={disabled || undefined}
      title={shortcut ? `${label} (${shortcut})` : text ? undefined : label} onClick={() => {
        if (!disabled) onClick();
      }}
    >
      {icon && <Icon name={icon} />}
      {text && label}
    </button>
  );
}

export function Divider(): React.JSX.Element {
  return <span role="separator" aria-orientation="vertical" className="mx-1.5 h-5 border-l border-edge" />;
}

interface SliderProps {
  label: string;
  value: number;
  min: number;
  max: number;
  step: number;
  format: (v: number) => string;
  /** Called for every step of a gesture, which ends when the control is let go. */
  onChange: (v: number) => void;
  labelWidth?: string;
  hideLabel?: boolean;
}

export function Slider({ label, value, min, max, step, format, onChange, labelWidth = '5.75rem', hideLabel = false }: SliderProps): React.JSX.Element {
  const studio = useStudio();
  const id = useId();
  const shown = Math.min(max, Math.max(min, value));
  const end = (): void => studio.seal();
  return (
    <div className="grid items-center gap-2" style={{ gridTemplateColumns: hideLabel ? '1fr auto' : `${labelWidth} 1fr 3.5rem` }}>
      <label htmlFor={id} className={hideLabel ? 'sr-only' : 'truncate text-dim'}>{label}</label>
      <input
        id={id} type="range" className="slider" min={min} max={max} step={step} value={shown} aria-valuetext={format(value)}
        style={{ '--control-value': shown, '--low': min, '--high': max } as CSSProperties}
        onChange={(e) => onChange(e.currentTarget.valueAsNumber)} onPointerUp={end} onBlur={end}
      />
      <output htmlFor={id} className="text-right tabular-nums">{format(value)}</output>
    </div>
  );
}

interface NumberProps {
  label: string;
  value: number;
  min?: number | undefined;
  max?: number | undefined;
  step?: number;
  digits?: number;
  onCommit: (v: number) => void;
}

/** A number that takes effect with Enter, with the arrows, or when the field is left. */
export function NumberField({ label, value, min, max, step = 1, digits = 1, onCommit }: NumberProps): React.JSX.Element {
  const [draft, setDraft] = useState<string | null>(null);
  const shown = String(Number(value.toFixed(digits)));
  const commit = (text: string | null): void => {
    setDraft(null);
    const v = Number(text);
    if (text === null || text.trim() === '' || !Number.isFinite(v) || text === shown) return;
    onCommit(Math.min(max ?? Infinity, Math.max(min ?? -Infinity, v)));
  };
  return (
    <label className="grid min-w-0 gap-0.5">
      <span className="text-dim">{label}</span>
      <input
        type="number" className="field" value={draft ?? shown} min={min} max={max} step={step === 1 ? 'any' : step}
        onChange={(e) => setDraft(e.currentTarget.value)} onBlur={() => commit(draft)}
        onKeyDown={(e) => {
          if (e.key === 'Enter') commit(draft);
          else if (e.key === 'Escape') setDraft(null);
          else if (e.key === 'ArrowUp' || e.key === 'ArrowDown') {
            e.preventDefault();
            commit(String(Number((Number(draft ?? shown) + (e.key === 'ArrowUp' ? step : -step)).toFixed(digits))));
          }
        }}
      />
    </label>
  );
}

export function Check({ label, checked, onChange, children }: { label: string; checked: boolean; onChange: (on: boolean) => void; children?: ReactNode }): React.JSX.Element {
  return (
    <label className="flex min-h-6 cursor-pointer items-center gap-2">
      <input type="checkbox" className="size-3.5" checked={checked} onChange={(e) => onChange(e.currentTarget.checked)} />
      {children}
      <span>{label}</span>
    </label>
  );
}

export function Section({ title, action, children }: { title: string; action?: ReactNode; children: ReactNode }): React.JSX.Element {
  return (
    <section className="grid gap-2 border-b border-edge px-3 py-2.5">
      <header className="flex min-h-5 items-center justify-between">
        <h3 className="font-semibold">{title}</h3>
        {action}
      </header>
      {children}
    </section>
  );
}

export function Meter({ label, value, text, color }: { label: string; value: number; text: string; color: string }): React.JSX.Element {
  const percent = Math.round(Math.min(1, Math.max(0, value)) * 100);
  return (
    <div role="meter" aria-label={label} aria-valuemin={0} aria-valuemax={100} aria-valuenow={percent} aria-valuetext={text} className="h-1.5 overflow-hidden rounded-full bg-hover">
      <div className="h-full rounded-full" style={{ width: `${percent}%`, background: color }} />
    </div>
  );
}
