import { useEffect, useRef } from 'react';
import type { ReactNode } from 'react';

function Dialog({ title, onClose, children }: { title: string; onClose: () => void; children: ReactNode }): React.JSX.Element {
  const dialog = useRef<HTMLDialogElement>(null);
  useEffect(() => {
    const el = dialog.current;
    if (!el?.open) el?.showModal();
  }, []);
  return (
    <dialog
      ref={dialog} aria-labelledby="dialog-title" className="max-h-[90vh] w-[min(40rem,calc(100vw-2rem))] rounded-lg border border-edge bg-panel p-4 shadow-2xl" onClose={onClose}
      onClick={(e) => {
        if (e.target === e.currentTarget) e.currentTarget.close();
      }}
    >
      <h2 id="dialog-title" className="mb-3 text-sm font-semibold">{title}</h2>
      {children}
    </dialog>
  );
}

const KEYS: readonly { title: string; rows: readonly (readonly [string, string])[] }[] = [
  { title: 'View', rows: [
    ['Left drag', 'Look around'], ['Right drag', 'Move sideways'], ['Wheel', 'Zoom; speed in free flight'], ['1 – 4', 'Orbit, free flight, follow, cockpit'],
    ['W A S D Q E', 'Free flight; Shift is faster'], ['F', 'Frame the selection'],
  ] },
  { title: 'Simulation', rows: [['Space', 'Pause or play'], ['.', 'One tick'], ['[ ]', 'Slower, faster']] },
  { title: 'Edit', rows: [
    ['Q', 'Select'], ['W E R', 'Move, turn, size'], ['G', 'Snap to grid'], ['B N K V', 'Add building, zone, drone, vehicle'], ['P', 'Waypoint for the selected drone'],
    ['X Delete', 'Delete the selection'], ['Esc', 'Cancel, or select nothing'],
  ] },
  { title: 'Scene', rows: [['Ctrl Z', 'Undo'], ['Ctrl Shift Z', 'Redo'], ['Ctrl S', 'Save to a file'], ['Ctrl O', 'Open a file']] },
];

export function HelpDialog({ onClose }: { onClose: () => void }): React.JSX.Element {
  return (
    <Dialog title="Controls" onClose={onClose}>
      <div className="grid gap-x-8 gap-y-4 sm:grid-cols-2">
        {KEYS.map((g) => (
          <section key={g.title}>
            <h3 className="mb-1 font-semibold text-dim">{g.title}</h3>
            <dl className="grid grid-cols-[auto_1fr] items-baseline gap-x-3 gap-y-1.5">
              {g.rows.map(([k, what]) => (
                <div key={k} className="contents">
                  <dt><kbd>{k}</kbd></dt>
                  <dd>{what}</dd>
                </div>
              ))}
            </dl>
          </section>
        ))}
      </div>
      <form method="dialog" className="mt-4 text-right"><button type="submit" className="button solid">Close</button></form>
    </Dialog>
  );
}

export function ConfirmDialog({ title, text, action, onConfirm, onClose }: { title: string; text: string; action: string; onConfirm: () => void; onClose: () => void }): React.JSX.Element {
  const confirmed = useRef(false);
  return (
    <Dialog
      title={title} onClose={() => {
        onClose();
        if (confirmed.current) onConfirm();
      }}
    >
      <p className="max-w-prose">{text}</p>
      <form method="dialog" className="mt-4 flex justify-end gap-2">
        <button type="submit" className="button solid" autoFocus>Cancel</button>
        <button type="submit" className="button solid danger" onClick={() => (confirmed.current = true)}>{action}</button>
      </form>
    </Dialog>
  );
}
