import { useCallback, useEffect, useRef, useState } from 'react';
import { StudioContext } from './components/context';
import { ConfirmDialog, HelpDialog } from './components/Dialogs';
import { Drawer } from './components/Drawer';
import { Inspector } from './components/Inspector';
import { LeftDock } from './components/LeftDock';
import { Toasts } from './components/Toasts';
import { TransportBar } from './components/TransportBar';
import { Hud } from './hud';
import { useEditor } from './state/store';
import { Studio } from './studio';
import { connectViewport } from './viewport';

interface Question {
  readonly title: string;
  readonly text: string;
  readonly action: string;
  readonly then: () => void;
}

export function App(): React.JSX.Element {
  const canvas = useRef<HTMLCanvasElement>(null);
  const display = useRef<HTMLCanvasElement>(null);
  const file = useRef<HTMLInputElement>(null);
  const [studio, setStudio] = useState<Studio | null>(null);
  const [help, setHelp] = useState(false);
  const [question, setQuestion] = useState<Question | null>(null);
  const failure = useEditor((s) => s.failure);

  useEffect(() => {
    if (!canvas.current || !display.current) return;
    let s: Studio;
    try {
      s = new Studio(canvas.current);
    } catch (e) {
      console.error(e);
      useEditor.setState({ failure: e instanceof Error ? e.message : String(e) });
      return;
    }
    s.hud = new Hud(display.current);
    window.__VECTRA__ = s.engine;
    window.__STUDIO__ = s;
    setStudio(s);
    return () => {
      setStudio(null);
      s.dispose();
    };
  }, []);

  const save = useCallback((): void => {
    if (!studio) return;
    const url = URL.createObjectURL(new Blob([studio.exportScene()], { type: 'application/json' }));
    const a = document.createElement('a');
    a.href = url;
    a.download = `vectra-${studio.sim.city.params.seed}-${studio.sim.tick}.json`;
    a.click();
    // The browser reads the address only after this turn.
    setTimeout(() => URL.revokeObjectURL(url), 10000);
    studio.notify('info', `Saved as ${a.download}.`);
  }, [studio]);

  /** Asks first if there is something to lose. */
  const guard = useCallback((title: string, action: string, then: () => void): void => {
    if (studio?.edited) setQuestion({ title, action, then, text: 'Your changes to this city will be lost unless you save the scene first.' });
    else then();
  }, [studio]);

  const load = useCallback(async (from: File | undefined): Promise<void> => {
    if (!from || !studio) return;
    const text = await from.text();
    guard(`Open ${from.name}?`, 'Open', () => studio.importScene(text));
  }, [studio, guard]);

  useEffect(() => {
    if (!studio) return;
    return connectViewport(studio, { save, open: () => file.current?.click(), help: () => setHelp(true) });
  }, [studio, save]);

  return (
    // The whole page takes files: beside the view the browser would open them in place of the studio.
    <div
      className="studio" onDragOver={(e) => e.preventDefault()} onDrop={(e) => {
        e.preventDefault();
        void load(e.dataTransfer.files[0]);
      }}
    >
      {studio && (
        <StudioContext value={studio}>
          <TransportBar
            onSave={save} onOpen={() => file.current?.click()} onHelp={() => setHelp(true)}
            onGenerate={(seed, blocks) => guard('Generate a new city?', 'Generate', () => studio.generate({ seed, blocksX: blocks, blocksZ: blocks }))}
          />
          <LeftDock />
          <Inspector />
          <Drawer />
        </StudioContext>
      )}
      <main className="view relative min-h-0 min-w-0 overflow-hidden" style={{ gridArea: 'view' }}>
        <canvas ref={canvas} tabIndex={0} aria-label="City" className="absolute inset-0 size-full touch-none" />
        <canvas ref={display} aria-hidden="true" className="pointer-events-none absolute inset-0 size-full" />
        {failure && (
          <div role="alert" className="absolute inset-0 grid place-content-center gap-2 p-6 text-center">
            <h1 className="text-lg font-semibold">The 3D view could not start</h1>
            <p className="max-w-prose text-dim">VECTRA-3D needs WebGL 2. Turn on hardware acceleration in the browser, or try another one. The browser says: {failure}</p>
          </div>
        )}
      </main>
      <input
        ref={file} type="file" accept=".json,application/json" hidden aria-label="Scene file" onChange={(e) => {
          void load(e.currentTarget.files?.[0]);
          e.currentTarget.value = '';
        }}
      />
      <Toasts />
      {help && <HelpDialog onClose={() => setHelp(false)} />}
      {question && <ConfirmDialog {...question} onConfirm={question.then} onClose={() => setQuestion(null)} />}
    </div>
  );
}
