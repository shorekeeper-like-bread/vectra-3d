import { useEffect, useRef } from 'react';
import type { Message } from '../state/store';
import { useEditor } from '../state/store';
import { Icon } from './Icon';

/** Milliseconds that a note stays. Errors stay until they are closed. */
const NOTE_TIME = 6000;

function close(id: number): void {
  useEditor.setState((s) => ({ toasts: s.toasts.filter((t) => t.id !== id) }));
}

export function Toasts(): React.JSX.Element {
  const toasts = useEditor((s) => s.toasts);
  const box = useRef<HTMLDivElement>(null);
  const status = useRef<HTMLParagraphElement>(null);
  const said = useRef(0);
  const any = toasts.length > 0;
  useEffect(() => {
    const el = box.current;
    if (!el || typeof el.showPopover !== 'function') return;
    if (any && !el.matches(':popover-open')) el.showPopover();
    else if (!any && el.matches(':popover-open')) el.hidePopover();
  }, [any]);
  useEffect(() => {
    const last = toasts.at(-1);
    if (!last || last.id === said.current) return;
    said.current = last.id;
    if ('ariaNotify' in document) (document as unknown as { ariaNotify: (text: string) => void }).ariaNotify(last.text);
    else if (status.current) status.current.textContent = last.text;
  }, [toasts]);
  return (
    <>
      <p ref={status} role="status" className="sr-only" />
      <div ref={box} popover="manual" role="region" aria-label="Notifications" className="toasts">
        <ul className="grid gap-2">{toasts.map((t) => <Toast key={t.id} toast={t} />)}</ul>
      </div>
    </>
  );
}

function Toast({ toast }: { toast: Message }): React.JSX.Element {
  const item = useRef<HTMLLIElement>(null);
  useEffect(() => {
    if (toast.kind === 'error') return;
    let timer = 0;
    const wait = (): void => {
      timer = window.setTimeout(() => {
        // Not while somebody is about to press its button.
        if (item.current?.contains(document.activeElement)) wait();
        else close(toast.id);
      }, NOTE_TIME);
    };
    wait();
    return () => clearTimeout(timer);
  }, [toast]);
  const dismiss = (): void => {
    const next = item.current?.nextElementSibling ?? item.current?.previousElementSibling;
    const focus = next?.querySelector('button') ?? document.querySelector<HTMLElement>('.view canvas');
    close(toast.id);
    focus?.focus();
  };
  return (
    <li ref={item} className={`toast flex items-start gap-2 rounded-md border bg-raised px-3 py-2 shadow-lg ${toast.kind === 'error' ? 'border-alert' : 'border-edge'}`}>
      <p className="grow py-0.5 [overflow-wrap:anywhere]">{toast.kind === 'error' && <strong className="font-semibold text-alert">Not possible. </strong>}{toast.text}</p>
      <button type="button" className="button -mr-1.5" aria-label="Close" onClick={dismiss}><Icon name="close" /></button>
    </li>
  );
}
