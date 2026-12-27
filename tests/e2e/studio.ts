import type { Page } from '@playwright/test';
import { expect, test as base } from '@playwright/test';

export const SOFTWARE = process.env['VECTRA_GL'] === 'software';

interface Fixtures {
  /** The page with the studio running in it. */
  studio: Page;
  /** Everything the page complained about. A test fails if something is left in here at its end. */
  complaints: string[];
}

/** Opens the built application, and fails a test in which the page reports an error or a warning. */
export const test = base.extend<Fixtures>({
  complaints: async ({ page }, use) => {
    const list: string[] = [];
    page.on('pageerror', (e) => list.push(`uncaught: ${e.stack ?? e.message}`));
    page.on('console', (m) => {
      // Without a graphics card the browser copies every picture out of the canvas and warns about its own copying.
      if (SOFTWARE && m.text().includes('GPU stall due to ReadPixels')) return;
      if (m.type() === 'error' || m.type() === 'warning') list.push(`${m.type()}: ${m.text()}`);
    });
    page.on('response', (r) => {
      if (r.status() >= 400) list.push(`${r.status()}: ${r.url()}`);
    });
    await use(list);
    expect(list).toEqual([]);
  },
  studio: async ({ page, complaints }, use) => {
    await page.goto('/');
    await page.waitForFunction(() => window.__STUDIO__ !== undefined, null, { timeout: 60_000 });
    await frames(page, 5);
    expect(complaints).toEqual([]);
    await use(page);
  },
});

/** Waits for the page to have drawn some frames. */
export async function frames(page: Page, n: number): Promise<void> {
  await page.evaluate((count) => new Promise<void>((done) => {
    const next = (k: number): void => {
      if (k === 0) done();
      else requestAnimationFrame(() => next(k - 1));
    };
    next(count);
  }), n);
}

/** Bytes in use after a complete garbage collection. */
export async function heap(page: Page): Promise<number> {
  const cdp = await page.context().newCDPSession(page);
  await cdp.send('HeapProfiler.collectGarbage');
  await cdp.send('HeapProfiler.collectGarbage');
  const { usedSize } = await cdp.send('Runtime.getHeapUsage');
  await cdp.detach();
  return usedSize;
}

export { expect };
