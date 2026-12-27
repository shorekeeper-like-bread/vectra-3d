import { defineConfig } from '@playwright/test';

/**
 * `VECTRA_GL=software` forces SwiftShader, which is what a machine without a GPU would use.
 * The default runs headless Chromium on the real GPU through ANGLE/D3D11 so frame timings mean something.
 */
const software = process.env['VECTRA_GL'] === 'software';

export default defineConfig({
  testDir: 'tests/e2e',
  timeout: software ? 600_000 : 180_000,
  expect: { timeout: software ? 120_000 : 20_000 },
  fullyParallel: false,
  workers: 1,
  reporter: [['list']],
  outputDir: 'artifacts/playwright',
  use: {
    baseURL: 'http://127.0.0.1:4173',
    // A processor needs seconds for a large picture.
    viewport: software ? { width: 960, height: 540 } : { width: 1600, height: 900 },
    launchOptions: {
      args: software
        ? ['--use-angle=swiftshader', '--enable-unsafe-swiftshader']
        : ['--use-angle=d3d11', '--enable-gpu', '--ignore-gpu-blocklist', '--force_high_performance_gpu'],
    },
  },
  webServer: {
    command: 'node node_modules/vite/bin/vite.js preview --host 127.0.0.1 --port 4173',
    url: 'http://127.0.0.1:4173',
    reuseExistingServer: true,
    timeout: 60_000,
  },
});
