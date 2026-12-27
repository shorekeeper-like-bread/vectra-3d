/**
 * npm generates Windows shims containing an unquoted `SET dp0=%~dp0`. When the project path contains
 * `&` (this repository's folder does) cmd.exe treats it as a command separator and every `npx <tool>`
 * call dies with "Cannot find module". Quoting the assignment fixes it. No-op on other platforms.
 */
import { existsSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const binDir = join(import.meta.dirname, '..', 'node_modules', '.bin');

if (process.platform === 'win32' && existsSync(binDir)) {
  let patched = 0;
  for (const name of readdirSync(binDir)) {
    if (!name.endsWith('.cmd')) continue;
    const file = join(binDir, name);
    const source = readFileSync(file, 'utf8');
    const fixed = source.replace(/^SET dp0=%~dp0\r?$/m, 'SET "dp0=%~dp0"');
    if (fixed !== source) {
      writeFileSync(file, fixed);
      patched++;
    }
  }
  console.log(`[fix-bin-shims] quoted dp0 in ${patched} shim(s)`);
}
