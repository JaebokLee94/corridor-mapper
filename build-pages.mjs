import { constants, copyFileSync, mkdirSync, rmSync, statSync } from 'node:fs';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import { runtimeFiles } from './tools/pages-manifest.mjs';

// Public runtime only: keep historical research sources out of the Pages artifact.
const root = new URL('./', import.meta.url), output = new URL('_site/', root);
rmSync(output, { recursive: true, force: true });
for (const path of runtimeFiles) {
  const target = new URL(path, output);
  mkdirSync(new URL('./', target), { recursive: true });
  // Node's FICLONE falls back to a full copy on macOS. Use native APFS
  // cloning for large assets. cp -c also falls back on other filesystems.
  const source = new URL(path, root);
  if (process.platform === 'darwin' && statSync(source).size >= 1024 * 1024)
    execFileSync('/bin/cp', ['-c', fileURLToPath(source), fileURLToPath(target)]);
  else copyFileSync(source, target, constants.COPYFILE_FICLONE);
}
console.log(`Built simulator Pages artifact: ${runtimeFiles.length} files.`);
