import { mkdir, copyFile, cp, readdir, unlink } from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
const root = path.dirname(fileURLToPath(import.meta.url));
const source = process.env.VOXEL_WASM_DIR || path.resolve(root, '../build/wasm-artifacts');
await mkdir(path.join(root, 'dist'), { recursive: true });
for (const name of ['voxec_wasm.mjs', 'voxec_wasm.wasm'])
  await copyFile(path.join(source, name), path.join(root, 'dist', name));
const licenses = path.join(root, 'dist/licenses');
await mkdir(licenses, { recursive: true });
const sourceNames = new Set(await readdir(path.join(source, 'licenses')));
for (const name of await readdir(licenses))
  if (!sourceNames.has(name)) await unlink(path.join(licenses, name));
await cp(path.join(source, 'licenses'), licenses, { recursive: true });
await copyFile(path.join(source, 'sources.lock.json'), path.join(root, 'dist/sources.lock.json'));
console.log(`Staged WASM artifacts from ${source}`);
