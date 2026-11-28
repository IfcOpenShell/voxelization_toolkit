import { mkdir, copyFile, cp } from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
const root = path.dirname(fileURLToPath(import.meta.url));
const source = process.env.VOXEL_WASM_DIR || path.resolve(root, '../build/wasm-artifacts');
await mkdir(path.join(root, 'dist'), { recursive: true });
for (const name of ['voxec_wasm.mjs', 'voxec_wasm.wasm'])
  await copyFile(path.join(source, name), path.join(root, 'dist', name));
await cp(path.join(source, 'licenses'), path.join(root, 'dist/licenses'), { recursive: true });
await copyFile(path.join(source, 'sources.lock.json'), path.join(root, 'dist/sources.lock.json'));
console.log(`Staged WASM artifacts from ${source}`);
