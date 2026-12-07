import { stat, readdir } from 'node:fs/promises';

for (const name of ['src/index.mjs', 'src/index.d.ts', 'dist/voxec_wasm.mjs',
  'dist/voxec_wasm.wasm', 'dist/sources.lock.json', 'LICENSE']) {
  if (!(await stat(new URL(name, import.meta.url))).size) throw new Error(`Empty package file: ${name}`);
}
if (!(await readdir(new URL('dist/licenses/', import.meta.url))).length)
  throw new Error('Missing dependency licenses; run npm run stage first');
