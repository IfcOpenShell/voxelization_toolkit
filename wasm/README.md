# @ifcopenshell/voxelization_toolkit

WebAssembly bindings for the IfcOpenShell Voxelization Toolkit, for Node.js 22.18.0+
and browsers. Includes CPU triangle-mesh voxelization, voxel operations and
hierarchical exterior traversal. TypeScript declarations are included.

```sh
npm install @ifcopenshell/voxelization_toolkit
```

```js
import { initVoxelization } from '@ifcopenshell/voxelization_toolkit';

const toolkit = await initVoxelization({ voxelSize: 0.1, chunkSize: 16 });
const vertices = new Float32Array([0, 0, 0, 1, 0, 0, 0, 1, 0]);
const indices = new Uint32Array([0, 1, 2]);
const grid = toolkit.run('voxelize_indexed', [vertices, indices]);
try {
  console.log(grid.count());
} finally {
  grid.dispose();
}
```

Call `dispose()` on returned voxel objects to release native memory. Operations
are synchronous; use a Web Worker for expensive operations in a browser.
This build excludes IFC file parsing, OCCT shape commands and CUDA.

Serve `voxec_wasm.wasm` alongside the generated `voxec_wasm.mjs`. If your bundler
moves it, pass Emscripten's `locateFile` or `wasmBinary` option to
`initVoxelization`.

[API and build documentation](https://github.com/IfcOpenShell/voxelization_toolkit/blob/master/wasm/DEVELOPMENT.md)
| [Source](https://github.com/IfcOpenShell/voxelization_toolkit)

MIT licensed; bundled dependency licenses are in `dist/licenses`.
