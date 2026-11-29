# voxec WebAssembly

Handwritten C and JavaScript bindings expose the voxec command registry. This
build includes CPU indexed voxelization, storage and voxel traversal operations.
It excludes OCCT, IfcOpenShell and CUDA. Shape-based commands (`voxelize`, `plane`,
`halfspace`, `dump_surfaces`, `local_sweep`, `local_move`, and the surfaces-based
`hierarchical_traversal` command) are not registered.
There is no SWIG, Embind or generated TypeScript binding layer.

## Build and test

From the repository root, with Docker and Node.js 24 or newer:

```sh
docker build --target artifacts --output type=local,dest=build/wasm-artifacts -f docker/wasm/Dockerfile .
cd wasm
npm ci --ignore-scripts
npm run stage
npm test
npm pack
```

The Dockerfile pins Emscripten 5.0.7 and builds static Boost and RAJA dependencies,
with Eigen headers. Versions are recorded in `sources.lock.json`. The first build
takes several minutes; subsequent builds reuse dependency layers and compiled
objects. WASM-specific cache IDs keep these objects separate from native builds.
`VOXEL_WASM_DIR` can override the artifact directory used by `npm run stage`.

The `build_wasm.yml` workflow follows the reference IfcOpenShell workflow's
checkout, Node setup, pinned toolchain, dependency cache, build, artifact checks,
Vitest and upload stages. Public dependency sources replace its separate build
repository. No IfcOpenShell checkout, SDK or libraries enter this build.

`dist/voxec_wasm.mjs` and `dist/voxec_wasm.wasm` are generated artifacts. `npm pack`
includes them with the handwritten adapter and declarations. Host the `.wasm`
file alongside the generated `.mjs` file, or supply Emscripten's `locateFile` /
`wasmBinary` option when a bundler places it elsewhere.
The package also includes dependency licenses and source version metadata under
`dist`. Dependency source URLs are recorded directly in the Dockerfile.

## Indexed geometry

```js
import { createVoxelToolkit } from 'voxec-wasm';

const toolkit = await createVoxelToolkit({ voxelSize: 0.1, chunkSize: 16 });
const vertices = new Float32Array([0, 0, 0, 1, 0, 0, 0, 1, 0]);
const indices = new Uint32Array([0, 1, 2]);
const grid = toolkit.voxelizeIndexed(vertices, indices);
try {
  console.log(grid.count(), grid.info());
  const copy = toolkit.run('copy', [grid]);
  try { console.log(toolkit.run('count', [copy])); }
  finally { copy.dispose(); }
} finally { grid.dispose(); }
```

Vertices accept `Float32Array` or `Float64Array`; indices accept `Uint16Array`,
`Uint32Array` or nonnegative `Int32Array`. `ArrayBuffer`, `DataView` and
`Uint8Array` supply raw bytes (Float32 vertices / UInt32 indices by default).
For byte indices pass `{ index_type: 'uint8' }`. Nonzero byte offsets and view
lengths are respected. Input bytes are copied; callers can reuse their arrays
after the synchronous operation returns. See the [format contract](../README.md#voxelize_indexed).

Pass `{ execution_mode: 'single_pass' }` for direct triangle rasterization, or
`{ execution_mode: 'two_pass' }` for coarse allocation followed by detailed tests.
Indexed input retains `two_pass` as its default. Both modes execute on CPU.

## Other commands and object lifetime

`toolkit.commands()` returns command argument metadata, and
`toolkit.run(name, positionalArray, keywordObject)` invokes a command. Strings,
numbers, string sequences, buffers and returned voxel objects are supported.
File commands use the instance's in-memory filesystem,
accessible through `writeFile`, `readFile` and `unlink`.

Returned objects own native handles. Call `dispose()` explicitly; JavaScript GC
does not release them. Disposal is idempotent and aliases share native ownership,
so disposing one returned alias keeps other aliases valid. `run('free', [grid])`
releases that grid's handle. Disposed inputs and objects from another toolkit
instance are rejected. `grid.get(x,y,z)` uses global voxel-grid coordinates;
coordinates outside the allocated extent return `null`.

Calls execute synchronously on one CPU thread. Long operations should run in a
Web Worker to keep a browser UI responsive. There is no GPU selection or dynamic
plugin loading in this distribution. Vitest loads the actual compiled module;
it checks voxel results, command composition, input views, errors, virtual files,
handle aliases, repeated disposal and the absence of OCCT and IFC commands.
