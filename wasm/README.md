# voxec WebAssembly

Handwritten C and JavaScript bindings expose the voxec command registry. This
build includes CPU indexed voxelization, storage and voxel traversal operations.
It excludes OCCT, IfcOpenShell and CUDA. Shape-based commands (`voxelize`, `plane`,
`halfspace`, `dump_surfaces`, `local_sweep`, `local_move`, and the surfaces-based
`hierarchical_traversal` command) are not registered.
**Indexed hierarchical exterior traversal is supported** through
`toolkit.run("hierarchical_traversal_indexed", [coarse, vertices, indices, seed], options)`.
It requires neither OCCT nor IfcOpenShell.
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
const grid = toolkit.run("voxelize_indexed", [vertices, indices]);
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

## Indexed hierarchical traversal

```js
const coarse = toolkit.run("voxelize_indexed", [vertices, indices]);
const seed = toolkit.run('constant_like', [coarse, 0]);
const p = coarse.info().origin.map(x => x + coarse.info().voxelSize / 2);
const seedAlias = toolkit.run('set', p, { input: seed }); // Padded exterior corner.
let fine;
try {
  fine = toolkit.run("hierarchical_traversal_indexed", [coarse, vertices, indices, seed],
    { factor: 2, levels: 3, execution_mode: 'two_pass' });
  console.log(fine.info()); // One eighth of the coarse voxel width.
} finally {
  fine?.dispose(); seedAlias.dispose(); seed.dispose(); coarse.dispose();
}
```

Use the same packed triangle buffers for coarse voxelization and refinement.
The input is a surface barrier, and seeds must lie in empty known exterior cells.
`levels: 0` returns coarse exterior traversal. Defaults are `factor: 2`,
`levels: 1`, `execution_mode: 'two_pass'`, CPU, and zero epsilon. The generic form
is `toolkit.run('hierarchical_traversal_indexed', [coarse, vertices, indices, seed], options)`.

Pass `ranges: new Uint32Array([firstTriangle, triangleCount, ...])` in the options
to enable cached mesh-range AABB filtering before fine voxelization. Ranges must
form an ordered complete partition of the triangle buffer. The per-element
exporter uses whole product-mesh ranges; these can contain multiple disconnected
components. Per-component ranges are also valid when explicitly contiguous.
Bounds are calculated from triangles. A packed boolean mask skips disabled
mesh/component ranges and keeps them disabled at subsequent levels; input
triangles and range arrays retain their original layout. Omitting ranges
preserves the unfiltered path.

The returned grid is only the finest refined-domain exterior mask. One means
reachable exterior; zero within its domain means unreached, including barriers.
`fine.hasChunk(cx, cy, cz)` reports allocation at **global chunk coordinates**;
these run from `info().gridOffset` up to that offset plus `extents / chunkSize`.
It includes allocated constant-zero chunks. A false result identifies an
unrefined chunk, whose classification must be obtained from an earlier level.
`get()` alone cannot distinguish an allocated zero from an unallocated chunk.
This refined-domain interpretation applies when `levels > 0`; a depth-zero
traversal classifies the whole coarse input grid, even where its mask has null chunks.
Keep separately computed depth results if a complete multilevel view is needed;
the command does not return its internal history. See
[adaptive traversal semantics](../README.md#hierarchical_traversal).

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
It also checks indexed hierarchical refinement against uniform traversal in
both CPU modes, allocated-zero domain visibility, and refinement error cleanup.
