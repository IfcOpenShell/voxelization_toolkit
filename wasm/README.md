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

Arguments declared as `length` also expose explicit integer (`i`) and real (`f`)
aliases. For example, `{dxi: 1, dyi: 0, dzi: 0}` shifts by one voxel, while
`{dxf: 1, dyf: 0, dzf: 0}` shifts by one model unit. This works even when JS
serializes the number as an integer. Supply only one form of each argument;
`toolkit.commands()` lists the generated aliases.

`grid.getDomain()` (alias `get_domain()`) returns a flat typed array over
`grid.occupiedBounds()`, including zeros between occupied voxels. XYZ order has
Z varying fastest. Bits and uint8 values use `Uint8Array` (bits are unpacked to
0/1); uint32 uses `Uint32Array`. Normal grids use `Float32Array` with four decoded
components per voxel: nx, ny, nz, curvature.
Empty grids return an empty array of the corresponding type.

`grid.valueType()` returns the semantic descriptor `{name, bits}`, also available
as `grid.info().valueType`. `grid.hasValueType({name: 'normal_curvature', bits: 64})`
checks the descriptor rather than treating a bit width as a type identifier.
`info().valueBits` remains available for storage-size reporting.

`grid.getDomainChunked()` (alias `get_domain_chunked()`) returns a list of typed
arrays for allocated chunks in XYZ order. Unallocated chunks are omitted;
allocated zero chunks are included. Each chunk array covers its full cubic
domain in the same XYZ order, expanding primitives into explicit values. Native
storage is unchanged. All returned arrays are owned copies that survive disposal
of the grid and WASM memory growth.

`grid.index(i,j,k)` returns the first scalar offset in `getDomain()`, or `null`
outside occupied bounds. `grid.indexChunked(i,j,k)` (alias `index_chunked()`)
returns `[chunkListIndex, scalarOffset]`, or `null` for unallocated chunks or
coordinates outside the grid. Both accept global voxel indices, including
negative indices. Offsets point to the first of four components for normals.
Export the arrays again after modifying a grid; indexes describe its current state.

```js
const values = grid.getDomain();
const offset = grid.index(i, j, k);
if (offset !== null) console.log(values[offset]);
const chunks = grid.getDomainChunked();
const pair = grid.indexChunked(i, j, k);
if (pair !== null) console.log(chunks[pair[0]][pair[1]]);
```
Serve `voxec_wasm.wasm` alongside the generated `voxec_wasm.mjs`. If your bundler
moves it, pass Emscripten's `locateFile` or `wasmBinary` option to
`initVoxelization`.

[API and build documentation](https://github.com/IfcOpenShell/voxelization_toolkit/blob/master/wasm/DEVELOPMENT.md)
| [Source](https://github.com/IfcOpenShell/voxelization_toolkit)

MIT licensed; bundled dependency licenses are in `dist/licenses`.
