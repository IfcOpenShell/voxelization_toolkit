const states = new WeakMap();
const internal = Symbol('voxec handle');
const encoder = new TextEncoder();

function state(value, owner) {
  const result = states.get(value);
  if (!result || result.owner !== owner) throw new TypeError('Object belongs to a different WASM instance');
  if (!result.id) throw new Error('Object has been disposed');
  return result;
}
class WasmValue {
  constructor(token, owner, id) {
    if (token !== internal) throw new TypeError('Objects are created by voxec commands');
    states.set(this, { owner, id });
  }
  get disposed() { return !states.get(this).id; }
  dispose() {
    const value = states.get(this);
    if (value.id) { value.owner.module._voxec_release(value.id); value.id = 0; }
  }
}
export class VoxelGrid extends WasmValue {
  info() {
    const value = states.get(this); const { id } = state(this, value.owner);
    return value.owner.json(value.owner.module._voxec_grid_info(id));
  }
  count() { const value = states.get(this); return value.owner.run('count', [this]); }
  /** Global chunk coordinates; allocated zero chunks are present. */
  hasChunk(x, y, z) {
    if (![x, y, z].every(n => Number.isInteger(n) && n >= -2147483648 && n <= 2147483647))
      throw new RangeError('Chunk coordinates must be 32-bit integers');
    const value = states.get(this); const { id } = state(this, value.owner);
    return value.owner.json(value.owner.module._voxec_grid_has_chunk(id, x, y, z));
  }
  get(x, y, z) {
    if (![x, y, z].every(n => Number.isInteger(n) && n >= -2147483648 && n <= 2147483647))
      throw new RangeError('Voxel coordinates must be 32-bit integers');
    const value = states.get(this); const { id } = state(this, value.owner);
    return value.owner.json(value.owner.module._voxec_grid_get(id, x, y, z));
  }
}

function bufferView(value) {
  if (value instanceof ArrayBuffer) return { bytes: new Uint8Array(value), scalar: 0 };
  if (!ArrayBuffer.isView(value)) return null;
  let scalar;
  if (value instanceof DataView || value instanceof Uint8Array) scalar = 0;
  else if (value instanceof Float32Array) scalar = 1;
  else if (value instanceof Float64Array) scalar = 2;
  else if (value instanceof Uint16Array) scalar = 4;
  else if (value instanceof Uint32Array) scalar = 5;
  else if (value instanceof Int32Array) scalar = 6;
  else throw new TypeError('Unsupported typed array scalar format');
  return { bytes: new Uint8Array(value.buffer, value.byteOffset, value.byteLength), scalar };
}

class Toolkit {
  constructor(module, context) { this.module = module; this.context = context; }
  json(pointer) {
    const result = JSON.parse(this.module.UTF8ToString(pointer));
    if (result && typeof result === 'object' && 'error' in result) throw new Error(result.error);
    return result;
  }
  get liveHandles() { return this.module._voxec_live_handles(); }
  commands() { return this.json(this.module._voxec_commands()); }
  encode(value, temporaries) {
    if (value instanceof WasmValue) return { $handle: state(value, this).id };
    const view = bufferView(value);
    if (view) {
      // Snapshot before malloc: a view may itself refer to WASM memory, whose JS
      // ArrayBuffer can be detached by memory growth during this allocation.
      const bytes = view.bytes.slice();
      const pointer = this.module._malloc(Math.max(bytes.byteLength, 1));
      if (!pointer) throw new Error('WASM buffer allocation failed');
      let id;
      try {
        this.module.HEAPU8.set(bytes, pointer);
        id = this.module._voxec_buffer_create(pointer, bytes.byteLength, view.scalar);
        if (!id) throw new Error(this.module.UTF8ToString(this.module._voxec_last_error()));
      } finally { this.module._free(pointer); }
      temporaries.push(id);
      return { $handle: id };
    }
    if (typeof value === 'number') {
      if (!Number.isFinite(value)) throw new TypeError('Numbers must be finite');
      return value;
    }
    if (typeof value === 'string' || value === null) return value;
    if (Array.isArray(value) && value.every(item => typeof item === 'string')) return value;
    throw new TypeError('Expected a scalar, string sequence, buffer, or voxec object');
  }
  run(name, args = [], kwargs = {}) {
    if (typeof name !== 'string' || !Array.isArray(args) || !kwargs || typeof kwargs !== 'object' || Array.isArray(kwargs))
      throw new TypeError('run expects a command name, positional array, and keyword object');
    if (name === 'free') {
      if (args.length > 1 || Object.keys(kwargs).some(key => key !== 'input') || (args.length && 'input' in kwargs))
        throw new TypeError('free expects exactly one input');
      const value = args.length ? args[0] : kwargs.input;
      if (!(value instanceof VoxelGrid)) throw new TypeError('free expects a voxel grid');
      state(value, this); value.dispose(); return undefined;
    }
    const temporaries = [];
    let pointer = 0;
    try {
      const encoded = {
        name, context: this.context,
        args: args.map(value => this.encode(value, temporaries)),
        kwargs: Object.fromEntries(Object.entries(kwargs).map(([key, value]) => [key, this.encode(value, temporaries)])),
      };
      const bytes = encoder.encode(JSON.stringify(encoded));
      pointer = this.module._malloc(bytes.length + 1);
      if (!pointer) throw new Error('WASM request allocation failed');
      this.module.HEAPU8.set(bytes, pointer);
      this.module.HEAPU8[pointer + bytes.length] = 0;
      const result = this.json(this.module._voxec_invoke(pointer));
      if (result.kind === 'voxels') return new VoxelGrid(internal, this, result.handle);
      if (result.kind === 'void') return undefined;
      if (result.kind === 'value') return result.value;
      throw new Error('Unsupported WASM result');
    } finally {
      if (pointer) this.module._free(pointer);
      for (const id of temporaries) this.module._voxec_release(id);
    }
  }
  voxelizeIndexed(vertices, indices, options = {}) {
    return this.run('voxelize_indexed', [vertices, indices], options);
  }
  hierarchicalTraversalIndexed(input, vertices, indices, seed, options = {}) {
    return this.run('hierarchical_traversal_indexed', [input, vertices, indices, seed], options);
  }
  writeFile(path, input) {
    const view = bufferView(input);
    if (!view) throw new TypeError('writeFile expects a buffer');
    this.module.FS.writeFile(path, view.bytes);
  }
  readFile(path) { return this.module.FS.readFile(path).slice(); }
  unlink(path) { this.module.FS.unlink(path); }
}

/** Each instance owns a separate WASM module and handle table. Calls are synchronous. */
export async function createVoxelToolkit({ voxelSize = .05, chunkSize = 16, ...moduleOptions } = {}) {
  if (!Number.isFinite(voxelSize) || voxelSize <= 0 || !Number.isInteger(chunkSize) || chunkSize <= 0 || chunkSize > 2147483647)
    throw new RangeError('Invalid default voxel size or chunk size');
  const { default: factory } = await import('../dist/voxec_wasm.mjs');
  const module = await factory({ print: () => {}, ...moduleOptions });
  return new Toolkit(module, { VOXELSIZE: voxelSize, CHUNKSIZE: chunkSize, THREADS: 1 });
}
