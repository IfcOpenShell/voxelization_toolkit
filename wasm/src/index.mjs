const states = new WeakMap();
const internal = Symbol('voxec handle');
const encoder = new TextEncoder();

function state(value, owner) {
  if (owner.notifying) throw new Error("Toolkit calls are not allowed inside onProgress");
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
    if (value.owner.notifying) throw new Error("Toolkit calls are not allowed inside onProgress");
    if (value.id) { value.owner.module._voxec_release(value.id); value.id = 0; }
  }
}
function domainFormat(type) {
  if (type.name === 'bit' || type.name === 'uint8') return { ArrayType: Uint8Array, components: 1 };
  if (type.name === 'uint32') return { ArrayType: Uint32Array, components: 1 };
  if (type.name === 'float32') return { ArrayType: Float32Array, components: 1 };
  if (type.name === 'eigenvalues') return { ArrayType: Float32Array, components: 3 };
  if (type.name === 'normal_curvature') return { ArrayType: Float32Array, components: 4 };
  throw new TypeError('Unsupported domain value format');
}
function checkedDomainLength(shape, components, bytesPerElement) {
  const length = shape.reduce((n, size) => n * size, components);
  if (!Number.isSafeInteger(length) || length < 0 || length * bytesPerElement > 0x7fffffff)
    throw new RangeError('Domain readback exceeds the WASM buffer address range');
  return length;
}
function gridCoordinate(x, y, z) {
  if (![x, y, z].every(n => Number.isInteger(n) && n >= -2147483648 && n <= 2147483647))
    throw new RangeError('Voxel coordinates must be 32-bit integers');
}
export class VoxelGrid extends WasmValue {
  /** Owned XYZ C-order values within occupied bounds (Z fastest). */
  getDomain() {
    const value = states.get(this), { id } = state(this, value.owner);
    const owner = value.owner, module = owner.module, info = this.info();
    const { ArrayType, components } = domainFormat(info.valueType);
    if (!info.occupiedBounds) return new ArrayType(0);
    const [lo, hi] = info.occupiedBounds;
    const length = checkedDomainLength(hi.map((v, a) => v - lo[a] + 1), components, ArrayType.BYTES_PER_ELEMENT);
    const bytes = length * ArrayType.BYTES_PER_ELEMENT;
    const pointer = module._malloc(Math.max(4, bytes));
    if (!pointer) throw new Error('Domain readback allocation failed');
    try {
      const count = owner.json(module._voxec_grid_get_domain(id, pointer, bytes));
      if (count !== length) throw new Error('Unexpected domain readback length');
      return new ArrayType(module.HEAPU8.buffer, pointer, length).slice();
    } finally { module._free(pointer); }
  }
  /** Owned explicit arrays for allocated chunks only, in XYZ order. */
  getDomainChunked() {
    const value = states.get(this), { id } = state(this, value.owner);
    const owner = value.owner, module = owner.module, info = this.info();
    const { ArrayType, components } = domainFormat(info.valueType);
    const count = owner.json(module._voxec_grid_domain_chunk_count(id));
    if (!count) return [];
    const length = checkedDomainLength([info.chunkSize, info.chunkSize, info.chunkSize], components, ArrayType.BYTES_PER_ELEMENT);
    const bytes = length * ArrayType.BYTES_PER_ELEMENT;
    const pointer = module._malloc(Math.max(4, bytes));
    if (!pointer) throw new Error('Domain readback allocation failed');
    try {
      const chunks = [];
      for (let i = 0; i < count; ++i) {
        const size = owner.json(module._voxec_grid_get_domain_chunked(id, i, pointer, bytes));
        if (size !== length) throw new Error('Unexpected chunk readback length');
        chunks.push(new ArrayType(module.HEAPU8.buffer, pointer, length).slice());
      }
      return chunks;
    } finally { module._free(pointer); }
  }
  /** First scalar offset in getDomain(), or null outside occupied bounds. */
  index(x, y, z) {
    gridCoordinate(x, y, z);
    const value = states.get(this), { id } = state(this, value.owner);
    return value.owner.json(value.owner.module._voxec_grid_index(id, x, y, z));
  }
  /** [compact chunk index, first scalar offset], or null for a missing chunk. */
  indexChunked(x, y, z) {
    gridCoordinate(x, y, z);
    const value = states.get(this), { id } = state(this, value.owner);
    return value.owner.json(value.owner.module._voxec_grid_index_chunked(id, x, y, z));
  }
  get_domain() { return this.getDomain(); }
  get_domain_chunked() { return this.getDomainChunked(); }
  index_chunked(x, y, z) { return this.indexChunked(x, y, z); }
  /** Integer-grid values at packed global Int32 XYZ coordinates. Owned copy. */
  valuesAt(coordinates) {
    const value=states.get(this); const {id}=state(this,value.owner);
    if (!(coordinates instanceof Int32Array) || coordinates.length%3) throw new TypeError('valuesAt expects packed Int32 XYZ coordinates');
    const snapshot=coordinates.slice(), n=snapshot.length/3, bytes=n*16;
    if (!Number.isSafeInteger(bytes) || bytes>0x7fffffff) throw new RangeError('Value readback exceeds the WASM buffer address range');
    const owner=value.owner,module=owner.module;
    const pointer=module._malloc(Math.max(4,bytes));
    if (!pointer) throw new Error('Value readback allocation failed');
    try {
      module.HEAPU8.set(new Uint8Array(snapshot.buffer),pointer);
      owner.json(module._voxec_grid_values_at(id,pointer,pointer+n*12,n));
      return new Uint32Array(module.HEAPU8.buffer,pointer+n*12,n).slice();
    } finally {module._free(pointer);}
  }
  /** Bulk global indices and decoded normal/curvature values. Owned JS copies. */
  normalSamples() {
    const value = states.get(this); const { id } = state(this, value.owner);
    const owner = value.owner, module = owner.module;
    const info = this.info();
    if (info.valueType.name !== 'normal_curvature') throw new TypeError('normalSamples requires a normal/curvature grid');
    const n = info.count;
    const width = 4;
    const bytes = n * (12 + width*4);
    if (!Number.isSafeInteger(bytes) || bytes > 0x7fffffff) throw new RangeError('Normal readback exceeds the WASM buffer address range');
    const pointer = module._malloc(Math.max(4, bytes));
    if (!pointer) throw new Error('Normal readback allocation failed');
    try {
      const count = owner.json(module._voxec_grid_normal_samples(id, pointer, pointer + n*12, n));
      return {
        coordinates: new Int32Array(module.HEAPU8.buffer, pointer, count*3).slice(),
        normals: new Float32Array(module.HEAPU8.buffer, pointer+n*12, count*width).slice(),
      };
    } finally { module._free(pointer); }
  }
  info() {
    const value = states.get(this); const { id } = state(this, value.owner);
    return value.owner.json(value.owner.module._voxec_grid_info(id));
  }
  valueType() { return this.info().valueType; }
  hasValueType(descriptor) {
    const type = this.valueType();
    return type.name === descriptor?.name && type.bits === descriptor?.bits;
  }
  /** Inclusive occupied bounds in global voxel indices, or null when empty. */
  occupiedBounds() { return this.info().occupiedBounds; }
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
  get onProgress() { return this._onProgress; }
  set onProgress(value) {
    if (value !== undefined && typeof value !== 'function') throw new TypeError('onProgress must be a function');
    this._onProgress = value;
    this.module.voxecProgressEnabled = !!value;
  }
  constructor(module, context, onProgress) {
    this.module = module; this.context = context; this.onProgress = onProgress;
    module.voxecProgress = event => {
      this.notifying = true;
      try { this.onProgress?.(event); }
      catch (error) { console.error('onProgress callback failed', error); }
      finally { this.notifying = false; }
    };
  }
  json(pointer) {
    const result = JSON.parse(this.module.UTF8ToString(pointer));
    if (result && typeof result === 'object' && 'error' in result) throw new Error(result.error);
    return result;
  }
  get liveHandles() { return this.module._voxec_live_handles(); }
  commands() { return this.json(this.module._voxec_commands()); }
  encode(value, temporaries) {
    if (typeof value === 'boolean') return value ? 1 : 0;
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
    if (this.notifying) throw new Error('Toolkit calls are not allowed inside onProgress');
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
  writeFile(path, input) {
    const view = bufferView(input);
    if (!view) throw new TypeError('writeFile expects a buffer');
    this.module.FS.writeFile(path, view.bytes);
  }
  readFile(path) { return this.module.FS.readFile(path).slice(); }
  unlink(path) { this.module.FS.unlink(path); }
}

/** Each instance owns a separate WASM module and handle table. Calls are synchronous. */
export async function initVoxelization({ voxelSize = .05, chunkSize = 16, onProgress, ...moduleOptions } = {}) {
  if (!Number.isFinite(voxelSize) || voxelSize <= 0 || !Number.isInteger(chunkSize) || chunkSize <= 0 || chunkSize > 2147483647)
    throw new RangeError('Invalid default voxel size or chunk size');
  if (onProgress !== undefined && typeof onProgress !== 'function') throw new TypeError('onProgress must be a function');
  const { default: factory } = await import('../dist/voxec_wasm.mjs');
  const module = await factory({ print: () => {}, ...moduleOptions });
  return new Toolkit(module, { VOXELSIZE: voxelSize, CHUNKSIZE: chunkSize, THREADS: 1 }, onProgress);
}
