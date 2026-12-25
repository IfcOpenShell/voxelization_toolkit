export interface ProgressEvent {
  command: string; phase: string;
  completed: number; total: number;
  /** Command-local fraction from zero to one. */
  fraction: number;
}
export type BufferInput = ArrayBuffer | ArrayBufferView;
export type DomainArray = Uint8Array | Uint32Array | Float32Array;
export type Argument = number | boolean | string | string[] | BufferInput | VoxelGrid | null;
export interface VoxelDescriptor { name: string; bits: number; }
export interface GridInfo {
  voxelSize: number; chunkSize: number; valueBits: number; count: number;
  origin: number[]; extents: number[]; gridOffset: number[];
  occupiedBounds: [number[], number[]] | null;
  valueType: VoxelDescriptor;
}
export class VoxelGrid {
  private constructor();
  readonly disposed: boolean;
  info(): GridInfo;
  valueType(): VoxelDescriptor;
  hasValueType(descriptor: VoxelDescriptor): boolean;
  /** Inclusive occupied bounds in global voxel indices, or null when empty. */
  occupiedBounds(): [number[], number[]] | null;
  count(): number;
  /** XYZ C-order (Z fastest) over inclusive occupied bounds. Owned copy. */
  getDomain(): DomainArray;
  /** Allocated chunks only, in XYZ order; each owned array is explicit. */
  getDomainChunked(): DomainArray[];
  /** Global voxel coordinates to first scalar offset; null outside occupied bounds. */
  index(x: number, y: number, z: number): number | null;
  /** Compact chunk list index and first scalar offset; null for missing chunks/outside grid. */
  indexChunked(x: number, y: number, z: number): [number, number] | null;
  get_domain(): DomainArray;
  get_domain_chunked(): DomainArray[];
  index_chunked(x: number, y: number, z: number): [number, number] | null;
  /** Bulk normal-grid readback. Coordinates are global voxel indices; 4 floats per sample (nx,ny,nz,curvature). */
  normalSamples(): { coordinates: Int32Array; normals: Float32Array };
  /** Packed global Int32 XYZ queries on a bit/uint8/uint32 grid. Out-of-domain values are zero. */
  valuesAt(coordinates: Int32Array): Uint32Array;
  /** Global chunk coordinates (offset by info().gridOffset). Includes allocated zero chunks. */
  hasChunk(x: number, y: number, z: number): boolean;
  /** Global voxel-grid coordinates, matching the Python wrapper. */
  get(x: number, y: number, z: number): boolean | number | number[] | null;
  dispose(): void;
}
export interface IndexedOptions {
  VOXELSIZE?: number; CHUNKSIZE?: number;
  type?: 'bit' | 'uint8' | 'uint32' | 'float32' | 'eigenvalues' | 'normal_curvature';
  method?: 'surface' | 'volume'; vertex_type?: 'float32' | 'float64';
  index_type?: 'uint8' | 'uint16' | 'uint32' | 'int32';
  execution_mode?: 'single_pass' | 'two_pass'; backend?: 'cpu'; device?: 0; epsilon?: number;
  padding?: number; grid?: VoxelGrid;
  /** Complete uint32 triangle partition; volume fills each range independently. */
  ranges?: BufferInput;
}
export interface HierarchicalTraversalOptions extends Pick<IndexedOptions,
  'vertex_type' | 'index_type' | 'execution_mode' | 'backend' | 'device' | 'epsilon'> {
  factor?: number; levels?: number;
  /** Little-endian uint32 (firstTriangle, triangleCount) pairs covering the mesh. */
  ranges?: BufferInput;
}
export interface VoxelToolkit {
  readonly liveHandles: number;
  onProgress?: (event: ProgressEvent) => void;
  commands(): Record<string, {name: string; type: string; required: boolean}[]>;
  run(name: string, args?: Argument[], kwargs?: Record<string, Argument>): number | string | string[] | VoxelGrid | undefined;
  writeFile(path: string, input: BufferInput): void;
  readFile(path: string): Uint8Array;
  unlink(path: string): void;
}
export function initVoxelization(options?: {
  voxelSize?: number; chunkSize?: number; wasmBinary?: Uint8Array;
  onProgress?: (event: ProgressEvent) => void;
  locateFile?: (path: string, prefix: string) => string;
  print?: (text: string) => void; printErr?: (text: string) => void;
}): Promise<VoxelToolkit>;
