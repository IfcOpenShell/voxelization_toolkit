export type BufferInput = ArrayBuffer | ArrayBufferView;
export type Argument = number | string | string[] | BufferInput | VoxelGrid | null;
export interface GridInfo {
  voxelSize: number; chunkSize: number; valueBits: number; count: number;
  origin: number[]; extents: number[]; gridOffset: number[];
}
export class VoxelGrid {
  private constructor();
  readonly disposed: boolean;
  info(): GridInfo;
  count(): number;
  /** Global chunk coordinates (offset by info().gridOffset). Includes allocated zero chunks. */
  hasChunk(x: number, y: number, z: number): boolean;
  /** Global voxel-grid coordinates, matching the Python wrapper. */
  get(x: number, y: number, z: number): boolean | number | number[] | null;
  dispose(): void;
}
export interface IndexedOptions {
  VOXELSIZE?: number; CHUNKSIZE?: number;
  type?: 'bit' | 'uint8' | 'uint32' | 'normal_curvature';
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
  commands(): Record<string, {name: string; type: string; required: boolean}[]>;
  run(name: string, args?: Argument[], kwargs?: Record<string, Argument>): number | string | string[] | VoxelGrid | undefined;
  voxelizeIndexed(vertices: BufferInput, indices: BufferInput, options?: IndexedOptions): VoxelGrid;
  hierarchicalTraversalIndexed(input: VoxelGrid, vertices: BufferInput, indices: BufferInput,
    seed: VoxelGrid, options?: HierarchicalTraversalOptions): VoxelGrid;
  writeFile(path: string, input: BufferInput): void;
  readFile(path: string): Uint8Array;
  unlink(path: string): void;
}
export function createVoxelToolkit(options?: {
  voxelSize?: number; chunkSize?: number; wasmBinary?: Uint8Array;
  locateFile?: (path: string, prefix: string) => string;
  print?: (text: string) => void; printErr?: (text: string) => void;
}): Promise<VoxelToolkit>;
