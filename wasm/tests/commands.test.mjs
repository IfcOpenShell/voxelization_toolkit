import { beforeAll, afterEach, describe, expect, it } from 'vitest';
import { createVoxelToolkit, VoxelGrid } from '../src/index.mjs';
import { readFileSync } from 'node:fs';

const points=[2.2,2.2,2.2, 3.2,2.2,2.2, 3.2,3.2,2.2, 2.2,3.2,2.2,
  2.2,2.2,3.2, 3.2,2.2,3.2, 3.2,3.2,3.2, 2.2,3.2,3.2];
const faces=[0,2,1,0,3,2,4,5,6,4,6,7,0,1,5,0,5,4,1,2,6,1,6,5,2,3,7,2,7,6,3,0,4,3,4,7];
let toolkit;
let owned=[];
function keep(value) { if(value instanceof VoxelGrid) owned.push(value); return value; }
function cube(options={}) { return keep(toolkit.voxelizeIndexed(new Float32Array(points),new Uint32Array(faces),options)); }
beforeAll(async()=>{ toolkit=await createVoxelToolkit({voxelSize:.25,chunkSize:4}); });
afterEach(()=>{ for(const value of owned) value.dispose(); owned=[]; expect(toolkit.liveHandles).toBe(0); });

describe('compiled WASM command registry',()=>{
  it('contains voxel commands and excludes IFC support',()=>{
    const names=Object.keys(toolkit.commands());
    for(const name of ['voxelize','voxelize_indexed','copy','union','count','traverse','normal_estimate','free']) expect(names).toContain(name);
    for(const name of ['parse','create_geometry','export_ifc','filter_properties']) expect(names).not.toContain(name);
    expect(toolkit.commands().voxelize_indexed[0]).toEqual({name:'vertices',type:'buffer',required:true});
  });
  it('voxelizes Float32/UInt32 indexed geometry through the real kernel',()=>{
    const grid=cube();
    expect(grid.info().count).toBe(98);
    expect(grid.info().valueBits).toBe(1);
    expect(grid.get(8,10,10)).toBe(true);
    expect(grid.get(10,10,10)).toBe(false);
    expect(grid.get(-2147483648,2147483647,0)).toBe(null);
    expect(toolkit.run('count',[grid])).toBe(98);
  });
  it('keeps the existing serialized-geometry voxelize command available',()=>{
    // Generated with docker/rocky8/export-shape.cpp and OCCT 7.8.1.
    const shape=readFileSync(new URL('./fixtures/box.brep',import.meta.url),'utf8');
    for(const algorithm of ['existing','two_pass']) {
      const grid=keep(toolkit.run('voxelize',[shape],{algorithm}));
      expect(grid.count()).toBe(98);
    }
  });
  it('honours typed-array subviews and supports Float64/UInt16',()=>{
    const backing=new Float64Array(points.length+6); backing.fill(Number.NaN); backing.set(points,3);
    const indices=new Uint16Array(faces.length+4); indices.fill(65535); indices.set(faces,2);
    const grid=keep(toolkit.run('voxelize_indexed',[backing.subarray(3,-3),indices.subarray(2,-2)]));
    expect(grid.count()).toBe(98);
  });
  it('accepts byte buffers and retains results after input mutation',()=>{
    const vertices=new Float32Array(points), indices=new Uint32Array(faces);
    const grid=keep(toolkit.voxelizeIndexed(new DataView(vertices.buffer),indices.buffer));
    vertices.fill(Number.NaN); indices.fill(9999);
    expect(grid.count()).toBe(98);
  });
  it('fills volume and supports the runtime value formats',()=>{
    for(const [type,bits] of [['bit',1],['uint8',8],['uint32',32],['normal_curvature',64]]) {
      const grid=cube({type}); expect(grid.info().valueBits).toBe(bits); expect(grid.count()).toBe(98);
    }
    const volume=cube({method:'volume'}); expect(volume.count()).toBe(125); expect(volume.get(10,10,10)).toBe(true);
  });
  it('composes commands and safely shares aliases',()=>{
    const grid=cube(); const copied=keep(toolkit.run('copy',[grid]));
    const union=keep(toolkit.run('union',[grid,copied]));
    expect(union.count()).toBe(98);
    const first=keep(toolkit.run('set',[],{x:0,y:0,z:0}));
    const alias=keep(toolkit.run('set',[],{x:1,y:0,z:0,input:first}));
    first.dispose(); expect(alias.count()).toBe(2);
    toolkit.run('free',[alias]); expect(alias.disposed).toBe(true);
    expect(()=>alias.info()).toThrow(/disposed/);
  });
  it('supports command files through the virtual filesystem',()=>{
    const grid=cube(); toolkit.run('export_csv',[],{filename:'/points.csv',input:grid});
    const text=new TextDecoder().decode(toolkit.readFile('/points.csv'));
    expect(text.length).toBeGreaterThan(0); toolkit.unlink('/points.csv');
    toolkit.writeFile('/bytes.bin',new Uint8Array([1,2,3]).subarray(1));
    expect([...toolkit.readFile('/bytes.bin')]).toEqual([2,3]); toolkit.unlink('/bytes.bin');
  });
  it('propagates errors and releases temporary buffers on failure',()=>{
    const vertices=new Float32Array(points), indices=new Uint32Array(faces); indices[0]=100;
    expect(()=>toolkit.voxelizeIndexed(vertices,indices)).toThrow(/outside/);
    expect(()=>toolkit.voxelizeIndexed(new Uint8Array(5),new Uint32Array(faces))).toThrow(/XYZ/);
    expect(()=>toolkit.voxelizeIndexed(new Float32Array(points),new Int32Array([-1,0,1]))).toThrow(/outside/);
    expect(()=>toolkit.voxelizeIndexed(new Float32Array(points),new Uint32Array(faces),{backend:'cuda'})).toThrow(/unavailable/);
    expect(()=>toolkit.voxelizeIndexed(new Float32Array(points),new Uint32Array(faces),{VOXELSIZE:1e-8})).toThrow(/address space/);
    expect(()=>toolkit.run('does_not_exist')).toThrow(/No operation/);
    expect(()=>toolkit.run('voxelize_indexed',[vertices])).toThrow(/Missing required/);
    expect(()=>toolkit.run('count',[1,2])).toThrow(/Too many/);
    expect(()=>toolkit.run('voxelize_indexed',[vertices,new Uint32Array(faces)],{vertices})).toThrow(/twice/);
    expect(toolkit.liveHandles).toBe(0);
  });
  it('rejects nonfinite coordinates, invalid types and disposed inputs',()=>{
    const vertices=new Float32Array(points); vertices[0]=Infinity;
    expect(()=>toolkit.voxelizeIndexed(vertices,new Uint32Array(faces))).toThrow(/finite/);
    expect(()=>toolkit.voxelizeIndexed(new Int16Array(points),new Uint32Array(faces))).toThrow(/Unsupported typed/);
    const grid=cube(); grid.dispose(); grid.dispose();
    expect(()=>toolkit.run('copy',[grid])).toThrow(/disposed/);
  });
  it('keeps independent module instances and rejects foreign handles',async()=>{
    const other=await createVoxelToolkit({voxelSize:.25,chunkSize:4});
    const grid=cube(); expect(()=>other.run('count',[grid])).toThrow(/different WASM/);
    expect(other.liveHandles).toBe(0);
  });
  it('does not leak command temporaries across repeated calls',()=>{
    for(let i=0;i<50;++i) { const grid=cube(); expect(grid.count()).toBe(98); grid.dispose(); }
    expect(toolkit.liveHandles).toBe(0);
  });
});
