import { beforeAll, afterEach, describe, expect, it } from 'vitest';
import { initVoxelization, VoxelGrid } from '../src/index.mjs';

const points=[2.2,2.2,2.2, 3.2,2.2,2.2, 3.2,3.2,2.2, 2.2,3.2,2.2,
  2.2,2.2,3.2, 3.2,2.2,3.2, 3.2,3.2,3.2, 2.2,3.2,3.2];
const faces=[0,2,1,0,3,2,4,5,6,4,6,7,0,1,5,0,5,4,1,2,6,1,6,5,2,3,7,2,7,6,3,0,4,3,4,7];
let toolkit;
let owned=[];
function keep(value) { if(value instanceof VoxelGrid) owned.push(value); return value; }
function cube(options={}) { return keep(toolkit.run('voxelize_indexed', [new Float32Array(points), new Uint32Array(faces)], options)); }
beforeAll(async()=>{ toolkit=await initVoxelization({voxelSize:.25,chunkSize:4}); });
afterEach(()=>{ for(const value of owned) value.dispose(); owned=[]; expect(toolkit.liveHandles).toBe(0); });

describe('compiled WASM command registry',()=>{
  it('reads eigenvalue triples and preserves occupied float zeros through arithmetic',()=>{
    const source=cube(),eigen=keep(toolkit.run('eigen_value',[source,2],{neighbourhood:'window'}));
    expect(eigen.valueType()).toEqual({name:'eigenvalues',bits:96});
    expect(eigen.count()).toBe(source.count());
    const domain=eigen.getDomain();
    expect(domain).toBeInstanceOf(Float32Array);
    expect(domain.length).toBe(source.getDomain().length*3);
    for(let i=0;i<domain.length;i+=3) {
      expect(domain[i]).toBeLessThanOrEqual(domain[i+1]);
      expect(domain[i+1]).toBeLessThanOrEqual(domain[i+2]);
    }
    const scalar=keep(toolkit.run('extract_scalar',[eigen],{field:'eigenvalue_2'}));
    expect(scalar.valueType()).toEqual({name:'float32',bits:32});
    expect(scalar.getDomain()).toBeInstanceOf(Float32Array);
    const zero=keep(toolkit.run('elemwise_subtract',[scalar,scalar]));
    expect(zero.count()).toBe(source.count());
    expect(zero.getDomain().every(v=>v===0)).toBe(true);
    expect(zero.getDomain().some(v=>Object.is(v,-0))).toBe(true);
    expect(keep(toolkit.run('filter',[zero],{equal:0})).count()).toBe(source.count());
    expect(keep(toolkit.run('elemwise_divide',[scalar,zero])).count()).toBe(0);
    const p=source.occupiedBounds()[0];
    expect(eigen.get(...p)).toHaveLength(3);
    expect(zero.get(...p)===0).toBe(true);
  });
  it('shift and sweep retain complete normal records through generic value buffers',()=>{
    const source=keep(toolkit.run('normal_estimate',[cube(),2]));
    const original=source.normalSamples();
    const shifted=keep(toolkit.run('shift',[source],{dxi:1,dyi:0,dzi:0}));
    const moved=shifted.normalSamples();
    expect(shifted.valueType()).toEqual(source.valueType());
    expect(shifted.count()).toBe(source.count());
    const expected=new Map(),records=new Set();
    for(let i=0;i<original.coordinates.length/3;++i) {
      const p=[...original.coordinates.slice(i*3,i*3+3)];p[0]++;
      const record=[...original.normals.slice(i*4,i*4+4)];
      expected.set(p.join(','),record);records.add(record.join(','));
    }
    for(let i=0;i<moved.coordinates.length/3;++i)
      expect([...moved.normals.slice(i*4,i*4+4)]).toEqual(expected.get([...moved.coordinates.slice(i*3,i*3+3)].join(',')));
    const swept=keep(toolkit.run('sweep',[source],{dxi:0,dyi:0,dzi:3}));
    const samples=swept.normalSamples();
    expect(swept.valueType()).toEqual(source.valueType());
    expect(swept.count()).toBeGreaterThan(source.count());
    for(let i=0;i<samples.coordinates.length/3;++i)
      expect(records.has([...samples.normals.slice(i*4,i*4+4)].join(','))).toBe(true);
  });
  it('expands length arguments into explicit integer and real aliases',()=>{
    const source=cube(),specs=toolkit.commands().shift;
    expect(specs.slice(0,6).map(s=>s.name)).toEqual(['input','dx','dy','dz','until','max']);
    expect(specs.find(s=>s.name==='dxi')).toEqual({name:'dxi',type:'integer',required:false});
    expect(specs.find(s=>s.name==='dxf')).toEqual({name:'dxf',type:'real',required:false});
    const integer=keep(toolkit.run('shift',[source],{dxi:1,dyi:0,dzi:0}));
    const real=keep(toolkit.run('shift',[source],{dxf:1,dyf:0,dzf:0}));
    const legacy=keep(toolkit.run('shift',[source,1,0,0]));
    expect(integer.occupiedBounds()).toEqual(legacy.occupiedBounds());
    expect(integer.occupiedBounds()[0][0]).toBe(source.occupiedBounds()[0][0]+1);
    expect(real.occupiedBounds()[0][0]).toBe(source.occupiedBounds()[0][0]+4);
    expect(()=>toolkit.run('shift',[source],{dx:1,dxi:1,dyi:0,dzi:0})).toThrow(/multiple times/);
    expect(()=>toolkit.run('shift',[source],{dxi:1,dxf:1,dyi:0,dzi:0})).toThrow(/multiple times/);
    expect(()=>toolkit.run('shift',[source],{dxi:1.5,dyi:0,dzi:0})).toThrow(/integer/);
    expect(()=>toolkit.run('shift',[source],{dyi:0,dzi:0})).toThrow(/Missing required.*dx/);
    expect(keep(toolkit.run('filter',[source],{equali:1})).count()).toBe(source.count());
  });
  it('fills opposite sides of a midplane with configurable exterior corner seeds',()=>{
    const grid=cube(),info=grid.info();
    const midZ=info.origin[2]+info.extents[2]*info.voxelSize/2;
    const plane=keep(toolkit.run('plane',[grid,0,0,1,-midZ]));
    expect(()=>toolkit.run('exterior',[plane])).toThrow(/padding/);
    expect(()=>toolkit.run('exterior',[plane],{test_bounds:true})).toThrow(/padding/);
    const low=keep(toolkit.run('exterior',[plane],{test_bounds:false,seed:'minx_miny_minz'}));
    const high=keep(toolkit.run('exterior',[plane],{test_bounds:false,seed:'minx_miny_maxz'}));
    expect(low.count()).toBeGreaterThan(0);
    expect(high.count()).toBeGreaterThan(0);
    expect(keep(toolkit.run('intersect',[low,high])).count()).toBe(0);
    const covered=keep(toolkit.run('union',[keep(toolkit.run('union',[plane,low])),high]));
    expect(covered.count()).toBe(info.extents.reduce((n,v)=>n*v,1));
    expect(covered.getDomain().every(v=>v===1)).toBe(true);
    const empty=keep(toolkit.run('zeros',[grid]));
    expect(keep(toolkit.run('exterior',[empty])).count()).toBe(0);
    expect(keep(toolkit.run('exterior',[empty],{test_bounds:false})).count()).toBe(covered.count());
    expect(()=>toolkit.run('exterior',[plane],{test_bounds:false,seed:'invalid'})).toThrow(/seed/);
  });
  it('exposes semantic descriptors independently of storage size',()=>{
    for(const [type,bits] of [['bit',1],['uint8',8],['uint32',32],['normal_curvature',64],['float32',32],['eigenvalues',96]]) {
      const grid=cube({type});
      const descriptor={name:type,bits};
      expect(grid.valueType()).toEqual(descriptor);
      expect(grid.info().valueType).toEqual(descriptor);
      expect(grid.hasValueType(descriptor)).toBe(true);
      expect(grid.hasValueType({name:'different_type',bits})).toBe(false);
      expect(grid.hasValueType({name:type,bits:bits+1})).toBe(false);
      const copied=keep(toolkit.run('copy',[grid]));
      expect(copied.hasValueType(descriptor)).toBe(true);
    }
  });
  it('filters normal directions using a strict sense-agnostic dot predicate',()=>{
    const source=cube(),normals=keep(toolkit.run('normal_estimate',[source,2]));
    const positive=keep(toolkit.run('filter_normal',[normals],{nx:0,ny:0,nz:2,tol:.15}));
    const negative=keep(toolkit.run('filter_normal',[normals,0,0,-2,.15]));
    const samples=normals.normalSamples();
    const expected=new Map();
    for(let i=0;i<samples.coordinates.length/3;++i) {
      const record=samples.normals.slice(i*4,i*4+4);
      if(record.slice(0,3).some(v=>v!==0) && Math.abs(record[2])<.15)
        expected.set([...samples.coordinates.slice(i*3,i*3+3)].join(','),[...record]);
    }
    expect(positive.count()).toBeGreaterThan(0);
    expect(positive.count()).toBeLessThan(normals.count());
    expect(positive.count()).toBe(expected.size);
    expect(positive.getDomain()).toEqual(negative.getDomain());
    const actual=positive.normalSamples();
    for(let i=0;i<actual.coordinates.length/3;++i) {
      const key=[...actual.coordinates.slice(i*3,i*3+3)].join(',');
      expect([...actual.normals.slice(i*4,i*4+4)]).toEqual(expected.get(key));
    }
    expect(keep(toolkit.run('filter_normal',[normals,0,0,1,0])).count()).toBe(0);
    expect(()=>toolkit.run('filter_normal',[source,0,0,1,.15])).toThrow(/normal\/curvature/);
    expect(()=>toolkit.run('filter_normal',[normals,0,0,0,.15])).toThrow(/nonzero/);
  });
  it('exports dense and compact chunk domains with matching scalar offsets for every value type',()=>{
    for (const type of ['bit','uint8','uint32','normal_curvature']) {
      const source=cube({type});
      const grid=type==='normal_curvature' ? keep(toolkit.run('normal_estimate',[source,2])) : source;
      const ArrayType=type==='normal_curvature' ? Float32Array : type==='uint32' ? Uint32Array : Uint8Array;
      const width=type==='normal_curvature' ? 4 : 1;
      const dense=grid.getDomain(),chunks=grid.getDomainChunked(),info=grid.info();
      expect(dense).toBeInstanceOf(ArrayType);
      const [lo,hi]=info.occupiedBounds,shape=hi.map((n,a)=>n-lo[a]+1);
      expect(dense.length).toBe(shape.reduce((a,b)=>a*b,width));
      const cs=info.chunkSize,ns=info.extents.map(n=>n/cs);
      let chunkIndex=0;
      for(let x=0;x<ns[0];++x) for(let y=0;y<ns[1];++y) for(let z=0;z<ns[2];++z) {
        const c=[x,y,z].map((n,a)=>n+info.gridOffset[a]);
        const origin=c.map(n=>n*cs);
        if(!grid.hasChunk(...c)) { expect(grid.indexChunked(...origin)).toBeNull();continue; }
        const data=chunks[chunkIndex];
        expect(data).toBeInstanceOf(ArrayType);
        expect(data.length).toBe(cs**3*width);
        for(let i=0;i<cs;++i) for(let j=0;j<cs;++j) for(let k=0;k<cs;++k) {
          const p=[origin[0]+i,origin[1]+j,origin[2]+k];
          const offset=((i*cs+j)*cs+k)*width;
          expect(grid.index_chunked(...p)).toEqual([chunkIndex,offset]);
          const value=grid.get(...p);
          const expected=width===1 ? [Number(value)] : value ?? Array(width).fill(0);
          expect([...data.subarray(offset,offset+width)]).toEqual(expected);
          const inside=p.every((n,a)=>n>=lo[a] && n<=hi[a]);
          const index=grid.index(...p);
          if(!inside) expect(index).toBeNull();
          else {
            expect(index).toBe(((p[0]-lo[0])*shape[1]+p[1]-lo[1])*shape[2]*width+(p[2]-lo[2])*width);
            expect([...dense.subarray(index,index+width)]).toEqual(expected);
          }
        }
        ++chunkIndex;
      }
      expect(chunks.length).toBe(chunkIndex);
      expect(grid.get_domain()).toEqual(dense);
      expect(grid.get_domain_chunked()).toEqual(chunks);
      const missing=keep(toolkit.run('filter',[grid],width===1?{less:0}:{field:'curvature',less:-1}));
      expect(missing.getDomain()).toBeInstanceOf(ArrayType);
      expect(missing.getDomain().length).toBe(0);
      expect(missing.getDomainChunked()).toEqual([]);
      expect(missing.index(...lo)).toBeNull();
    }
  });
  it('expands primitives, keeps allocated zero chunks, and refreshes compact indices after mutation',()=>{
    const grid=cube(), info=grid.info(),cs=info.chunkSize;
    const full=keep(toolkit.run('constant_like',[grid,1]));
    const data=full.getDomainChunked();
    expect(data.length).toBe(info.extents.reduce((n,v)=>n*(v/cs),1));
    for(const chunk of data) expect(chunk.every(v=>v===1)).toBe(true);
    // Subtracting mixed chunks retains allocated explicit zero chunks.
    const zero=keep(toolkit.run('subtract',[grid,grid]));
    expect(zero.getDomain().length).toBe(0);
    const zeroChunks=zero.getDomainChunked();
    expect(zeroChunks.length).toBeGreaterThan(0);
    for(const chunk of zeroChunks) expect(chunk.every(v=>v===0)).toBe(true);
    const before=grid.getDomainChunked();
    const ns=info.extents.map(n=>n/cs);
    let target;
    for(let x=0;x<ns[0] && !target;++x) for(let y=0;y<ns[1] && !target;++y) for(let z=0;z<ns[2] && !target;++z) {
      const c=[x,y,z].map((n,a)=>n+info.gridOffset[a]);
      if(!grid.hasChunk(...c)) target=c.map(n=>n*cs);
    }
    expect(target).toBeDefined();
    expect(grid.index(...target)).toBeNull();
    expect(grid.indexChunked(...target)).toBeNull();
    const alias=keep(toolkit.run('set',target.map(n=>(n+.5)*info.voxelSize),{input:grid}));
    const after=grid.getDomainChunked();
    expect(after.length).toBe(before.length+1);
    const pair=grid.indexChunked(...target);
    expect(after[pair[0]][pair[1]]).toBe(1);
    expect(alias.indexChunked(...target)).toEqual(pair);
    after[pair[0]].fill(99);
    expect(grid.get(...target)).toBe(true);
    const saved=grid.getDomain();
    expect(saved[grid.index(...target)]).toBe(1);
    grid.dispose();alias.dispose();
    expect(saved.some(v=>v===1)).toBe(true);
    expect(()=>grid.getDomainChunked()).toThrow(/disposed/);
    expect(()=>grid.index(...target)).toThrow(/disposed/);
  });
  it('maps negative global indices and rejects invalid coordinate and native buffer requests',()=>{
    const grid=keep(toolkit.run('voxelize_indexed',[new Float32Array(points.map(v=>v-4)),new Uint32Array(faces)]));
    expect(grid.occupiedBounds()[0].every(n=>n<0)).toBe(true);
    const p=grid.occupiedBounds()[0],dense=grid.getDomain(),chunks=grid.getDomainChunked();
    expect(dense[grid.index(...p)]).toBe(1);
    const pair=grid.indexChunked(...p);
    expect(chunks[pair[0]][pair[1]]).toBe(1);
    expect(grid.indexChunked(-2147483648,0,0)).toBeNull();
    expect(()=>grid.index(.5,0,0)).toThrow(/integer/);
    expect(()=>grid.indexChunked(2**32,0,0)).toThrow(/integer/);
    const module=toolkit.module;
    // Use the raw C functions with a real grid handle supplied by the adapter.
    const original=module._voxec_grid_get_domain;
    module._voxec_grid_get_domain=(id,pointer)=>original(id,pointer,0);
    try { expect(()=>grid.getDomain()).toThrow(/too small/); }
    finally { module._voxec_grid_get_domain=original; }
  });
  it('fills gaps in the dense domain while omitting missing chunks from compact indices',()=>{
    const grid=keep(toolkit.run('set',[.125,.125,.125]));
    keep(toolkit.run('set',[2.125,.125,.125],{input:grid}));
    expect(grid.getDomain()).toEqual(new Uint8Array([1,0,0,0,0,0,0,0,1]));
    expect(grid.index(4,0,0)).toBe(4);
    expect(grid.indexChunked(4,0,0)).toBeNull();
    expect(grid.getDomainChunked()).toHaveLength(2);
    expect(grid.indexChunked(0,0,0)).toEqual([0,0]);
    expect(grid.indexChunked(8,0,0)).toEqual([1,0]);
  });
  it('returns inclusive occupied bounds and null for empty grids',()=>{
    const source=cube();
    expect(source.occupiedBounds()).toEqual([[8,8,8],[12,12,12]]);
    expect(source.info().occupiedBounds).toEqual(source.occupiedBounds());
    const empty=keep(toolkit.run('constant_like',[source,0]));
    expect(empty.occupiedBounds()).toBeNull();
  });
  it('creates plane and halfspace voxel masks without OCCT',()=>{
    const source=cube(),info=source.info();
    const plane=keep(toolkit.run('plane',[source,0,0,1,-2.625]));
    expect(plane.info().valueBits).toBe(1);
    const bounds=plane.occupiedBounds();
    expect(bounds[0][2]).toBe(10);
    expect(bounds[1][2]).toBe(10);
    expect(plane.count()).toBe(info.extents[0]*info.extents[1]);
    const halfspace=keep(toolkit.run('halfspace',[source,0,0,1,-2.625]));
    expect(halfspace.occupiedBounds()[1][2]).toBe(10);
    const cut=keep(toolkit.run('intersect',[source,plane]));
    expect(cut.count()).toBe(16);
    expect(()=>toolkit.run('plane',[source,0,0,0,1])).toThrow(/normal/);
  });
  it('projects onto either occupied bound and filters scalar and normal fields',()=>{
    const source=cube({type:'uint32'});
    expect(source.occupiedBounds()).toEqual([[8,8,8],[12,12,12]]);
    for(const axis of ['X','Y','Z']) for(const direction of [-1,1]) {
      const plane=keep(toolkit.run('project',[source],{axis,direction}));
      const d='XYZ'.indexOf(axis),bounds=plane.occupiedBounds();
      expect(bounds[0][d]).toBe(direction<0?8:12);
      expect(bounds[1][d]).toBe(bounds[0][d]);
      expect(plane.count()).toBe(25);
    }
    const selected=keep(toolkit.run('filter',[source],{equal:1}));
    expect(selected.count()).toBe(source.count());
    const empty=keep(toolkit.run('filter',[source],{less:1}));
    expect(empty.count()).toBe(0);
    expect(empty.occupiedBounds()).toBeNull();
    expect(keep(toolkit.run('project',[empty],{axis:'Z',direction:-1})).occupiedBounds()).toBeNull();
    const normals=keep(toolkit.run('normal_estimate',[source,2]));
    const filtered=keep(toolkit.run('filter',[normals],{field:'curvature',less:1}));
    expect(filtered.info().valueBits).toBe(64);
    const samples=filtered.normalSamples();
    for(let i=3;i<samples.normals.length;i+=4) expect(samples.normals[i]).toBeLessThan(1);
    expect(()=>toolkit.run('project',[source],{axis:'Q',direction:1})).toThrow(/axis/);
    expect(()=>toolkit.run('filter',[source],{field:'curvature',less:1})).toThrow(/field/);
  });
  it('packed offset matches an independent neighbourhood reference across chunk boundaries',async()=>{
    for(const chunkSize of [8,16,24]) {
      const instance=await initVoxelization({chunkSize,voxelSize:.25});
      let source,result;
      try {
        source=instance.run('voxelize_indexed',[new Float32Array(points),new Uint32Array(faces)]);
        const info=source.info(),expected=new Set();
        for(let x=0;x<info.extents[0];x++) for(let y=0;y<info.extents[1];y++) for(let z=0;z<info.extents[2];z++) {
          const p=[x,y,z].map((v,a)=>v+info.gridOffset[a]*chunkSize);
          if(!source.get(...p)) continue;
          for(let dx=-1;dx<=1;dx++) for(let dy=-1;dy<=1;dy++) for(let dz=-1;dz<=1;dz++) {
            const q=[p[0]+dx,p[1]+dy,p[2]+dz];
            if(q.some((v,a)=>v<info.gridOffset[a]*chunkSize || v>=info.gridOffset[a]*chunkSize+info.extents[a])) continue;
            if(!source.get(...q)) expected.add(q.join(','));
          }
        }
        const events=[];
        instance.onProgress=e=>events.push(e);
        result=instance.run('offset',[source]);
        instance.onProgress=undefined;
        expect(result.count()).toBe(expected.size);
        for(const p of expected) expect(result.get(...p.split(',').map(Number))).toBe(true);
        expect(events.some(e=>e.phase==='chunks')).toBe(true);
      } finally {result?.dispose();source?.dispose();}
      expect(instance.liveHandles).toBe(0);
    }
  });
  it('reports bounded, monotonic command progress and survives failed commands',()=>{
    const events=[];
    toolkit.onProgress=event=>events.push(event);
    const check=(name,fn)=>{
      events.length=0;
      const result=fn();
      const samples=events.filter(e=>e.command===name);
      expect(samples.length).toBeGreaterThan(1);
      expect(samples[0].fraction).toBe(0);
      expect(samples.at(-1).fraction).toBe(1);
      for(let i=0;i<samples.length;i++) {
        expect(samples[i].fraction).toBeGreaterThanOrEqual(i ? samples[i-1].fraction : 0);
        expect(samples[i].fraction).toBeLessThanOrEqual(1);
        expect(samples[i].completed).toBeLessThanOrEqual(samples[i].total);
      }
      return result;
    };
    try {
      const source=check('voxelize_indexed',()=>cube());
      expect(events.some(e=>e.phase==='coarse' && e.fraction===.3)).toBe(true);
      check('voxelize_indexed',()=>cube({execution_mode:'single_pass'}));
      const seed=keep(toolkit.run('constant_like',[source,0]));
      toolkit.run('set',source.info().origin.map(v=>v+.03),{input:seed}).dispose();
      check('traverse',()=>keep(toolkit.run('traverse',[source,seed])));
      const offset=check('offset',()=>keep(toolkit.run('offset',[source])));
      check('invert',()=>keep(toolkit.run('invert',[source])));
      check('intersect',()=>keep(toolkit.run('intersect',[source,offset])));
      const normals=check('normal_estimate',()=>keep(toolkit.run('normal_estimate',[source,2])));
      const {coordinates}=check('normal_samples',()=>normals.normalSamples());
      const labels=check('segment',()=>keep(toolkit.run('segment',[normals])));
      check('values_at',()=>labels.valuesAt(coordinates));
      events.length=0;
      expect(()=>toolkit.run('normal_estimate',[source,-1])).toThrow();
      expect(events.some(e=>e.fraction===1)).toBe(false);
      check('count',()=>source.count());
    } finally { toolkit.onProgress=undefined; }
  });
  it('bulk integer values preserve order, zero padding, scalar reads and ownership',()=>{
    const source=cube(),coordinates=new Int32Array([8,10,10,10,10,10,-2147483648,0,0]);
    for(const type of ['bit','uint8','uint32']) {
      const grid=type==='bit'?source:cube({type});
      const values=grid.valuesAt(coordinates);
      expect(values).toBeInstanceOf(Uint32Array);
      for(let i=0;i<values.length;i++) expect(values[i]).toBe(Number(grid.get(...coordinates.subarray(i*3,i*3+3)) || 0));
      expect(grid.valuesAt(new Int32Array()).length).toBe(0);
      if(grid!==source) {grid.dispose();expect(values[0]).toBe(1);}
    }
    expect(()=>source.valuesAt(new Int32Array([0,1]))).toThrow(/XYZ/);
    const normals=keep(toolkit.run('normal_estimate',[source,2]));
    expect(()=>normals.valuesAt(coordinates)).toThrow(/integer/);
    normals.dispose();expect(()=>normals.valuesAt(coordinates)).toThrow(/disposed/);
  });
  it('segments a connected normal grid and bulk-reads labels in sample order',()=>{
    const source=cube(),normals=keep(toolkit.run('normal_estimate',[source,2]));
    const coordinates=normals.normalSamples().coordinates;
    const segments=keep(toolkit.run('segment',[normals],{angular_tolerance:3.14,max_curvature:1,connectedness:26}));
    expect(segments.count()).toBe(normals.count());
    expect(Array.from(segments.valuesAt(coordinates))).toEqual(Array(normals.count()).fill(1));
    const excluded=keep(toolkit.run('segment',[normals],{max_curvature:-1}));
    expect(excluded.count()).toBe(0);
  });
  it('bulk normal samples match scalar reads and are independent of WASM memory',()=>{
    const source=cube();
    const normals=keep(toolkit.run('normal_estimate',[source,2]));
    const samples=normals.normalSamples();
    expect(samples.coordinates.length).toBe(normals.count()*3);
    expect(samples.normals.length).toBe(normals.count()*4);
    for(let i=0;i<samples.coordinates.length/3;i++) {
      expect(Array.from(samples.normals.subarray(i*4,i*4+4))).toEqual(normals.get(...samples.coordinates.subarray(i*3,i*3+3)));
    }
    normals.dispose();
    expect(samples.normals.every(Number.isFinite)).toBe(true);
    expect(()=>source.normalSamples()).toThrow(/normal\/curvature/);
    expect(()=>normals.normalSamples()).toThrow(/disposed/);
    const zeros=keep(toolkit.run('constant_like',[source,0]));
    const empty=keep(toolkit.run('normal_estimate',[zeros,2]));
    expect(empty.normalSamples().coordinates.length).toBe(0);
    expect(empty.normalSamples().normals.length).toBe(0);
  });
  it('contains voxel commands and excludes IFC support',()=>{
    const names=Object.keys(toolkit.commands());
    for(const name of ['voxelize_indexed','hierarchical_traversal_indexed','plane','halfspace','copy','union','count','traverse','normal_estimate','free']) expect(names).toContain(name);
    for(const name of ['parse','create_geometry','export_ifc','filter_properties','voxelize','dump_surfaces','local_move','local_sweep','hierarchical_traversal']) expect(names).not.toContain(name);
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
  it('honours typed-array subviews and supports Float64/UInt16',()=>{
    const backing=new Float64Array(points.length+6); backing.fill(Number.NaN); backing.set(points,3);
    const indices=new Uint16Array(faces.length+4); indices.fill(65535); indices.set(faces,2);
    const grid=keep(toolkit.run('voxelize_indexed',[backing.subarray(3,-3),indices.subarray(2,-2)]));
    expect(grid.count()).toBe(98);
  });
  it('accepts caller-defined ranges for independent volume fills',()=>{
    const ranges=new Uint32Array([0,2,2,2,4,2,6,2,8,2,10,2]);
    for(const execution_mode of ['single_pass','two_pass']) {
      expect(cube({method:'volume',execution_mode}).count()).toBe(125);
      expect(cube({method:'volume',ranges,execution_mode}).count()).toBe(98);
      expect(cube({ranges,execution_mode}).count()).toBe(98);
    }
    const before=toolkit.liveHandles;
    expect(()=>cube({ranges:new Uint32Array([0,11])})).toThrow(/partition|cover/);
    expect(toolkit.liveHandles).toBe(before);
  });
  it('refines indexed exterior traversal in both CPU modes and preserves zero domains',()=>{
    for(const execution_mode of ['single_pass','two_pass']) {
      const vertices=new Float32Array(points), indices=new Uint32Array(faces);
      const coarse=cube({execution_mode});
      const seed=keep(toolkit.run('constant_like',[coarse,0]));
      keep(toolkit.run('set',[0,0,0],{input:seed}));
      const fine=keep(toolkit.run('hierarchical_traversal_indexed', [coarse, vertices, indices, seed], {factor:2,levels:2,execution_mode}));
      expect(fine.info().voxelSize).toBe(.0625);
      expect(fine.info().origin).toEqual(coarse.info().origin);
      expect(fine.info().extents).toEqual(coarse.info().extents.map(n=>n*4));
      expect(fine.hasChunk(0,0,0)).toBe(false); // Unrefined exterior is outside this domain.
      expect(fine.hasChunk(-2147483648,2147483647,0)).toBe(false);
      const barrier=keep(toolkit.run('voxelize_indexed', [vertices, indices], {grid:fine,VOXELSIZE:.0625,execution_mode}));
      const refSeed=keep(toolkit.run('constant_like',[barrier,0]));
      keep(toolkit.run('set',[0,0,0],{input:refSeed}));
      const reference=keep(toolkit.run('traverse',[barrier,refSeed]));
      let checked=0,zeroChunks=0;
      // All possible refined chunks for this known cube are within these bounds.
      const width=fine.info().chunkSize*fine.info().voxelSize;
      const first=Math.floor(1.2/width),last=Math.ceil(4.2/width);
      for(let cx=first;cx<=last;++cx) for(let cy=first;cy<=last;++cy) for(let cz=first;cz<=last;++cz) {
        if(!fine.hasChunk(cx,cy,cz)) continue;
        let reached=0;
        for(let x=0;x<4;++x) for(let y=0;y<4;++y) for(let z=0;z<4;++z) {
          const p=[cx*4+x,cy*4+y,cz*4+z];
          const value=fine.get(...p);
          expect(value).toBe(reference.get(...p));
          reached+=value?1:0; checked++;
        }
        if(!reached) zeroChunks++;
      }
      expect(checked).toBeGreaterThan(0);
      expect(zeroChunks).toBeGreaterThan(0);
      expect(coarse.count()).toBe(98);
      expect(seed.count()).toBe(1);
    }
  });
  it('validates indexed refinement and cleans temporary buffers after failures',()=>{
    const vertices=new Float64Array(points),indices=new Uint16Array(faces);
    const coarse=cube(),seed=keep(toolkit.run('constant_like',[coarse,0]));
    keep(toolkit.run('set',[0,0,0],{input:seed}));
    const before=toolkit.liveHandles;
    for(const options of [{factor:1},{levels:-1},{epsilon:-1}]) {
      expect(()=>toolkit.run('hierarchical_traversal_indexed', [coarse, vertices, indices, seed], options)).toThrow();
      expect(toolkit.liveHandles).toBe(before);
    }
    expect(()=>toolkit.run('hierarchical_traversal_indexed', [coarse, vertices, indices, seed], {backend:'cuda'})).toThrow(/unavailable/);
    expect(toolkit.liveHandles).toBe(before);
    const zero=keep(toolkit.run('hierarchical_traversal_indexed', [coarse, vertices, indices, seed], {levels:0}));
    const ordinary=keep(toolkit.run('traverse',[coarse,seed]));
    expect(zero.count()).toBe(ordinary.count());
    zero.dispose();
    expect(()=>zero.hasChunk(0,0,0)).toThrow(/disposed/);
  });
  it('accepts masked mesh ranges and rejects malformed partitions',()=>{
    // A second product entirely inside the shell must be excluded from fine
    // staging. This exercises actual range compaction, not just an all-hit gate.
    const outer=points.map(value=>2.2+(value-2.2)*4);
    const inner=points.map(value=>4.1+(value-2.2)*.25);
    const vertices=new Float32Array([...outer,...inner]);
    const elementFaces=[...faces,...faces.map(i=>i+8)];
    // Repeat the same geometry so a per-triangle range partition spans three
    // 64-bit words, including rejected interior ranges across bit 63/64.
    const indices=new Uint32Array(Array.from({length:7},()=>elementFaces).flat());
    const coarse=keep(toolkit.run('voxelize_indexed', [vertices, indices]));
    const seed=keep(toolkit.run('constant_like',[coarse,0]));
    keep(toolkit.run('set',[0,0,0],{input:seed}));
    for(const execution_mode of ['single_pass','two_pass']) {
      const original=keep(toolkit.run('hierarchical_traversal_indexed', [coarse, vertices, indices, seed], {levels:2,execution_mode}));
      const ranges=new Uint32Array(Array.from({length:indices.length/3},(_,i)=>[i,1]).flat());
      const filtered=keep(toolkit.run('hierarchical_traversal_indexed', [coarse, vertices, indices, seed], {levels:2,execution_mode,ranges}));
      expect(filtered.info()).toEqual(original.info());
      expect(filtered.hasChunk(16,16,16)).toBe(false);
      ranges.fill(999);
      expect(filtered.count()).toBe(original.count());
    }
    for(const ranges of [new Uint32Array([0]),new Uint32Array([0,6]),new Uint32Array([1,11]),new Float32Array([0,12])]) {
      const before=toolkit.liveHandles;
      expect(()=>toolkit.run('hierarchical_traversal_indexed', [coarse, vertices, indices, seed], {ranges})).toThrow(/range/);
      expect(toolkit.liveHandles).toBe(before);
    }
  });
  it('accepts byte buffers and retains results after input mutation',()=>{
    const vertices=new Float32Array(points), indices=new Uint32Array(faces);
    const grid=keep(toolkit.run('voxelize_indexed', [new DataView(vertices.buffer), indices.buffer]));
    vertices.fill(Number.NaN); indices.fill(9999);
    expect(grid.count()).toBe(98);
  });
  it('fills volume and supports the runtime value formats',()=>{
    for(const execution_mode of ['single_pass','two_pass']) {
    for(const [type,bits] of [['bit',1],['uint8',8],['uint32',32],['normal_curvature',64]]) {
      const grid=cube({type,execution_mode}); expect(grid.info().valueBits).toBe(bits); expect(grid.count()).toBe(98);
    }
    const volume=cube({method:'volume',execution_mode}); expect(volume.count()).toBe(125); expect(volume.get(10,10,10)).toBe(true);
    }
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
    expect(()=>toolkit.run('voxelize_indexed', [vertices, indices])).toThrow(/outside/);
    expect(()=>toolkit.run('voxelize_indexed', [new Uint8Array(5), new Uint32Array(faces)])).toThrow(/XYZ/);
    expect(()=>toolkit.run('voxelize_indexed', [new Float32Array(points), new Int32Array([-1,0,1])])).toThrow(/outside/);
    expect(()=>toolkit.run('voxelize_indexed', [new Float32Array(points), new Uint32Array(faces)], {backend:'cuda'})).toThrow(/unavailable/);
    expect(()=>toolkit.run('voxelize_indexed', [new Float32Array(points), new Uint32Array(faces)], {VOXELSIZE:1e-8})).toThrow(/address space/);
    expect(()=>toolkit.run('does_not_exist')).toThrow(/No operation/);
    expect(()=>toolkit.run('voxelize_indexed',[vertices])).toThrow(/Missing required/);
    expect(()=>toolkit.run('count',[1,2])).toThrow(/Too many/);
    expect(()=>toolkit.run('voxelize_indexed',[vertices,new Uint32Array(faces)],{vertices})).toThrow(/twice/);
    expect(toolkit.liveHandles).toBe(0);
  });
  it('rejects nonfinite coordinates, invalid types and disposed inputs',()=>{
    const vertices=new Float32Array(points); vertices[0]=Infinity;
    expect(()=>toolkit.run('voxelize_indexed', [vertices, new Uint32Array(faces)])).toThrow(/finite/);
    expect(()=>toolkit.run('voxelize_indexed', [new Int16Array(points), new Uint32Array(faces)])).toThrow(/Unsupported typed/);
    const grid=cube(); grid.dispose(); grid.dispose();
    expect(()=>toolkit.run('copy',[grid])).toThrow(/disposed/);
  });
  it('keeps independent module instances and rejects foreign handles',async()=>{
    const other=await initVoxelization({voxelSize:.25,chunkSize:4});
    const grid=cube(); expect(()=>other.run('count',[grid])).toThrow(/different WASM/);
    expect(other.liveHandles).toBe(0);
  });
  it('does not leak command temporaries across repeated calls',()=>{
    for(let i=0;i<50;++i) { const grid=cube(); expect(grid.count()).toBe(98); grid.dispose(); }
    expect(toolkit.liveHandles).toBe(0);
  });
});
