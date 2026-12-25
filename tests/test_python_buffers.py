"""Integration checks against the compiled wrapper, using Python's buffer protocol."""
import array
import struct
import unittest
from unittest.mock import patch
import tempfile
import sys
from pathlib import Path
import voxec

VERTICES = [2.2,2.2,2.2, 3.2,2.2,2.2, 3.2,3.2,2.2, 2.2,3.2,2.2,
            2.2,2.2,3.2, 3.2,2.2,3.2, 3.2,3.2,3.2, 2.2,3.2,3.2]
INDICES = [0,2,1,0,3,2,4,5,6,4,6,7,0,1,5,0,5,4,1,2,6,1,6,5,2,3,7,2,7,6,3,0,4,3,4,7]

class BufferVoxelization(unittest.TestCase):
    def test_eigenvalues_and_float_arithmetic(self):
        grid=voxec.chunked_voxel_storage(0.,0.,0.,.1,8,8,8,4)
        grid.set(2,2,2,True)
        grid.set(4,2,2,True)
        eigen=voxec.run('eigen_value',grid,3,neighbourhood='window')
        self.assertEqual(eigen.value_type().name(),'eigenvalues')
        self.assertEqual(eigen.value_bits(),96)
        self.assertAlmostEqual(eigen.get(2,2,2)[2],.01,places=7)
        scalar=voxec.run('extract_scalar',eigen,field='eigenvalue_2')
        self.assertEqual(scalar.value_type().name(),'float32')
        self.assertEqual(scalar.value_bits(),32)
        self.assertAlmostEqual(scalar.get(2,2,2),.01,places=7)
        zero=voxec.run('elemwise_subtract',scalar,scalar)
        self.assertEqual(voxec.run('count',zero),2)
        self.assertEqual(zero.get(2,2,2),0)
        self.assertEqual(voxec.run('count',voxec.run('filter',zero,equal=0)),2)
        self.assertEqual(voxec.run('count',voxec.run('elemwise_divide',scalar,zero)),0)
        self.assertEqual(voxec.run('count',voxec.run('elemwise_divide',zero,scalar)),2)
        records=list(struct.iter_unpack('fff',eigen.get_domain_buffer()))
        self.assertEqual(len(records),3)
        self.assertAlmostEqual(records[0][2],.01,places=7)
        zeros=list(struct.iter_unpack('f',zero.get_domain_buffer()))
        self.assertEqual(len(zeros),3)
        self.assertEqual([struct.pack('f',v[0]).hex() for v in zeros],['00000080','00000000','00000080'])

    @patch.object(voxec,'default_VOXELSIZE',.25)
    def test_explicit_length_aliases(self):
        source=self.mesh(array.array('f',VERTICES),array.array('I',INDICES))
        legacy=voxec.run('shift',source,1,0,0)
        integer=voxec.run('shift',source,dxi=1,dyi=0,dzi=0)
        real=voxec.run('shift',source,dxf=1,dyf=0,dzf=0)
        self.assertEqual(integer.occupied_bounds(),legacy.occupied_bounds())
        self.assertEqual(real.occupied_bounds()[0][0],source.occupied_bounds()[0][0]+4)
        self.assertEqual(integer.occupied_bounds()[0][0],source.occupied_bounds()[0][0]+1)
        for kwargs in ({'dx':1,'dxi':1,'dyi':0,'dzi':0},{'dxi':1,'dxf':1,'dyi':0,'dzi':0}):
            with self.assertRaisesRegex(RuntimeError,'multiple times'):
                voxec.run('shift',source,**kwargs)
        with self.assertRaises(RuntimeError):
            voxec.run('shift',source,dxi=1.5,dyi=0,dzi=0)
        with self.assertRaisesRegex(RuntimeError,'32-bit'):
            voxec.run('shift',source,dxi=2**40,dyi=0,dzi=0)
    def test_exterior_corner_seeds_and_bounds_switch(self):
        grid=voxec.chunked_voxel_storage(0.,0.,0.,1.,8,8,8,4)
        self.assertEqual(voxec.run('count',voxec.run('exterior',grid)),0)
        self.assertEqual(voxec.run('count',voxec.run('exterior',grid,test_bounds=False)),512)
        for x in range(8):
            for y in range(8):
                grid.set(x,y,4,True)
        with self.assertRaisesRegex(RuntimeError,'padding'):
            voxec.run('exterior',grid)
        low=voxec.run('exterior',grid,test_bounds=False,seed='minx_miny_minz')
        high=voxec.run('exterior',grid,test_bounds=False,seed='minx_miny_maxz')
        self.assertEqual(voxec.run('count',low),256)
        self.assertEqual(voxec.run('count',high),192)
        covered=voxec.run('union',voxec.run('union',grid,low),high)
        self.assertEqual(voxec.run('count',covered),512)

    def test_occupied_bounds(self):
        grid=voxec.chunked_voxel_storage(-4.,-8.,-12.,1.,8,8,8,4)
        self.assertIsNone(grid.occupied_bounds())
        grid.set(-3,-6,-9,True)
        grid.set(1,-2,-5,True)
        self.assertEqual(grid.occupied_bounds(),((-3,-6,-9),(1,-2,-5)))

    def test_project_and_filter(self):
        grid=voxec.chunked_voxel_storage(-4.,-8.,-12.,1.,8,8,8,4)
        grid.set(-3,-6,-9,True)
        grid.set(1,-2,-5,True)
        for dim,axis in enumerate('XYZ'):
            for direction in (-1,1):
                result=voxec.run('project',grid,axis=axis,direction=direction)
                bounds=result.occupied_bounds()
                plane=grid.occupied_bounds()[direction>0][dim]
                self.assertEqual(bounds[0][dim],plane)
                self.assertEqual(bounds[1][dim],plane)
                self.assertEqual(voxec.run('count',result),2)
        self.assertEqual(voxec.run('count',voxec.run('filter',grid,equal=1)),2)
        self.assertIsNone(voxec.run('filter',grid,more=1).occupied_bounds())

    def test_storage_dir_switching_and_cleanup(self):
        previous = voxec.get_storage_dir()
        with tempfile.TemporaryDirectory() as directory:
            try:
                voxec.set_storage_dir(directory)
                self.assertEqual(Path(voxec.get_storage_dir()),Path(directory).resolve())
                result = self.mesh(array.array("f",VERTICES),array.array("I",INDICES))
                if sys.platform == "win32":
                    self.assertTrue(list(Path(directory).iterdir()))
                with self.assertRaises(RuntimeError):
                    voxec.set_storage_dir(str(Path(directory)/"missing"))
                voxec.set_storage_dir("")
                self.assertEqual(voxec.run("count",result),98)
                del result
                self.assertEqual(list(Path(directory).iterdir()),[])
            finally:
                voxec.set_storage_dir(previous)

    def mesh(self, vertices, indices, **options):
        return voxec.run("voxelize_indexed",vertices,indices,VOXELSIZE=.25,CHUNKSIZE=4,**options)

    def test_filter_normal(self):
        source=self.mesh(array.array('f',VERTICES),array.array('I',INDICES))
        normals=voxec.run('normal_estimate',source,2)
        descriptor=normals.value_type()
        self.assertEqual(descriptor.name(),'normal_curvature')
        self.assertEqual(descriptor.get_size_in_bits(),64)
        self.assertTrue(normals.has_value_type(descriptor))
        self.assertFalse(source.has_value_type(descriptor))
        self.assertEqual(source.value_type().name(),'bit')
        detached=normals.value_type()
        detached.bits=32
        self.assertFalse(normals.has_value_type(detached))
        self.assertEqual(normals.value_type().get_size_in_bits(),64)
        positive=voxec.run('filter_normal',normals,nx=0,ny=0,nz=2,tol=.15)
        negative=voxec.run('filter_normal',normals,nx=0.,ny=0.,nz=-2.,tol=.15)
        self.assertGreater(voxec.run('count',positive),0)
        self.assertLess(voxec.run('count',positive),voxec.run('count',normals))
        self.assertEqual(positive.occupied_bounds(),negative.occupied_bounds())
        self.assertEqual(positive.get_domain_buffer(),negative.get_domain_buffer())
        values=struct.iter_unpack('ffff',positive.get_domain_buffer())
        for nx,ny,nz,curvature in values:
            if nx or ny or nz:
                self.assertLess(abs(nz),.15)
        self.assertEqual(voxec.run('count',voxec.run('filter_normal',normals,0,0,1,0)),0)
        with self.assertRaisesRegex(RuntimeError,'normal/curvature'):
            voxec.run('filter_normal',source,0.,0.,1.,.15)

    def test_caller_supplied_fill_ranges(self):
        vertices=array.array('f',VERTICES);indices=array.array('I',INDICES)
        ranges=array.array('I',[x for first in range(0,12,2) for x in (first,2)])
        for mode in ('single_pass','two_pass'):
            self.assertEqual(voxec.run('count',self.mesh(vertices,indices,method='volume',execution_mode=mode)),125)
            result=self.mesh(vertices,indices,ranges=ranges,method='volume',execution_mode=mode)
            self.assertEqual(voxec.run('count',result),98)
            self.assertEqual(voxec.run('count',self.mesh(vertices,indices,ranges=ranges)),98)
        with self.assertRaisesRegex(RuntimeError,'partition|cover'):
            self.mesh(vertices,indices,ranges=array.array('I',[0,11]))
        with self.assertRaisesRegex(RuntimeError,'uint32'):
            self.mesh(vertices,indices,ranges=array.array('H',[0,12]))

    def test_domain_exports(self):
        import numpy as np
        empty=voxec.chunked_voxel_storage(-4.,-8.,-12.,1.,8,8,8,4)
        self.assertEqual(empty.get_domain_buffer(), b'')
        self.assertEqual(empty.get_domain(), ())
        self.assertEqual(empty.get_chunk_domain_buffer(), bytes(8))
        self.assertEqual(empty.get_domain_buffer(0,0,0,1,1,1), b'\0')
        self.assertTrue(empty.set(-4,-8,-12,True))
        self.assertTrue(empty.get(-4,-8,-12))
        self.assertTrue(empty.get(-3.5,-7.5,-11.5))
        self.assertEqual(empty.get_domain(), (((True,),),))
        self.assertEqual(empty.get_domain_buffer(), b'\1')
        self.assertEqual(empty.get_domain_buffer(0,0,0,1,1,1), b'\1')
        with self.assertRaises(RuntimeError):
            empty.get_domain_buffer(-1,0,0,1,1,1)
        with self.assertRaises(RuntimeError):
            empty.get_domain_buffer(0,0,0,9,1,1)
        for kind, dtype in [('bit',np.uint8),('uint8',np.uint8),('uint32',np.uint32)]:
            grid=self.mesh(array.array('f',VERTICES),array.array('I',INDICES),type=kind)
            domain=np.asarray(grid.get_domain())
            values=np.frombuffer(grid.get_domain_buffer(),dtype=dtype).reshape(domain.shape)
            np.testing.assert_array_equal(domain,values)
            self.assertEqual(np.count_nonzero(values),98)
            # Owned export survives mutation and destruction of its grid.
            retained=grid.get_domain_buffer()
            del grid
            self.assertEqual(np.count_nonzero(np.frombuffer(retained,dtype=dtype)),98)

    def test_bytes_bytearray_and_offset_memoryview(self):
        v=struct.pack("<24f",*VERTICES); i=struct.pack("<36I",*INDICES)
        for source in (v,bytearray(v),memoryview(b"!"+v)[1:]):
            self.assertEqual(voxec.run("count",self.mesh(source,i)),98)

    def test_standard_typed_buffers_and_volume(self):
        v=array.array("d",VERTICES); i=array.array("H",INDICES)
        for mode in ("single_pass","two_pass"):
            self.assertEqual(voxec.run("count",self.mesh(v,i,execution_mode=mode)),98)
            self.assertEqual(voxec.run("count",self.mesh(v,i,method="volume",execution_mode=mode)),125)
            self.assertEqual(voxec.run("count",self.mesh(v,i,type="uint32",execution_mode=mode)),98)

    def test_indexed_explicit_grid_bounds_preserve_empty_chunks(self):
        template = voxec.chunked_voxel_storage(0.,0.,0.,.25,32,40,48,4)
        for mode in ('single_pass','two_pass'):
            result = self.mesh(array.array('f',VERTICES),array.array('I',INDICES),grid=template,execution_mode=mode)
            self.assertEqual(voxec.run('count',result),98)
            self.assertEqual(result.chunk_summary()['origin'],(0.,0.,0.))
            self.assertEqual(result.chunk_summary()['num_chunks'],(8,10,12))
            self.assertEqual(result.chunk_summary()['zero_chunks'],0)
            self.assertEqual(template.chunk_summary()['allocated_chunks'],0)
        with self.assertRaisesRegex(RuntimeError,'template'):
            voxec.run('voxelize_indexed',array.array('f',VERTICES),array.array('I',INDICES),
                      grid=template,VOXELSIZE=.125,CHUNKSIZE=4)

    def test_indexed_hierarchical_traversal_in_memory(self):
        # No OCCT/IFC dependency: use the exact indexed surface for both paths.
        import numpy as np
        vertices, indices = array.array('f',VERTICES), array.array('I',INDICES)
        coarse = self.mesh(vertices,indices)
        seed = voxec.run('constant_like',coarse,0)
        alias = voxec.run('set',0.,0.,0.,input=seed)
        alias.thisown = False  # set returns the input pointer; retain one owner.
        with tempfile.TemporaryDirectory() as directory:
            for mode in ('single_pass','two_pass'):
                fine = voxec.run('hierarchical_traversal_indexed',coarse,vertices,indices,seed,
                                 levels=2,execution_mode=mode)
                summary = fine.chunk_summary()
                size, cs = summary['voxel_size'], summary['chunk_size']
                origin = np.array(summary['origin'])
                domain = np.frombuffer(fine.get_chunk_domain_buffer(), dtype=np.uint8).reshape(summary['num_chunks'])
                self.assertEqual(list(Path(directory).iterdir()), [])
                self.assertAlmostEqual(size,.0625)
                self.assertEqual(summary['occupied_voxels'],voxec.run('count',fine))
                self.assertGreater(summary['zero_chunks'],0)
                self.assertEqual(summary['allocated_chunks'],np.count_nonzero(domain))
                self.assertEqual(summary['zero_chunks'],np.count_nonzero(domain == 2))
                reference_barrier = voxec.run('voxelize_indexed',vertices,indices,
                    VOXELSIZE=.0625,CHUNKSIZE=4,execution_mode=mode)
                reference_seed = voxec.run('constant_like',reference_barrier,0)
                alias = voxec.run('set',1.,1.,1.,input=reference_seed)
                alias.thisown = False
                reference = voxec.run('traverse',reference_barrier,reference_seed)
                for c in np.argwhere(domain != 0):
                    lo = c*cs
                    block = np.frombuffer(fine.get_domain_buffer(*map(int,lo),*map(int,lo+cs)),dtype=np.uint8).reshape((cs,)*3)
                    if not block.any():
                        self.assertEqual(domain[tuple(c)],2)
                    for local in np.ndindex((cs,)*3):
                        world = origin+(c*cs+local+.5)*size
                        ijk = np.floor(world/size).astype(int)
                        self.assertEqual(bool(block[local]),bool(reference.get(*map(int,ijk))))
        with self.assertRaisesRegex(RuntimeError,'factor'):
            voxec.run('hierarchical_traversal_indexed',coarse,vertices,indices,seed,factor=1)
        with self.assertRaisesRegex(RuntimeError,'Padding'):
            voxec.run('voxelize_indexed',vertices,indices,padding=-1)

    def test_cached_triangle_range_buffers_and_validation(self):
        vertices,indices=array.array('f',VERTICES),array.array('I',INDICES)
        coarse=self.mesh(vertices,indices)
        seed=voxec.run('constant_like',coarse,0)
        alias=voxec.run('set',0.,0.,0.,input=seed);alias.thisown=False
        for mode in ('single_pass','two_pass'):
            baseline=voxec.run('hierarchical_traversal_indexed',coarse,vertices,indices,seed,
                               levels=2,execution_mode=mode)
            ranges=array.array('I',[0,6,6,6])
            filtered=voxec.run('hierarchical_traversal_indexed',coarse,vertices,indices,seed,
                               levels=2,execution_mode=mode,ranges=ranges)
            ranges[0]=999
            self.assertEqual(filtered.chunk_summary(),baseline.chunk_summary())
        for ranges in (array.array('I',[0]),array.array('I',[0,0]),array.array('I',[0,6]),
                       array.array('I',[1,11]),array.array('f',[0,12])):
            with self.assertRaisesRegex(RuntimeError,'range'):
                voxec.run('hierarchical_traversal_indexed',coarse,vertices,indices,seed,ranges=ranges)

    def test_numpy_protocol_and_input_lifetime(self):
        import numpy as np  # Test-only dependency; the extension uses no NumPy API.
        vertices=np.array(VERTICES,dtype=np.float32).reshape(-1,3)
        indices=np.array(INDICES,dtype=np.int32).reshape(-1,3)
        result=self.mesh(vertices,indices)
        vertices.fill(np.nan); del vertices,indices
        self.assertEqual(voxec.run("count",result),98)

    def test_rejects_noncontiguous_and_unsupported_numpy_buffers(self):
        import numpy as np
        with self.assertRaisesRegex(RuntimeError,"contiguous"):
            self.mesh(np.array(VERTICES,dtype=np.float32)[::2],array.array("I",INDICES))
        with self.assertRaisesRegex(RuntimeError,"Unsupported buffer"):
            self.mesh(array.array("f",VERTICES),np.array(INDICES,dtype=np.int64))
        with self.assertRaisesRegex(RuntimeError,"little-endian"):
            self.mesh(np.array(VERTICES,dtype=">f4"),array.array("I",INDICES))

    def test_rejects_bad_lengths_indices_formats_and_arguments(self):
        v=array.array("f",VERTICES); i=array.array("I",INDICES)
        with self.assertRaisesRegex(RuntimeError,"XYZ"):
            self.mesh(b"bad",i)
        i[0]=100
        with self.assertRaisesRegex(RuntimeError,"outside"):
            self.mesh(v,i)
        with self.assertRaisesRegex(RuntimeError,"disagrees"):
            self.mesh(v,array.array("I",INDICES),vertex_type="float64")
        with self.assertRaisesRegex(RuntimeError,"Missing required"):
            voxec.run("voxelize_indexed",v)
        with self.assertRaisesRegex(RuntimeError,"Too many"):
            voxec.run("count",None,None)

if __name__ == "__main__":
    unittest.main()
