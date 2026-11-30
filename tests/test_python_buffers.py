"""Integration checks against the compiled wrapper, using Python's buffer protocol."""
import array
import struct
import unittest
import tempfile
import sys
from pathlib import Path
import voxec

VERTICES = [2.2,2.2,2.2, 3.2,2.2,2.2, 3.2,3.2,2.2, 2.2,3.2,2.2,
            2.2,2.2,3.2, 3.2,2.2,3.2, 3.2,3.2,3.2, 2.2,3.2,3.2]
INDICES = [0,2,1,0,3,2,4,5,6,4,6,7,0,1,5,0,5,4,1,2,6,1,6,5,2,3,7,2,7,6,3,0,4,3,4,7]

class BufferVoxelization(unittest.TestCase):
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
