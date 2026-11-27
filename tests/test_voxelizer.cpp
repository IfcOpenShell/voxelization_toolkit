#include "../voxelizer.h"
#include <gtest/gtest.h>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepMesh_IncrementalMesh.hxx>

TEST(Voxelizer, ChunkPrimitivesMatchExplicitScanlines) {
    chunked_voxel_storage compressed(0, 0, 0, 1, 16, 16, 8, 4);
    chunked_voxel_storage explicit_storage(0, 0, 0, 1, 16, 16, 8, 4);
    BRepBuilderAPI_MakePolygon polygon(gp_Pnt(1, 1, 2), gp_Pnt(14, 1, 2),
                                      gp_Pnt(14, 14, 2), gp_Pnt(1, 14, 2), true);
    TopoDS_Face face = BRepBuilderAPI_MakeFace(polygon.Wire()).Face();
    voxelizer<chunked_voxel_storage>(face, &compressed, true, true).Convert();
    voxelizer<chunked_voxel_storage>(face, &explicit_storage, false, true).Convert();
    ASSERT_GT(compressed.count(), 0);
    ASSERT_EQ(compressed.count(), explicit_storage.count());
    for (size_t x = 0; x < 16; ++x)
        for (size_t y = 0; y < 16; ++y)
            for (size_t z = 0; z < 8; ++z)
                EXPECT_EQ(compressed.Get(make_vec(x, y, z)), explicit_storage.Get(make_vec(x, y, z)));
    auto chunk = compressed.get_chunk(make_vec<size_t>(1, 1, 0));
    ASSERT_NE(chunk, nullptr);
    EXPECT_FALSE(chunk->is_explicit());
}
	
TEST(Voxelizer, NonBitPrimitivesPreserveFormat) {
    chunked_voxel_storage storage(0, 0, 0, 1, 16, 16, 8, 4, voxel_uint32_t{});
    BRepBuilderAPI_MakePolygon polygon(gp_Pnt(1, 1, 2), gp_Pnt(14, 1, 2),
                                      gp_Pnt(14, 14, 2), gp_Pnt(1, 14, 2), true);
    TopoDS_Face face = BRepBuilderAPI_MakeFace(polygon.Wire()).Face();
    voxelizer<chunked_voxel_storage>(face, &storage).Convert();
    auto chunk = storage.get_chunk(make_vec<size_t>(1, 1, 0));
    ASSERT_NE(chunk, nullptr);
    EXPECT_EQ(chunk->value_bits(), 32);
    uint32_t value = 0;
    storage.Get(make_vec<size_t>(5, 5, 2), &value);
    EXPECT_NE(value, 0);
}

TEST(Voxelizer, TriangulatedFace) {
    chunked_voxel_storage storage(0, 0, 0, 1, 16, 16, 8, 4);
    BRepBuilderAPI_MakePolygon polygon(gp_Pnt(2, 2, 2), gp_Pnt(10, 2, 2), gp_Pnt(2, 10, 4), true);
    TopoDS_Face face = BRepBuilderAPI_MakeFace(polygon.Wire()).Face();
    BRepMesh_IncrementalMesh mesh(face, 0.1);
    voxelizer<chunked_voxel_storage>(face, &storage, false, false).Convert();
    EXPECT_GT(storage.count(), 0);
    EXPECT_TRUE(storage.Get(make_vec<size_t>(3, 3, 2)));
    EXPECT_FALSE(storage.Get(make_vec<size_t>(14, 14, 7)));
}