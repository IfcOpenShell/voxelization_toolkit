#include "../processor.h"
#include <gtest/gtest.h>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Builder.hxx>
#include <cstdlib>
#include <random>

namespace {
// Independent convex clipping oracle. Clip against the closed box, then reject
// intersections confined to any excluded upper face of the half-open box.
bool half_open_overlap(const double center[3],const double half[3],const double triangle[3][3]) {
    std::vector<std::array<double,3>> polygon;
    for(int i=0;i<3;++i) polygon.push_back({triangle[i][0]-center[0],triangle[i][1]-center[1],triangle[i][2]-center[2]});
    for(int axis=0;axis<3;++axis) for(int side:{-1,1}) {
        if(polygon.empty()) return false;
        std::vector<std::array<double,3>> clipped;
        auto previous=polygon.back();
        double previous_distance=side*previous[axis]-half[axis];
        for(const auto& current:polygon) {
            const double distance=side*current[axis]-half[axis];
            if((previous_distance<=0)!=(distance<=0)) {
                const double t=previous_distance/(previous_distance-distance);
                std::array<double,3> point;
                for(int a=0;a<3;++a) point[a]=previous[a]+t*(current[a]-previous[a]);
                point[axis]=side*half[axis];
                clipped.push_back(point);
            }
            if(distance<=0) clipped.push_back(current);
            previous=current;previous_distance=distance;
        }
        polygon=std::move(clipped);
    }
    if(polygon.empty()) return false;
    for(int axis=0;axis<3;++axis) {
        double minimum=half[axis];
        for(const auto& point:polygon) minimum=std::min(minimum,point[axis]);
        if(minimum>=half[axis]) return false;
    }
    return true;
}
voxelizer_options test_options() {
    const auto backend = std::getenv("VOXEL_TEST_BACKEND");
    return select_voxelizer("two_pass", backend ? backend : "cpu");
}

class TriangleVoxelizer : public ::testing::Test {
protected:
    std::unique_ptr<triangle_voxelizer> engine;
    void SetUp() override {
        engine = std::make_unique<triangle_voxelizer>(test_options());
    }

    // Independent half-open clipping predicate, exhaustively over the domain.
    // No binning or candidate clipping is shared with the implementation.
    void compare(const std::vector<std::array<std::array<double, 3>, 3>>& triangles, chunked_voxel_storage& actual, double epsilon = 0.) {
        std::unique_ptr<chunked_voxel_storage> expected(actual.empty_copy());
        double half[3] = {actual.voxel_size()/2+epsilon, actual.voxel_size()/2+epsilon, actual.voxel_size()/2+epsilon};
        const auto ext = actual.extents();
        for (size_t z = 0; z < ext.get(2); ++z)
            for (size_t y = 0; y < ext.get(1); ++y)
                for (size_t x = 0; x < ext.get(0); ++x) {
                    double center[3];
                    actual.GetCenter(x,y,z,center[0],center[1],center[2]);
                    for (auto triangle : triangles) {
                        double v[3][3];
                        for (size_t corner = 0; corner < 3; ++corner)
                            std::copy(triangle[corner].begin(), triangle[corner].end(), v[corner]);
                        if (half_open_overlap(center, half, v)) { expected->Set(make_vec(x,y,z)); break; }
                    }
                }
        engine->Convert(triangles, actual, epsilon);
        EXPECT_EQ(actual.count(), expected->count());
        EXPECT_TRUE((actual.bounds()[0] == expected->bounds()[0]).all());
        EXPECT_TRUE((actual.bounds()[1] == expected->bounds()[1]).all());
        for (size_t z = 0; z < ext.get(2); ++z)
            for (size_t y = 0; y < ext.get(1); ++y)
                for (size_t x = 0; x < ext.get(0); ++x)
                    ASSERT_EQ(actual.Get(make_vec(x,y,z)), expected->Get(make_vec(x,y,z))) << x << "," << y << "," << z;
    }
};

TEST(VoxelizerSelection, ValidatesNamesAndUnavailableBackend) {
    EXPECT_EQ(select_voxelizer("single_pass").execution_mode, voxelizer_execution_mode::single_pass);
    EXPECT_EQ(select_voxelizer().backend, voxelizer_backend::cpu);
    EXPECT_EQ(select_voxelizer().execution_mode, voxelizer_execution_mode::single_pass);
    EXPECT_THROW(select_voxelizer("typo"), std::runtime_error);
    EXPECT_THROW(select_voxelizer("two_pass", "auto"), std::runtime_error);
    EXPECT_THROW(select_voxelizer("two_pass", "cuda", -1), std::invalid_argument);
    EXPECT_THROW(select_voxelizer("single_pass", "cuda"), std::invalid_argument);
    EXPECT_TRUE(triangle_voxelizer_available());

}

TEST_F(TriangleVoxelizer, ClippingBoundariesAndNonByteAlignedChunks) {
    std::vector<std::array<std::array<double, 3>, 3>> triangles{
        {{{0, 0, 0}, {12, 0, 0}, {0, 12, 0}}},           // domain boundary
        {{{6, 1, 1}, {6, 11, 1}, {6, 1, 11}}},           // chunk boundary, positive-side owner
        {{{-4, 4, 5}, {9, 4, 5}, {4, 15, 6}}},           // partly outside
        {{{-9, -9, -9}, {-4, -9, -9}, {-9, -4, -9}}},   // entirely outside
        {{{12, 1, 1}, {12, 9, 1}, {12, 1, 9}}},          // upper domain boundary
        {{{3, 3, 3}, {3, 3, 3}, {3, 3, 3}}},             // point
        {{{1, 2, 3}, {5, 6, 7}, {9, 10, 11}}}            // line
    };
    for (size_t cs : {size_t(1),size_t(3),size_t(4),size_t(8),size_t(9)}) {
        chunked_voxel_storage storage(0,0,0,1,12,12,12,cs);
        compare(triangles, storage);
        const auto count = storage.count();
        engine->Convert(triangles, storage);
        EXPECT_EQ(storage.count(), count); // additive and idempotent
    }
}

TEST_F(TriangleVoxelizer, RandomTrianglesAndEpsilonMatchReference) {
    std::mt19937 random(12345);
    std::uniform_real_distribution<double> position(-2.,14.);
    std::vector<std::array<std::array<double, 3>, 3>> triangles(30);
    for (auto& triangle : triangles) for (auto& vertex : triangle) for (auto& coordinate : vertex) coordinate = position(random);
    for (double epsilon : {0., 1e-9, 0.2, 1.1}) {
        chunked_voxel_storage storage(0,0,0,1,12,12,12,4);
        compare(triangles, storage, epsilon);
    }
}

TEST_F(TriangleVoxelizer, AllFormatsAndTranslatedDomain) {
    for (auto format : {voxel_desc_t(bit_t{}),voxel_desc_t(voxel_uint8_t{}),
                        voxel_desc_t(voxel_uint32_t{}),voxel_desc_t(normal_and_curvature_t{})}) {
        chunked_voxel_storage storage(1000000,-1000000,0,0.25,12,12,12,4,format);
        compare({{{{1000000.25, -999999.75, 0.5}, {1000002.25, -999999.75, 0.5}, {1000000.25, -999997.75, 2.}}}}, storage);
        for (const auto& c : storage.empty_chunks()) EXPECT_EQ(storage.get_chunk(c), nullptr);
        EXPECT_EQ(storage.value_bits(), format.bits);
    }
}

TEST_F(TriangleVoxelizer, CoarsePassRejectsEmptyChunksAndPreservesExistingValues) {
    chunked_voxel_storage storage(0,0,0,1,32,32,32,4,voxel_uint32_t{});
    storage.create_constant(make_vec<size_t>(0,0,0),42);
    const auto extents = storage.extents();
    const std::array<std::array<double, 3>, 3> triangle{{{1,1,1}, {29,29,1}, {29,29,2}}};
    engine->Convert(std::span(&triangle, 1),storage);
    EXPECT_EQ(storage.get_chunk(make_vec<size_t>(0,7,0)),nullptr); // inside AABB, away from triangle
    EXPECT_EQ(storage.get_chunk(make_vec<size_t>(7,0,0)),nullptr);
    EXPECT_EQ(storage.get_chunk(make_vec<size_t>(7,7,7)),nullptr);
    auto c = storage.get_chunk(make_vec<size_t>(0,0,0));
    ASSERT_NE(c,nullptr);
    EXPECT_TRUE(c->is_explicit());
    uint32_t value = 0;
    storage.Get(make_vec<size_t>(1,1,1),&value);
    EXPECT_EQ(value,42);
    EXPECT_TRUE((storage.extents() == extents).all());
}

TEST_F(TriangleVoxelizer, RuntimeShapeDispatchMatchesExistingTriangulatedVoxelizer) {
    auto face = BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakePolygon(
        gp_Pnt(2.2,2.3,2.1),gp_Pnt(10.2,2.3,2.1),gp_Pnt(2.2,10.3,5.1),true).Wire()).Face();
    BRepMesh_IncrementalMesh mesh(face,0.1);
    gp_Trsf transform;
    transform.SetTranslation(gp_Vec(1.,0.,1.));
    face.Move(TopLoc_Location(transform));
    chunked_voxel_storage existing(0,0,0,1,16,16,16,4), portable(0,0,0,1,16,16,16,4);
    voxelizer<>(face,&existing,false,false).Convert();
    voxelizer<>(face,&portable,false,false,test_options()).Convert();
    EXPECT_GT(portable.count(),0);
    EXPECT_EQ(portable.count(),existing.count());
    for (auto p : existing) EXPECT_TRUE(portable.Get(p));
}

TEST_F(TriangleVoxelizer, SurfaceCollectionAndProductVolumes) {
    geometry_collection_t shapes;
    for (int i = 0; i < 2; ++i) {
        auto box = BRepPrimAPI_MakeBox(gp_Pnt(2.2+i*8,2.2,2.2),4.,4.,4.).Shape();
        BRepMesh_IncrementalMesh mesh(box,0.1);
        BRep_Builder builder;
        TopoDS_Compound compound;
        builder.MakeCompound(compound); builder.Add(compound,box);
        shapes.push_back({{nullptr,i+10},compound});
    }
    chunked_voxel_storage surfaces(0,0,0,1,24,12,12,4);
    processor surface_processor(&surfaces,[](int){});
    surface_processor.voxelization_options() = test_options();
    surface_processor.process(shapes.begin(),shapes.end(),SURFACE(),output(MERGED()));
    EXPECT_TRUE(surfaces.Get(make_vec<size_t>(2,3,3)));
    EXPECT_TRUE(surfaces.Get(make_vec<size_t>(10,3,3)));
    EXPECT_FALSE(surfaces.Get(make_vec<size_t>(4,4,4)));

    chunked_voxel_storage volumes(0,0,0,1,24,12,12,4,voxel_uint32_t{});
    processor volume_processor(&volumes,[](int){});
    volume_processor.voxelization_options() = test_options();
    volume_processor.process(shapes.begin(),shapes.end(),VOLUME_PRODUCT_ID(),output(MERGED()));
    uint32_t value = 0;
    volumes.Get(make_vec<size_t>(4,4,4),&value); EXPECT_EQ(value,10);
    volumes.Get(make_vec<size_t>(12,4,4),&value); EXPECT_EQ(value,11);
    EXPECT_FALSE(volumes.Get(make_vec<size_t>(8,4,4)));
}

TEST_F(TriangleVoxelizer, EmptyAndInvalidInputs) {
    auto invalid_options = test_options(); invalid_options.device = -1;
    EXPECT_THROW(triangle_voxelizer invalid(invalid_options),std::invalid_argument);
    chunked_voxel_storage storage(0,0,0,1,8,8,8,4);
    engine->Convert({},storage);
    const std::array<std::array<double, 3>, 3> outside{{{20,20,20}, {21,20,20}, {20,21,20}}};
    engine->Convert(std::span(&outside, 1),storage);
    EXPECT_EQ(storage.count(),0);
    EXPECT_EQ(storage.empty_chunks().size(),8);
    EXPECT_THROW(engine->Convert({},storage,-1),std::invalid_argument);
    std::array<std::array<double, 3>, 3> invalid{}; invalid[0][0] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(engine->Convert(std::span(&invalid, 1),storage),std::invalid_argument);
    std::vector<std::array<std::array<double, 3>, 3>> triangles;
    auto face = BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakePolygon(
        gp_Pnt(1,1,1),gp_Pnt(2,1,1),gp_Pnt(1,2,1),true).Wire()).Face();
    EXPECT_THROW(append_voxel_triangles(face,triangles),std::runtime_error);
}

TEST_F(TriangleVoxelizer, RestrictedDomainAndInvalidGrid) {
    const std::vector<std::array<std::array<double, 3>, 3>> triangles{{{{1.2, 1.3, 1.4}, {14.2, 1.3, 1.4}, {1.2, 14.3, 10.4}}}};
    chunked_voxel_storage full(0,0,0,1,16,16,16,4), restricted(0,0,0,1,16,16,16,4);
    chunked_voxel_storage domain(0,0,0,1,16,16,16,4);
    const auto selected = make_vec<size_t>(1,1,0);
    domain.ensure_continuous_chunk(selected); // Allocation, not occupied values, defines the domain.
    engine->Convert(triangles,full);
    engine->Convert(triangles,restricted,0.,&domain);
    EXPECT_GT(restricted.count(),0);
    for (size_t z = 0; z < 16; ++z) for (size_t y = 0; y < 16; ++y) for (size_t x = 0; x < 16; ++x) {
        const auto p = make_vec(x,y,z);
        EXPECT_EQ(restricted.Get(p), (p/size_t(4) == selected).all() && full.Get(p));
    }
    chunked_voxel_storage wrong_grid(0,0,0,.5,16,16,16,4);
    EXPECT_THROW(engine->Convert(triangles,restricted,0.,&wrong_grid),std::invalid_argument);
}
}
