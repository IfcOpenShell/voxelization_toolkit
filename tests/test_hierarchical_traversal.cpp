#include "../hierarchical_traversal.h"
#include "../voxelizer.h"
#include <gtest/gtest.h>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <deque>
#include <cstdlib>

namespace {
using position = vec_n<3,size_t>;

std::vector<std::array<std::array<double, 3>, 3>> box(double x, double y, double z, double size) {
    auto shape = BRepPrimAPI_MakeBox(gp_Pnt(x,y,z),size,size,size).Shape();
    BRepMesh_IncrementalMesh mesh(shape,0.1);
    std::vector<std::array<std::array<double, 3>, 3>> triangles;
    append_voxel_triangles(shape,triangles);
    return triangles;
}

// Exhaustive reference, independent of chunk selection and boundary seeding.
void raster_reference(const std::vector<std::array<std::array<double, 3>, 3>>& triangles, chunked_voxel_storage& storage) {
    const auto e = storage.extents();
    double half[3] = {storage.voxel_size()/2+1e-9,storage.voxel_size()/2+1e-9,storage.voxel_size()/2+1e-9};
    for (const auto& t : triangles) {
        double vertices[3][3];
        for (int i = 0; i < 3; ++i) for (int a = 0; a < 3; ++a) vertices[i][a] = t[i][a];
        for (size_t z = 0; z < e.get(2); ++z)
            for (size_t y = 0; y < e.get(1); ++y)
                for (size_t x = 0; x < e.get(0); ++x) {
                    double center[3];
                    storage.GetCenter(x,y,z,center[0],center[1],center[2]);
                    if (triBoxOverlap(center,half,vertices)) storage.Set(make_vec(x,y,z));
                }
    }
}

std::unique_ptr<chunked_voxel_storage> flood_reference(chunked_voxel_storage& barrier) {
    std::unique_ptr<chunked_voxel_storage> result(barrier.empty_copy());
    std::deque<position> queue{make_vec<size_t>(0,0,0)};
    result->Set(queue.front());
    while (!queue.empty()) {
        auto p = queue.front(); queue.pop_front();
        for (int axis = 0; axis < 3; ++axis)
            for (int sign : {-1,1}) {
                if (sign < 0 && !p.get(axis)) continue;
                auto q = p; q.get(axis) += sign;
                if ((q >= barrier.extents()).any() || barrier.Get(q) || result->Get(q)) continue;
                result->Set(q); queue.push_back(q);
            }
    }
    return result;
}

void compare_domain(const std::vector<std::array<std::array<double, 3>, 3>>& triangles, chunked_voxel_storage& actual) {
    std::unique_ptr<chunked_voxel_storage> barrier(actual.empty_copy());
    raster_reference(triangles,*barrier);
    auto expected = flood_reference(*barrier);
    const auto counts = actual.num_chunks();
    const size_t cs = actual.chunk_size();
    size_t allocated = 0;
    for (size_t z = 0; z < counts.get(2); ++z)
        for (size_t y = 0; y < counts.get(1); ++y)
            for (size_t x = 0; x < counts.get(0); ++x) {
                const auto c = make_vec(x,y,z);
                if (!actual.get_chunk(c)) continue;
                if (!actual.get_chunk(c)->count()) EXPECT_FALSE(actual.get_chunk(c)->is_explicit());
                ++allocated;
                for (size_t k = 0; k < cs; ++k)
                    for (size_t j = 0; j < cs; ++j)
                        for (size_t i = 0; i < cs; ++i) {
                            const auto p = c*cs+make_vec(i,j,k);
                            ASSERT_EQ(actual.Get(p),expected->Get(p)) << p.format();
                        }
            }
    EXPECT_GT(allocated,0);
    EXPECT_LT(allocated,counts.get(0)*counts.get(1)*counts.get(2));
}

TEST(HierarchicalTraversal, RepeatedRefinementMatchesUniformExterior) {
    auto triangles = box(4.6,4.6,4.6,6.8);
    // An enclosed surface must not create new exterior seeds.
    auto inner = box(6.6,6.6,6.6,2.8);
    triangles.insert(triangles.end(),inner.begin(),inner.end());
    chunked_voxel_storage barrier(0,0,0,1,16,16,16,4);
    raster_reference(triangles,barrier);
    const auto original_count = barrier.count();
    std::unique_ptr<chunked_voxel_storage> seed(barrier.empty_copy());
    seed->Set(make_vec<size_t>(0,0,0));
    for (size_t levels : {size_t(1),size_t(2)}) {
        hierarchical_traversal_options options; options.levels = levels;
        auto result = hierarchical_traversal(triangles,barrier,*seed,options);
        EXPECT_DOUBLE_EQ(result->voxel_size(),1./(size_t(1)<<levels));
        EXPECT_GT(result->count(),0);
        compare_domain(triangles,*result);
        EXPECT_EQ(result->get_chunk(make_vec<size_t>(0,0,0)),nullptr);
    }
    EXPECT_EQ(barrier.count(),original_count);
    EXPECT_EQ(seed->count(),1);
}

TEST(HierarchicalTraversal, RefinesZeroVisitedChunkAtExteriorFace) {
    const std::vector<std::array<std::array<double, 3>, 3>> triangles{
        {{{4.6, 0, 0}, {4.6, 8, 0}, {4.6, 8, 8}}}, {{{4.6, 0, 0}, {4.6, 8, 8}, {4.6, 0, 8}}}};
    chunked_voxel_storage barrier(0,0,0,1,8,8,8,4);
    raster_reference(triangles,barrier);
    std::unique_ptr<chunked_voxel_storage> seed(barrier.empty_copy());
    seed->Set(make_vec<size_t>(0,0,0));
    for (size_t levels : {size_t(1),size_t(2),size_t(3)}) {
        hierarchical_traversal_options options; options.levels = levels;
        auto result = hierarchical_traversal(triangles,barrier,*seed,options);
        EXPECT_GT(result->count(),0);
        compare_domain(triangles,*result);
        // The left half remains coarse; boundary conditions must cross that gap.
        EXPECT_EQ(result->get_chunk(make_vec<size_t>(0,0,0)),nullptr);
    }
}

TEST(HierarchicalTraversal, SeedSurvivesWhenWholeDomainIsRefined) {
    auto triangles = box(1.6,1.6,1.6,2.8);
    chunked_voxel_storage barrier(0,0,0,1,8,8,8,8);
    raster_reference(triangles,barrier);
    std::unique_ptr<chunked_voxel_storage> seed(barrier.empty_copy());
    seed->Set(make_vec<size_t>(0,0,0));
    hierarchical_traversal_options options; options.factor = 3;
    auto actual = hierarchical_traversal(triangles,barrier,*seed,options);
    std::unique_ptr<chunked_voxel_storage> fine(actual->empty_copy());
    raster_reference(triangles,*fine);
    auto expected = flood_reference(*fine);
    EXPECT_EQ(actual->count(),expected->count());
    for (auto p : *expected) ASSERT_TRUE(actual->Get(p));
}

TEST(HierarchicalTraversal, EmptyInterfaceAndInvalidInputs) {
    chunked_voxel_storage barrier(0,0,0,1,8,8,8,4), seed(0,0,0,1,8,8,8,4);
    EXPECT_THROW(hierarchical_traversal({},barrier,seed),std::invalid_argument);
    seed.Set(make_vec<size_t>(0,0,0));
    auto empty = hierarchical_traversal({},barrier,seed);
    EXPECT_EQ(empty->count(),0);
    EXPECT_EQ(empty->empty_chunks().size(),64);
    EXPECT_DOUBLE_EQ(empty->voxel_size(),0.5);
    hierarchical_traversal_options options; options.levels = 0;
    EXPECT_EQ(hierarchical_traversal({},barrier,seed,options)->count(),512);
    options.factor = 1;
    EXPECT_THROW(hierarchical_traversal({},barrier,seed,options),std::invalid_argument);
    options.factor = 2; options.levels = 1;
    barrier.Set(make_vec<size_t>(0,0,0));
    EXPECT_THROW(hierarchical_traversal({},barrier,seed,options),std::invalid_argument);
}

TEST(HierarchicalTraversal, TranslatedGridAndDifferentSeedResolution) {
    // Negative coordinates and nonzero chunk offsets must preserve world bounds.
    chunked_voxel_storage barrier(make_vec<long>(-3,5,-7),0.5,4,make_vec<size_t>(4,4,4));
    const auto origin = barrier.origin();
    auto triangles = box(origin.get(0)+2.3,origin.get(1)+2.3,origin.get(2)+2.3,3.4);
    raster_reference(triangles,barrier);
    chunked_voxel_storage seed(barrier.grid_offset()*long(2),0.25,4,barrier.num_chunks()*size_t(2));
    seed.Set(make_vec<size_t>(0,0,0));
    hierarchical_traversal_options options; options.levels = 2;
    auto result = hierarchical_traversal(triangles,barrier,seed,options);
    for (int a = 0; a < 3; ++a) {
        EXPECT_DOUBLE_EQ(result->origin().get(a),origin.get(a));
        EXPECT_EQ(result->extents().get(a),barrier.extents().get(a)*4);
    }
    compare_domain(triangles,*result);
    seed.Set(make_vec<size_t>(31,31,31)); // Multiple exterior anchors are accepted.
    EXPECT_EQ(hierarchical_traversal(triangles,barrier,seed,options)->count(),result->count());
}

TEST(HierarchicalTraversal, TwoPassMatchesCpuInsideSelectedDomain) {
    const auto selected_backend = std::getenv("VOXEL_TEST_BACKEND");
    const std::string backend = selected_backend ? selected_backend : "cpu";
    auto triangles = box(2.6,2.6,2.6,2.8);
    chunked_voxel_storage barrier(0,0,0,1,8,8,8,2), seed(0,0,0,1,8,8,8,2);
    raster_reference(triangles,barrier); seed.Set(make_vec<size_t>(0,0,0));
    hierarchical_traversal_options options; options.levels = 2;
    auto expected = hierarchical_traversal(triangles,barrier,seed,options);
    options.voxelizer = select_voxelizer("two_pass",backend);
    auto actual = hierarchical_traversal(triangles,barrier,seed,options);
    EXPECT_EQ(actual->count(),expected->count());
    EXPECT_EQ(actual->empty_chunks().size(),expected->empty_chunks().size());
    for (auto p : *expected) ASSERT_TRUE(actual->Get(p));
    compare_domain(triangles,*actual);
}
}
