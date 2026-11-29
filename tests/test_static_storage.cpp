#include "../voxec.h"
#include <gtest/gtest.h>
#include <cstdlib>
#include <memory>
#include <type_traits>

#ifdef WITH_OCCT
TEST(StaticStorage, HierarchicalTraversalCommand) {
    const auto shape = BRepPrimAPI_MakeBox(gp_Pnt(2.6,2.6,2.6),2.8,2.8,2.8).Shape();
    BRepMesh_IncrementalMesh mesh(shape,0.1);
    BRep_Builder builder;
    TopoDS_Compound compound;
    builder.MakeCompound(compound); builder.Add(compound,shape);
    geometry_collection_t surfaces{{{nullptr,1},compound}};
    chunked_voxel_storage input(0,0,0,1,8,8,8,2), seed(0,0,0,1,8,8,8,2);
    voxelizer<>(shape,&input,false,false).Convert();
    seed.Set(make_vec<size_t>(0,0,0));
    scope_map scope;
    scope["input"] = &input;
    scope["seed"] = &seed;
    scope["surfaces"] = &surfaces;
    scope["factor"] = 2;
    scope["levels"] = 2;
    std::unique_ptr<voxel_operation_entry> command(voxel_operation_map::create("hierarchical_traversal"));
    ASSERT_NE(command,nullptr);
    std::unique_ptr<chunked_voxel_storage> result(
        boost::get<chunked_voxel_storage*>(command->invoke(scope)));
    EXPECT_DOUBLE_EQ(result->voxel_size(),0.25);
    EXPECT_GT(result->count(),0);
    scope["levels"] = -1;
    EXPECT_THROW(command->invoke(scope),std::invalid_argument);
}

TEST(StaticStorage, VoxelizeCommandSelectsTwoPassAtRuntime) {
    const auto selected_backend = std::getenv("VOXEL_TEST_BACKEND");
    const std::string backend = selected_backend ? selected_backend : "cpu";
    BRep_Builder builder;
    TopoDS_Compound compound;
    builder.MakeCompound(compound);
    const auto box = BRepPrimAPI_MakeBox(gp_Pnt(2.2,2.2,2.2),3.,3.,3.).Shape();
    BRepMesh_IncrementalMesh mesh(box,0.1);
    builder.Add(compound,box);
    geometry_collection_t shapes{{{nullptr,42},compound}};
    scope_map scope;
    scope["input"] = &shapes;
    scope["VOXELSIZE"] = 1.;
    scope["CHUNKSIZE"] = 4;
    scope["THREADS"] = 2; // The two-pass path manages its own parallelism.
    scope["EXECUTION_MODE"] = function_arg_value_type(std::string("two_pass"));
    scope["VOXEL_BACKEND"] = function_arg_value_type(backend);
    auto invoke = [&]() {
        return std::unique_ptr<chunked_voxel_storage>(
            boost::get<chunked_voxel_storage*>(op_voxelize<>{}.invoke(scope)));
    };
    auto surface = invoke();
    EXPECT_GT(surface->count(),0);
    scope["type"] = function_arg_value_type(std::string("uint32"));
    auto volume = invoke();
    EXPECT_GT(volume->count(),surface->count());
    for (auto p : *volume) {
        uint32_t value = 0;
        volume->Get(p,&value);
        ASSERT_EQ(value,42);
    }
    scope["execution_mode"] = function_arg_value_type(std::string("invalid"));
    EXPECT_THROW(invoke(),std::runtime_error);
    scope["execution_mode"] = function_arg_value_type(std::string("single_pass"));
    scope["backend"] = function_arg_value_type(std::string("cpu"));
    scope["device"] = 0;
    EXPECT_GT(invoke()->count(),0); // Per-command selection overrides the defaults.
}

static_assert(!std::is_polymorphic_v<voxelizer<chunked_voxel_storage>>);
static_assert(!std::is_polymorphic_v<processor>);
#endif
static_assert(!std::is_polymorphic_v<chunked_voxel_storage>);
static_assert(!std::is_polymorphic_v<op_count<chunked_voxel_storage>>);
static_assert(!std::is_polymorphic_v<op_union<chunked_voxel_storage>>);
static_assert(!std::is_polymorphic_v<post_process>);

TEST(StaticStorage, SetCommandAllocatesAroundTheSeed) {
    scope_map scope;
    scope["x"] = 0.0;
    scope["y"] = 0.0;
    scope["z"] = 0.0;
    scope["VOXELSIZE"] = 0.05;
    scope["CHUNKSIZE"] = 8;
    scope["THREADS"] = 1;
    std::unique_ptr<chunked_voxel_storage> storage(
        boost::get<chunked_voxel_storage*>(op_set<chunked_voxel_storage>{}.invoke(scope)));
    ASSERT_EQ(storage->count(), 1);
    EXPECT_TRUE(storage->Get(make_vec<size_t>(8, 8, 8)));
}

TEST(StaticStorage, FormatsAndCommandResults) {
    for (auto format : {voxel_desc_t(bit_t{}), voxel_desc_t(voxel_uint8_t{}),
                        voxel_desc_t(voxel_uint32_t{}), voxel_desc_t(normal_and_curvature_t{})}) {
        chunked_voxel_storage storage(0, 0, 0, 1, 8, 8, 8, 4, format);
        storage.Set(make_vec<size_t>(1, 2, 3));
        scope_map scope;
        scope["input"] = &storage;
        EXPECT_EQ(get_value_<int>(op_count<chunked_voxel_storage>{}.invoke(scope)), 1);
        std::unique_ptr<chunked_voxel_storage> copy(
            boost::get<chunked_voxel_storage*>(op_copy<chunked_voxel_storage>{}.invoke(scope)));
        EXPECT_EQ(copy->value_bits(), format.bits);
        EXPECT_EQ(copy->count(), 1);
        EXPECT_TRUE(copy->Get(make_vec<size_t>(1, 2, 3)));
    }
}

TEST(StaticStorage, ConstantMaterializationAndConversion) {
    chunked_voxel_storage storage(0, 0, 0, 1, 8, 8, 8, 4, voxel_uint32_t{});
    storage.create_constant(make_vec<size_t>(0, 0, 0), 42);
    auto pos = make_vec<size_t>(1, 1, 1);
    uint32_t value = 0;
    storage.Get(pos, &value);
    EXPECT_EQ(value, 42);
    uint32_t changed = 7;
    storage.Set(make_vec<size_t>(2, 2, 2), &changed);
    storage.Get(pos, &value);
    EXPECT_EQ(value, 42);
    bit_t bits;
    std::unique_ptr<chunked_voxel_storage> copy(storage.copy_as(&bits));
    EXPECT_EQ(copy->count(), 64);
    EXPECT_EQ(copy->get_chunk(make_vec<size_t>(0, 0, 0))->value_bits(), 1);
}

TEST(StaticStorage, RegionSharesReadsAndPreservesGrid) {
    chunked_voxel_storage storage(0, 0, 0, 1, 8, 8, 8, 4);
    storage.Set(make_vec<size_t>(1, 1, 1));
    storage.Set(make_vec<size_t>(6, 1, 1));
    std::unique_ptr<chunked_voxel_storage> left(chunked_voxel_storage::make(&storage, 0, 2));
    EXPECT_EQ(left->count(), 1);
    EXPECT_TRUE(left->Get(make_vec<size_t>(6, 1, 1))); // Neighbours outside the iteration range remain readable.
    std::unique_ptr<chunked_voxel_storage> output(left->empty_copy());
    EXPECT_TRUE((output->origin() == storage.origin()).all());
    EXPECT_TRUE((output->extents() == storage.extents()).all());
    left.reset();
    EXPECT_EQ(storage.count(), 2);
}
