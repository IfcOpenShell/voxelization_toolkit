#include "../voxec.h"
#include "../polyfill.h"
#include <gtest/gtest.h>
#include <limits>
namespace {
std::vector<float> vertices{2.2f,2.2f,2.2f, 3.2f,2.2f,2.2f, 3.2f,3.2f,2.2f, 2.2f,3.2f,2.2f,
    2.2f,2.2f,3.2f, 3.2f,2.2f,3.2f, 3.2f,3.2f,3.2f, 2.2f,3.2f,3.2f};
std::vector<uint32_t> indices{0,2,1,0,3,2,4,5,6,4,6,7,0,1,5,0,5,4,1,2,6,1,6,5,2,3,7,2,7,6,3,0,4,3,4,7};
template<class T> binary_buffer buffer(const std::vector<T>& values,buffer_scalar type=buffer_scalar::bytes) {
    return binary_buffer(values.data(),values.size()*sizeof(T),type);
}
TEST(IndexedGeometry, OwnedBuffersAndIndependentOccupancyReference) {
    auto source=vertices;
    auto v=buffer(source), i=buffer(indices);
    source[0]=1000;
    auto triangles=decode_indexed_geometry(v,i);
    ASSERT_EQ(triangles.size(),12);
    EXPECT_DOUBLE_EQ(triangles[0][0],double(vertices[0]));
    indexed_voxelization_options options; options.voxel_size=.25; options.chunk_size=4; options.padding=4;
    for(const auto& execution_mode: {"single_pass","two_pass"}) {
    options.execution=select_voxelizer(execution_mode);
    auto actual=voxelize_indexed_geometry(v,i,options);
    EXPECT_EQ(actual->count(),98);
    const auto extent=actual->extents();
    double half[3]{.125,.125,.125};
    for(size_t z=0;z<extent.get(2);++z) for(size_t y=0;y<extent.get(1);++y) for(size_t x=0;x<extent.get(0);++x) {
        double center[3]; actual->GetCenter(x,y,z,center[0],center[1],center[2]);
        bool expected=false;
        for(const auto& t:triangles) {
            double points[3][3]; std::copy(t.begin(),t.end(),&points[0][0]);
            if(triBoxOverlap(center,half,points)) { expected=true; break; }
        }
        ASSERT_EQ(actual->Get(make_vec(x,y,z)),expected);
    }
    }
}
TEST(IndexedGeometry, TypedFormatsVolumeAndRegistry) {
    const std::vector<double> doubles(vertices.begin(),vertices.end());
    const std::vector<uint16_t> shorts(indices.begin(),indices.end());
    const auto v=buffer(doubles,buffer_scalar::float64), i=buffer(shorts,buffer_scalar::uint16);
    for(const auto& type: {"bit","uint8","uint32","normal_curvature"}) {
        scope_map scope;
        scope["vertices"]=v; scope["indices"]=i;
        scope["VOXELSIZE"]=.25; scope["CHUNKSIZE"]=4;
        scope["type"]=function_arg_value_type(std::string(type));
        std::unique_ptr<voxel_operation_entry> command(voxel_operation_map::create("voxelize_indexed"));
        std::unique_ptr<chunked_voxel_storage> result(boost::get<chunked_voxel_storage*>(command->invoke(scope)));
        EXPECT_EQ(result->count(),98);
        EXPECT_EQ(result->value_bits(),std::string(type)=="bit"?1:std::string(type)=="uint8"?8:std::string(type)=="uint32"?32:64);
    }
    indexed_voxelization_options options; options.voxel_size=.25; options.chunk_size=4; options.padding=4; options.method="volume";
    auto result=voxelize_indexed_geometry(v,i,options);
    EXPECT_EQ(result->count(),125);
}
TEST(IndexedGeometry, RejectsMalformedAndUnsupportedInputs) {
    auto v=buffer(vertices), i=buffer(indices);
    EXPECT_THROW(decode_indexed_geometry(binary_buffer(vertices.data(),5),i),std::invalid_argument);
    EXPECT_THROW(decode_indexed_geometry(v,binary_buffer(indices.data(),5)),std::invalid_argument);
    auto invalid=indices; invalid[0]=8;
    EXPECT_THROW(decode_indexed_geometry(v,buffer(invalid)),std::out_of_range);
    std::vector<int32_t> signed_indices(indices.begin(),indices.end()); signed_indices[0]=-1;
    EXPECT_THROW(decode_indexed_geometry(v,buffer(signed_indices,buffer_scalar::int32)),std::out_of_range);
    auto nonfinite=vertices; nonfinite[0]=std::numeric_limits<float>::infinity();
    EXPECT_THROW(decode_indexed_geometry(buffer(nonfinite),i),std::invalid_argument);
    EXPECT_THROW(decode_indexed_geometry(buffer(vertices,buffer_scalar::float32),i,"float64"),std::invalid_argument);
    EXPECT_TRUE(decode_indexed_geometry({},{}).empty());
    indexed_voxelization_options options; options.voxel_size=0;
    EXPECT_THROW(voxelize_indexed_geometry(v,i,options),std::invalid_argument);
    options.voxel_size=std::numeric_limits<double>::max();
    EXPECT_THROW(voxelize_indexed_geometry(v,i,options),std::out_of_range);
    options.voxel_size=1.e-8; options.chunk_size=4;
    EXPECT_THROW(voxelize_indexed_geometry(v,i,options),std::length_error);
}
TEST(IndexedGeometry, ExecutionModesAndOptionalCommands) {
    EXPECT_EQ(select_voxelizer().execution_mode,voxelizer_execution_mode::single_pass);
    EXPECT_THROW(select_voxelizer("existing"),std::runtime_error);
    EXPECT_THROW(select_voxelizer("single_pass","cuda"),std::invalid_argument);
    const auto& commands=voxel_operation_map::map();
    EXPECT_EQ(commands.count("voxelize_indexed"),1);
#ifdef WITH_OCCT
    EXPECT_EQ(commands.count("voxelize"),1);
#else
    for(const auto& name:{"voxelize","plane","halfspace","dump_surfaces","local_sweep","local_move","hierarchical_traversal"})
        EXPECT_EQ(commands.count(name),0) << name;
#endif
#ifndef WITH_IFC
    EXPECT_EQ(commands.count("parse"),0);
#endif
}
}
