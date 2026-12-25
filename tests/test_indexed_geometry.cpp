#include "../voxec.h"
#include "../polyfill.h"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <cstring>
namespace {
std::vector<float> vertices{2.2f,2.2f,2.2f, 3.2f,2.2f,2.2f, 3.2f,3.2f,2.2f, 2.2f,3.2f,2.2f,
    2.2f,2.2f,3.2f, 3.2f,2.2f,3.2f, 3.2f,3.2f,3.2f, 2.2f,3.2f,3.2f};
std::vector<uint32_t> indices{0,2,1,0,3,2,4,5,6,4,6,7,0,1,5,0,5,4,1,2,6,1,6,5,2,3,7,2,7,6,3,0,4,3,4,7};
template<class T> binary_buffer buffer(const std::vector<T>& values,buffer_scalar type=buffer_scalar::bytes) {
    auto bytes=std::make_shared<arena_vector<unsigned char>>(values.size()*sizeof(T));
    if(!bytes->empty()) std::memcpy(bytes->data(),values.data(),bytes->size());
    return {type,std::move(bytes)};
}
TEST(IndexedGeometry, OwnedBuffersAndIndependentOccupancyReference) {
    auto source=vertices;
    auto v=buffer(source), i=buffer(indices);
    source[0]=1000;
    auto triangles=decode_indexed_geometry(v,i);
    ASSERT_EQ(triangles.size(),12);
    EXPECT_DOUBLE_EQ(triangles[0][0][0],double(vertices[0]));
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
            double points[3][3];
            for (size_t corner=0;corner<3;++corner)
                std::copy(t[corner].begin(),t[corner].end(),points[corner]);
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
    for(const auto& type: {"bit","uint8","uint32","normal_curvature","float32","eigenvalues"}) {
        scope_map scope;
        scope["vertices"]=v; scope["indices"]=i;
        scope["VOXELSIZE"]=.25; scope["CHUNKSIZE"]=4;
        scope["type"]=function_arg_value_type(std::string(type));
        std::unique_ptr<voxel_operation_entry> command(voxel_operation_map::create("voxelize_indexed"));
        std::unique_ptr<chunked_voxel_storage> result(boost::get<chunked_voxel_storage*>(command->invoke(scope)));
        EXPECT_EQ(result->count(),98);
        EXPECT_EQ(result->value_bits(),std::string(type)=="bit"?1:std::string(type)=="uint8"?8:(std::string(type)=="uint32" || std::string(type)=="float32")?32:std::string(type)=="eigenvalues"?96:64);
    }
    indexed_voxelization_options options; options.voxel_size=.25; options.chunk_size=4; options.padding=4; options.method="volume";
    auto result=voxelize_indexed_geometry(v,i,options);
    EXPECT_EQ(result->count(),125);
}
TEST(IndexedGeometry, CallerRangesControlIndependentVolumeFills) {
    const auto v=buffer(vertices),i=buffer(indices);
    const auto faces=buffer(std::vector<uint32_t>{0,2,2,2,4,2,6,2,8,2,10,2},buffer_scalar::uint32);
    for(const auto& mode:{"single_pass","two_pass"}) for(const auto& type:{"bit","uint8","uint32","normal_curvature","float32","eigenvalues"}) {
        indexed_voxelization_options o; o.voxel_size=.25;o.chunk_size=4;o.padding=4;
        o.execution=select_voxelizer(mode);o.type=type;o.method="volume";
        EXPECT_EQ(voxelize_indexed_geometry(v,i,o)->count(),125);
        // Six independently filled open faces must not jointly fill the box.
        o.ranges=faces;
        EXPECT_EQ(voxelize_indexed_geometry(v,i,o)->count(),98);
        o.method="surface";
        EXPECT_EQ(voxelize_indexed_geometry(v,i,o)->count(),98);
        o.method="volume";o.ranges=buffer(std::vector<uint32_t>{0,12});
        EXPECT_EQ(voxelize_indexed_geometry(v,i,o)->count(),125);
        o.ranges=buffer(std::vector<uint32_t>{0,11});
        EXPECT_THROW(voxelize_indexed_geometry(v,i,o),std::invalid_argument);
    }
    auto vs=vertices;for(float x:vertices) vs.push_back(x+4.f);
    auto is=indices;for(auto x:indices) is.push_back(x+8);
    indexed_voxelization_options o;o.voxel_size=.25;o.chunk_size=4;o.padding=4;o.method="volume";
    o.ranges=buffer(std::vector<uint32_t>{0,12,12,12});
    EXPECT_EQ(voxelize_indexed_geometry(buffer(vs),buffer(is),o)->count(),250);
    o.ranges=buffer(std::vector<uint32_t>{});
    EXPECT_EQ(voxelize_indexed_geometry({}, {}, o)->count(),0);
}
TEST(IndexedGeometry, RejectsMalformedAndUnsupportedInputs) {
    auto v=buffer(vertices), i=buffer(indices);
    EXPECT_THROW(decode_indexed_geometry(binary_buffer{buffer_scalar::bytes,std::make_shared<const arena_vector<unsigned char>>(5)},i),std::invalid_argument);
    EXPECT_THROW(decode_indexed_geometry(v,binary_buffer{buffer_scalar::bytes,std::make_shared<const arena_vector<unsigned char>>(5)}),std::invalid_argument);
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
    EXPECT_EQ(commands.count("halfspace"),1);
    EXPECT_EQ(commands.count("plane"),1);
#ifdef WITH_OCCT
    EXPECT_EQ(commands.count("voxelize"),1);
#else
    for(const auto& name:{"voxelize","dump_surfaces","local_sweep","local_move","hierarchical_traversal"})
        EXPECT_EQ(commands.count(name),0) << name;
#endif
#ifndef WITH_IFC
    EXPECT_EQ(commands.count("parse"),0);
#endif
}

TEST(IndexedGeometry, ValidatedProductRangesAndConservativeProjection) {
    const auto triangles=decode_indexed_geometry(buffer(vertices),buffer(indices));
    const auto ranges=decode_indexed_ranges(buffer(std::vector<uint32_t>{0,6,6,6},buffer_scalar::uint32),triangles);
    ASSERT_EQ(ranges.size(),2);
    EXPECT_EQ(ranges[1].first(),6);
    EXPECT_EQ(ranges[1].count(),6);
    indexed_range_mask mask(2);mask.disable(0);
    indexed_triangle_source stream(triangles,ranges,mask.words());
    size_t visited=0;
    stream.for_each([&](const std::array<std::array<double, 3>, 3>& triangle) { EXPECT_EQ(triangle,triangles[6+visited]);++visited; });
    EXPECT_EQ(visited,6);
    EXPECT_EQ(stream.size(),6);
    mask.disable(1);
    EXPECT_TRUE(indexed_triangle_source(triangles,ranges,mask.words()).empty());
    const std::vector<uint64_t> invalid_padding{4},invalid_length;
    EXPECT_THROW(indexed_triangle_source(triangles,ranges,invalid_padding),std::invalid_argument);
    EXPECT_THROW(indexed_triangle_source(triangles,ranges,invalid_length),std::invalid_argument);
    for(const auto& bad: {std::vector<uint32_t>{0,0},std::vector<uint32_t>{0,13},
        std::vector<uint32_t>{1,11},std::vector<uint32_t>{0,5,6,6},std::vector<uint32_t>{0,7,6,6},
        std::vector<uint32_t>{0,6},std::vector<uint32_t>{0},std::vector<uint32_t>{0,UINT32_MAX}})
        EXPECT_THROW(decode_indexed_ranges(buffer(bad,buffer_scalar::uint32),triangles),std::invalid_argument);
    EXPECT_THROW(decode_indexed_ranges(buffer(std::vector<uint16_t>{0,12},buffer_scalar::uint16),triangles),std::invalid_argument);
    EXPECT_THROW(decode_indexed_ranges({},triangles),std::invalid_argument);

    // A zero primitive belongs to the domain. Strict world-space rejection would
    // lose this near-Z=0 contact after the executor normalizes its coordinates.
    const std::vector<std::array<std::array<double, 3>, 3>> near_face{{{{.2, .2, 2.220446049250313e-16}, {.8, .2, 2.220446049250313e-16}, {.2, .8, 1.}}}};
    const indexed_triangle_range range(near_face,0,1);
    chunked_voxel_storage domain(0.,0.,-8.,.0625,16,16,144,8);
    domain.create_constant(make_vec<size_t>(0,0,15),0);
    EXPECT_TRUE(range.intersects_domain(domain,0.,voxelizer_execution_mode::two_pass));
    EXPECT_TRUE(range.intersects_domain(domain,0.,voxelizer_execution_mode::single_pass));
    chunked_voxel_storage empty(0.,0.,-8.,.0625,16,16,144,8);
    EXPECT_FALSE(range.intersects_domain(empty,0.,voxelizer_execution_mode::two_pass));
}

TEST(IndexedGeometry, RangeBitmaskCrossesWordsAndPreservesDisabledBits) {
    indexed_range_mask mask(130);
    EXPECT_EQ(mask.words().size(),3);
    EXPECT_EQ(mask.count(),130);
    for(size_t id: {size_t(0),size_t(63),size_t(64),size_t(129)}) { mask.disable(id);mask.disable(id); }
    EXPECT_EQ(mask.count(),126);
    std::vector<size_t> visited;
    mask.for_each_enabled([&](size_t id) { visited.push_back(id); });
    ASSERT_EQ(visited.size(),126);
    EXPECT_TRUE(std::is_sorted(visited.begin(),visited.end()));
    for(size_t id: {size_t(0),size_t(63),size_t(64),size_t(129)}) EXPECT_FALSE(mask.enabled(id));
    mask.for_each_enabled([&](size_t id) { mask.disable(id); });
    EXPECT_EQ(mask.count(),0);
    EXPECT_EQ(mask.words()[2],0);
    size_t calls=0;mask.for_each_enabled([&](size_t) { ++calls; });EXPECT_EQ(calls,0);
    EXPECT_THROW(mask.disable(130),std::out_of_range);
    indexed_range_mask empty(0);EXPECT_EQ(empty.words().size(),0);EXPECT_EQ(empty.count(),0);
}

TEST(IndexedGeometry, ProductRangeCullingPreservesFullHierarchicalMasks) {
    // An outer surface and a disconnected interior object are separate products.
    // The latter must not enter the fine executor after the coarse classification.
    for(const auto mode: {"single_pass","two_pass"}) for(const int factor: {2,3}) {
        std::vector<double> points;
        std::vector<uint32_t> faces;
        const std::array<double,3> translation{{1000000.1,-2000000.2,3000000.3}};
        for(int product=0;product<2;++product) {
            const double edge=product?.25:6.;
            const double lower=product?3.1:.2;
            for(size_t i=0;i<vertices.size();i+=3) for(int a=0;a<3;++a)
                points.push_back(translation[a]+lower+(double(vertices[i+a])-double(vertices[0]))*edge);
            for(auto i:indices) faces.push_back(i+uint32_t(product*8));
        }
        const auto v=buffer(points,buffer_scalar::float64),i=buffer(faces,buffer_scalar::uint32);
        const auto triangles=decode_indexed_geometry(v,i);
        const auto ranges=decode_indexed_ranges(buffer(std::vector<uint32_t>{0,12,12,12}),triangles);
        indexed_voxelization_options voxelization;
        voxelization.voxel_size=.4;voxelization.chunk_size=2;voxelization.padding=3;
        voxelization.execution=select_voxelizer(mode);
        auto coarse=voxelize_indexed_geometry(v,i,voxelization);
        auto seed=std::unique_ptr<chunked_voxel_storage>(coarse->empty_copy());
        seed->Set(make_vec<size_t>(0,0,0));
        hierarchical_traversal_options options;
        options.levels=2;options.factor=factor;options.epsilon=1e-8;options.voxelizer=select_voxelizer(mode);
        auto expected=hierarchical_traversal(triangles,*coarse,*seed,options);
        hierarchical_traversal_statistics statistics;
        options.ranges=ranges;options.statistics=&statistics;
        auto actual=hierarchical_traversal(triangles,*coarse,*seed,options);
        ASSERT_TRUE((actual->num_chunks()==expected->num_chunks()).all());
        EXPECT_EQ(actual->count(),expected->count());
        const auto counts=actual->num_chunks();
        const size_t cs=actual->chunk_size();
        for(size_t z=0;z<counts.get(2);++z) for(size_t y=0;y<counts.get(1);++y) for(size_t x=0;x<counts.get(0);++x) {
            const auto c=make_vec(x,y,z);
            const auto a=actual->get_chunk(c),b=expected->get_chunk(c);
            ASSERT_EQ(a!=nullptr,b!=nullptr);
            if(!a) continue;
            EXPECT_EQ(a->is_explicit(),b->is_explicit());
            for(size_t k=0;k<cs;++k) for(size_t j=0;j<cs;++j) for(size_t n=0;n<cs;++n) {
                const auto p=c*cs+make_vec(n,j,k);
                ASSERT_EQ(actual->Get(p),expected->Get(p));
            }
        }
        ASSERT_EQ(statistics.levels.size(),2);
        EXPECT_EQ(statistics.levels[0].input_ranges,2);
        EXPECT_EQ(statistics.levels[0].active_ranges,1);
        EXPECT_EQ(statistics.levels[1].input_ranges,statistics.levels[0].active_ranges);
        EXPECT_EQ(statistics.levels[1].active_triangles,12);
    }
}
}

TEST(IndexedGeometry, HalfOpenFacesAreInvariantUnderIndependentGridOrigins) {
    const std::vector<uint32_t> faces{0,1,2,0,2,3};
    for (const auto* mode : {"single_pass","two_pass"}) {
        for (int axis=0;axis<3;++axis) for (double position : {-2.1,0.,2.1}) {
            std::vector<double> points;
            for (const auto& pair : {std::array<double,2>{.123,.123}, {.217,.123}, {.217,.217}, {.123,.217}}) {
                size_t component=0;
                for(int a=0;a<3;++a) points.push_back(a==axis ? position : pair[component++]);
            }
            indexed_voxelization_options options;
            options.voxel_size=.05;options.chunk_size=16;options.padding=4;
            options.execution=select_voxelizer(mode);
            const auto v=buffer(points,buffer_scalar::float64),i=buffer(faces,buffer_scalar::uint32);
            auto independent=voxelize_indexed_geometry(v,i,options);
            chunked_voxel_storage reference(make_vec<long>(-6,-6,-6),.05,16,make_vec<size_t>(16,16,16));
            options.grid=&reference;
            auto templated=voxelize_indexed_geometry(v,i,options);
            EXPECT_EQ(independent->count(),9) << mode << ", axis " << axis << ", position " << position;
            EXPECT_EQ(templated->count(),9);
            const std::unique_ptr<chunked_voxel_storage> only_independent(independent->boolean_subtraction(templated.get()));
            const std::unique_ptr<chunked_voxel_storage> only_templated(templated->boolean_subtraction(independent.get()));
            EXPECT_EQ(only_independent->count(),0);
            EXPECT_EQ(only_templated->count(),0);
        }
    }
}
