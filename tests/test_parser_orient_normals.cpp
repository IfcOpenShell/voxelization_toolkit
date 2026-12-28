#include "../voxec.h"
#include <gtest/gtest.h>

namespace {
using grid_ptr=std::unique_ptr<chunked_voxel_storage>;
grid_ptr orient(chunked_voxel_storage* input, int connectedness=26) {
    scope_map scope;
    scope["input"]=input;
    scope["connectedness"]=function_arg_value_type(connectedness);
    std::unique_ptr<voxel_operation_entry> op(voxel_operation_map::create("orient_normals"));
    return grid_ptr(get_value_<chunked_voxel_storage*>(op->invoke(scope)));
}
normal_and_curvature_t::storage_type read(chunked_voxel_storage* grid, size_t x, size_t y, size_t z=2) {
    normal_and_curvature_t::storage_type value;
    grid->Get(make_vec(x,y,z),&value);
    return value;
}
}

TEST(OrientNormals, MinimumSpanningTreeAvoidsWeakestCycleEdge) {
    chunked_voxel_storage input(0.,0.,0.,.1,8,8,8,4,normal_and_curvature_t{});
    const size_t xs[]={2,3,3,2}, ys[]={2,2,3,3};
    const double degrees[]={0,80,150,20};
    for (size_t i=0;i<4;++i) {
        const double angle=degrees[i]*std::acos(-1.)/180.;
        normal_and_curvature_t::storage_type value(int16_t(32766*std::cos(angle)),
            int16_t(32766*std::sin(angle)),0,int16_t(100+i));
        input.Set(make_vec(xs[i],ys[i],size_t(2)),&value);
    }
    auto output=orient(&input,6);
    EXPECT_EQ(output->count(),input.count());
    // Prim follows A-D-C-B, rather than the weak A-B edge.
    EXPECT_LT(read(output.get(),3,2).nxyz_curv[1],0);
    EXPECT_LT(read(output.get(),3,3).nxyz_curv[1],0);
    EXPECT_GT(read(output.get(),2,3).nxyz_curv[1],0);
    for(size_t i=0;i<4;++i) {
        EXPECT_EQ(read(output.get(),xs[i],ys[i]).nxyz_curv[3],100+i);
        EXPECT_GE(read(&input,xs[i],ys[i]).nxyz_curv[1],0);
    }
    auto twice=orient(output.get(),6);
    for(const auto& p:*output) {
        normal_and_curvature_t::storage_type a,b;
        output->Get(p,&a); twice->Get(p,&b);
        EXPECT_EQ(a,b);
    }
}

TEST(OrientNormals, ForestUndefinedNormalsAndBoundaries) {
    chunked_voxel_storage input(0.,0.,0.,1.,8,8,8,4,normal_and_curvature_t{});
    normal_and_curvature_t::storage_type a(-32766,0,0,30),b(32766,0,0,40),undefined(0,0,0,32766);
    input.Set(make_vec<size_t>(0,0,0),&a);
    input.Set(make_vec<size_t>(1,0,0),&b);
    input.Set(make_vec<size_t>(2,0,0),&undefined);
    input.Set(make_vec<size_t>(3,0,0),&a);
    input.Set(make_vec<size_t>(7,7,7),&a);
    auto output=orient(&input);
    EXPECT_EQ(output->count(),5);
    EXPECT_EQ(read(output.get(),0,0,0).nxyz_curv[0],32766);
    EXPECT_EQ(read(output.get(),1,0,0).nxyz_curv[0],32766);
    EXPECT_EQ(read(output.get(),2,0,0),undefined);
    EXPECT_EQ(read(output.get(),3,0,0).nxyz_curv[0],32766);
    EXPECT_EQ(read(output.get(),7,7,7).nxyz_curv[0],32766);
    chunked_voxel_storage empty(0.,0.,0.,1.,8,8,8,4,normal_and_curvature_t{});
    EXPECT_EQ(orient(&empty)->count(),0);
    chunked_voxel_storage bits(0.,0.,0.,1.,8,8,8,4);
    EXPECT_THROW(orient(&bits),std::invalid_argument);
    EXPECT_THROW(orient(&input,18),std::invalid_argument);
}
