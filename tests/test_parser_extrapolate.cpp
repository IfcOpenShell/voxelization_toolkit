#include "../voxec.h"
#include <gtest/gtest.h>

namespace {
using grid_ptr=std::unique_ptr<chunked_voxel_storage>;
grid_ptr extrapolate(scope_map scope) {
    std::unique_ptr<voxel_operation_entry> op(voxel_operation_map::create("extrapolate"));
    return grid_ptr(get_value_<chunked_voxel_storage*>(op->invoke(scope)));
}
}

TEST(Extrapolate, RecoversWallBesideBalconyWithoutFollowingItsNormals) {
    chunked_voxel_storage domain(0.,0.,0.,.1,16,16,16,4,normal_and_curvature_t{});
    chunked_voxel_storage seed(0.,0.,0.,.1,16,16,16,4,normal_and_curvature_t{});
    // Nonzero PCA variation can still describe a planar voxel staircase.
    normal_and_curvature_t::storage_type wall(32766,0,0,1000),bent(23169,0,23169,2000),balcony(0,0,32766,0);
    for(size_t z=2;z<=10;++z) for(size_t y=2;y<=10;++y) {
        const auto p=make_vec<size_t>(4,y,z);
        const bool reliable=z<5 || z>7;
        domain.Set(p,reliable?&wall:&bent);
        if(reliable) seed.Set(p,&wall);
    }
    for(size_t x=5;x<=10;++x) for(size_t y=2;y<=10;++y) domain.Set(make_vec<size_t>(x,y,6),&balcony);
    scope_map scope;
    scope["seed"]=&seed; scope["domain"]=&domain;
    scope["radius"]=function_arg_value_type(4);
    scope["tolerance"]=function_arg_value_type(.025);
    auto output=extrapolate(scope);
    EXPECT_EQ(output->count(),81);
    EXPECT_FALSE(output->Get(make_vec<size_t>(5,5,6)));
    normal_and_curvature_t::storage_type actual;
    output->Get(make_vec<size_t>(4,5,6),&actual);
    EXPECT_EQ(actual,bent); // Selection preserves the domain's original values.
    EXPECT_EQ(seed.count(),54); EXPECT_EQ(domain.count(),135);
    scope["radius"]=function_arg_value_type(.4); // Physical length, also four voxels.
    EXPECT_EQ(extrapolate(scope)->count(),81);
    scope["tolerance"]=function_arg_value_type(1); // Integer lengths stay in voxels.
    EXPECT_EQ(extrapolate(scope)->count(),90);
}

TEST(Extrapolate, OriginalSupportBoundsGrowthAndDoesNotJumpGaps) {
    chunked_voxel_storage domain(0.,0.,0.,1.,16,16,16,4),seed(0.,0.,0.,1.,16,16,16,4,normal_and_curvature_t{});
    normal_and_curvature_t::storage_type normal(32766,0,0,0);
    for(size_t z=1;z<=13;++z) for(size_t y=2;y<=6;++y) {
        const auto p=make_vec<size_t>(0,y,z); domain.Set(p);
        if(z<=3) seed.Set(p,&normal);
    }
    // A coplanar but disconnected island has nearby supporting seeds.
    domain.Set(make_vec<size_t>(0,8,2));
    scope_map scope; scope["seed"]=&seed;scope["domain"]=&domain;
    scope["radius"]=function_arg_value_type(3);scope["min_support"]=function_arg_value_type(1);
    auto output=extrapolate(scope);
    EXPECT_TRUE(output->Get(make_vec<size_t>(0,4,6)));
    EXPECT_FALSE(output->Get(make_vec<size_t>(0,4,7)));
    EXPECT_FALSE(output->Get(make_vec<size_t>(0,8,2)));
}

TEST(Extrapolate, FitsCylinderFromUnorientedNormalsAndRejectsRadialSpur) {
    chunked_voxel_storage domain(0.,0.,0.,1.,40,40,16,4),seed(0.,0.,0.,1.,40,40,16,4,normal_and_curvature_t{});
    for(size_t x=7;x<=33;++x) for(size_t y=7;y<=33;++y) {
        const double dx=double(x)-20,dy=double(y)-20,r=std::hypot(dx,dy),angle=std::atan2(dy,dx);
        if(std::abs(r-12)>.45) continue;
        for(size_t z=2;z<=10;++z) {
            const auto p=make_vec<size_t>(x,y,z);domain.Set(p);
            if(std::abs(angle)<.4) continue;
            const double sign=(x+y+z)%2?-1.:1.;
            normal_and_curvature_t::storage_type n(int16_t(sign*32766*dx/r),int16_t(sign*32766*dy/r),0,66);
            seed.Set(p,&n);
        }
    }
    for(size_t x=32;x<=35;++x) domain.Set(make_vec<size_t>(x,24,6));
    scope_map scope; scope["seed"]=&seed;scope["domain"]=&domain;
    scope["radius"]=function_arg_value_type(7);scope["fit_radius"]=function_arg_value_type(5);
    scope["normal_tolerance"]=function_arg_value_type(.5);
    auto output=extrapolate(scope);
    EXPECT_FALSE(seed.Get(make_vec<size_t>(31,24,6)));
    EXPECT_TRUE(output->Get(make_vec<size_t>(31,24,6)));
    EXPECT_TRUE(output->Get(make_vec<size_t>(32,20,6)));
    EXPECT_GT(output->count(),seed.count());
    EXPECT_FALSE(output->Get(make_vec<size_t>(35,24,6)));
    scope["planar_curvature"]=function_arg_value_type(.01);
    auto planes_only=extrapolate(scope);
    EXPECT_FALSE(planes_only->Get(make_vec<size_t>(32,20,6)));
}

TEST(Extrapolate, ValidatesThresholdsAlignmentAndSeedType) {
    chunked_voxel_storage domain(0.,0.,0.,1.,8,8,8,4),seed(0.,0.,0.,1.,8,8,8,4,normal_and_curvature_t{});
    scope_map scope;scope["seed"]=&seed;scope["domain"]=&domain;
    EXPECT_EQ(extrapolate(scope)->count(),0);
    scope["radius"]=function_arg_value_type(0);
    EXPECT_THROW(extrapolate(scope),std::invalid_argument);
    scope.erase("radius");scope["tolerance"]=function_arg_value_type(std::numeric_limits<double>::quiet_NaN());
    EXPECT_THROW(extrapolate(scope),std::invalid_argument);
    scope["radius"]=function_arg_value_type(std::numeric_limits<double>::infinity());
    EXPECT_THROW(extrapolate(scope),std::invalid_argument);
    scope.erase("radius");
    scope.erase("tolerance");scope["seed"]=&domain;
    EXPECT_THROW(extrapolate(scope),std::invalid_argument);
    scope["seed"]=&seed;
    normal_and_curvature_t::storage_type normal(32766,0,0,0);
    seed.Set(make_vec<size_t>(0,0,0),&normal);
    EXPECT_THROW(extrapolate(scope),std::invalid_argument);
}
