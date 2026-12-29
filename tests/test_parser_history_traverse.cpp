#include "../voxec.h"
#include <gtest/gtest.h>

namespace {
using grid_ptr=std::unique_ptr<chunked_voxel_storage>;
grid_ptr traverse(scope_map scope) {
    scope["mode"]=function_arg_value_type(std::string("history"));
    std::unique_ptr<voxel_operation_entry> op(voxel_operation_map::create("traverse"));
    return grid_ptr(get_value_<chunked_voxel_storage*>(op->invoke(scope)));
}
}

TEST(HistoryTraverse, BlocksReversalUntilHistoryExpiresAndPreservesValues) {
    chunked_voxel_storage domain(0.,0.,0.,1.,8,8,8,4,voxel_uint32_t{});
    chunked_voxel_storage seed(0.,0.,0.,1.,8,8,8,4);
    const auto start=make_vec<size_t>(2,2,2),end=make_vec<size_t>(4,2,2);
    uint32_t value=123;
    for (const auto& p:std::vector<vec_n<3,size_t>>{start,make_vec<size_t>(2,2,3),
            make_vec<size_t>(3,2,3),make_vec<size_t>(4,2,3),end}) domain.Set(p,&value);
    seed.Set(start);
    scope_map scope;
    scope["input"]=&domain; scope["seed"]=&seed;
    scope["history"]=function_arg_value_type(3);
    auto blocked=traverse(scope);
    EXPECT_EQ(blocked->count(),4); EXPECT_FALSE(blocked->Get(end));
    uint32_t actual=0;
    blocked->Get(start,&actual); EXPECT_EQ(actual,123);
    for(int history:{0,1,2}) {
        scope["history"]=function_arg_value_type(history);
        auto allowed=traverse(scope);
        EXPECT_EQ(allowed->count(),5); EXPECT_TRUE(allowed->Get(end));
    }
    scope["depth"]=function_arg_value_type(1);
    EXPECT_EQ(traverse(scope)->count(),2);
    EXPECT_EQ(domain.count(),5);
}

TEST(HistoryTraverse, ExtremeSeedAxisAndValidation) {
    chunked_voxel_storage domain(0.,0.,0.,.1,8,8,8,4);
    for(size_t x=0;x<8;++x) domain.Set(make_vec<size_t>(x,0,0));
    scope_map scope;
    scope["input"]=&domain;
    scope["seed"]=function_arg_value_type(std::string("maxx"));
    scope["axis"]=function_arg_value_type(std::string("X"));
    scope["history"]=function_arg_value_type(1000);
    EXPECT_EQ(traverse(scope)->count(),8);
    scope["seed"]=function_arg_value_type(std::string("minx"));
    EXPECT_EQ(traverse(scope)->count(),8);
    scope["history"]=function_arg_value_type(-1);
    EXPECT_THROW(traverse(scope),std::invalid_argument);
    scope["history"]=function_arg_value_type(3);
    scope["connectedness"]=function_arg_value_type(18);
    EXPECT_THROW(traverse(scope),std::invalid_argument);
    scope["connectedness"]=function_arg_value_type(26);
    scope["axis"]=function_arg_value_type(std::string("W"));
    EXPECT_THROW(traverse(scope),std::invalid_argument);
    scope["axis"]=function_arg_value_type(std::string("Z"));
    chunked_voxel_storage wrong_size(0.,0.,0.,.2,8,8,8,4);
    scope["seed"]=&wrong_size;
    EXPECT_THROW(traverse(scope),std::invalid_argument);
    chunked_voxel_storage empty(0.,0.,0.,.1,8,8,8,4);
    scope["input"]=&empty; scope["seed"]=function_arg_value_type(std::string("minx"));
    EXPECT_EQ(traverse(scope)->count(),0);
}

TEST(HistoryTraverse, RejectedVoxelStaysExcludedWhenAnotherBranchArrives) {
    chunked_voxel_storage domain(0.,0.,0.,1.,8,8,8,4),seed(0.,0.,0.,1.,8,8,8,4);
    const auto start=make_vec<size_t>(2,2,2),target=make_vec<size_t>(4,2,2);
    for (const auto& p:std::vector<vec_n<3,size_t>>{start,make_vec<size_t>(2,2,3),
            make_vec<size_t>(3,2,3),make_vec<size_t>(4,2,3),target,
            make_vec<size_t>(2,3,2),make_vec<size_t>(2,4,2),make_vec<size_t>(3,4,2),
            make_vec<size_t>(4,4,2),make_vec<size_t>(4,3,2)}) domain.Set(p);
    seed.Set(start);
    scope_map scope;scope["input"]=&domain;scope["seed"]=&seed;
    scope["history"]=function_arg_value_type(3);
    scope["monotonic"]=function_arg_value_type(std::string("Z"));
    // The short upper branch rejects the downward step first. A longer,
    // horizontal-only branch would otherwise accept exactly that same voxel.
    auto persistent=traverse(scope);
    EXPECT_EQ(persistent->count(),9);EXPECT_FALSE(persistent->Get(target));
    scope["mark_rejected"]=function_arg_value_type(0);
    auto previous=traverse(scope);
    EXPECT_EQ(previous->count(),10);EXPECT_TRUE(previous->Get(target));
    EXPECT_EQ(domain.count(),10);
}

TEST(HistoryTraverse, MonotonicAxesMaintainIndependentHistories) {
    const std::string names[]={"X","Y","Z","all"};
    for(size_t axis=0;axis<3;++axis) {
        chunked_voxel_storage domain(0.,0.,0.,1.,8,8,8,4),seed(0.,0.,0.,1.,8,8,8,4);
        auto p=make_vec<size_t>(2,2,2);domain.Set(p);seed.Set(p);
        ++p.get(axis);domain.Set(p);
        ++p.get((axis+1)%3);domain.Set(p);
        ++p.get((axis+1)%3);domain.Set(p);
        --p.get(axis);domain.Set(p);
        scope_map scope;scope["input"]=&domain;scope["seed"]=&seed;
        scope["history"]=function_arg_value_type(3);
        for(size_t mode=0;mode<4;++mode) {
            scope["monotonic"]=function_arg_value_type(names[mode]);
            auto output=traverse(scope);
            EXPECT_EQ(output->Get(p),mode!=axis && mode!=3) << names[mode]<<" axis="<<axis;
        }
        // Two intervening steps expire the first movement even if the other
        // axis was also monitored and moved during those same steps.
        scope["history"]=function_arg_value_type(2);
        EXPECT_EQ(traverse(scope)->count(),5);
    }
}

TEST(HistoryTraverse, DiagonalMustRespectEverySelectedAxis) {
    chunked_voxel_storage domain(0.,0.,0.,1.,8,8,8,4),seed(0.,0.,0.,1.,8,8,8,4);
    for(const auto& p:std::vector<vec_n<3,size_t>>{make_vec<size_t>(1,1,1),make_vec<size_t>(2,1,1),
            make_vec<size_t>(3,2,1),make_vec<size_t>(2,3,1)}) domain.Set(p);
    seed.Set(make_vec<size_t>(1,1,1));
    scope_map scope;scope["input"]=&domain;scope["seed"]=&seed;
    scope["history"]=function_arg_value_type(3);scope["connectedness"]=function_arg_value_type(26);
    scope["monotonic"]=function_arg_value_type(std::string("Y"));
    EXPECT_EQ(traverse(scope)->count(),4);
    scope["monotonic"]=function_arg_value_type(std::string("all"));
    auto output=traverse(scope);
    EXPECT_EQ(output->count(),3);EXPECT_FALSE(output->Get(make_vec<size_t>(2,3,1)));
}

TEST(HistoryTraverse, SameOperationWalksSetSurfaceOrInvertedAir) {
    chunked_voxel_storage surface(0.,0.,0.,1.,8,8,8,4);
    const auto wall=make_vec<size_t>(3,3,3);surface.Set(wall);
    scope_map scope;scope["input"]=&surface;
    scope["seed"]=function_arg_value_type(std::string("minx"));
    scope["history"]=function_arg_value_type(0);
    scope["monotonic"]=function_arg_value_type(std::string("all"));
    auto wall_walk=traverse(scope);EXPECT_EQ(wall_walk->count(),1);EXPECT_TRUE(wall_walk->Get(wall));
    grid_ptr air(surface.inverted());scope["input"]=air.get();
    auto air_walk=traverse(scope);EXPECT_EQ(air_walk->count(),511);EXPECT_FALSE(air_walk->Get(wall));
    scope["mark_rejected"]=function_arg_value_type(2);
    EXPECT_THROW(traverse(scope),std::invalid_argument);
    scope["mark_rejected"]=function_arg_value_type(1);
    scope["monotonic"]=function_arg_value_type(std::string("XY"));
    EXPECT_THROW(traverse(scope),std::invalid_argument);
    scope["monotonic"]=function_arg_value_type(std::string("X"));
    scope["axis"]=function_arg_value_type(std::string("Y"));
    EXPECT_THROW(traverse(scope),std::invalid_argument);
}
