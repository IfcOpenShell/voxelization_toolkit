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
