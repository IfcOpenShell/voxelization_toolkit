#include "../voxec.h"
#include <gtest/gtest.h>

namespace {
std::unique_ptr<chunked_voxel_storage> invoke(const char* name,const scope_map& scope) {
    std::unique_ptr<voxel_operation_entry> op(voxel_operation_map::create(name));
    return std::unique_ptr<chunked_voxel_storage>(boost::get<chunked_voxel_storage*>(op->invoke(scope)));
}
TEST(Project, AllAxesAndDirections) {
    chunked_voxel_storage input(-8.,-8.,-8.,1.,16,16,16,4);
    input.Set(make_vec<size_t>(2,3,4));
    input.Set(make_vec<size_t>(7,8,9));
    input.Set(make_vec<size_t>(2,3,9));
    for(size_t axis=0;axis<3;++axis) for(int direction:{-1,1}) {
        scope_map scope;
        scope["input"]=&input;
        scope["axis"]=function_arg_value_type(std::string(1,"XYZ"[axis]));
        scope["direction"]=function_arg_value_type(direction);
        auto output=invoke("project",scope);
        const auto plane=input.bounds()[direction>0?1:0].get(axis);
        EXPECT_EQ(output->bounds()[0].get(axis),plane);
        EXPECT_EQ(output->bounds()[1].get(axis),plane);
        EXPECT_EQ(output->count(),axis==2?2:3);
        for(const auto& p:input) { auto q=p;q.get(axis)=plane;EXPECT_TRUE(output->Get(q)); }
    }
    EXPECT_EQ(input.count(),3);
}
TEST(Project, EmptyAndValidation) {
    chunked_voxel_storage input(0.,0.,0.,1.,8,8,8,4);
    scope_map scope;scope["input"]=&input;
    scope["axis"]=function_arg_value_type(std::string("z"));scope["direction"]=function_arg_value_type(-1);
    EXPECT_EQ(invoke("project",scope)->count(),0);
    scope["direction"]=function_arg_value_type(0);
    EXPECT_THROW(invoke("project",scope),std::invalid_argument);
    scope["direction"]=function_arg_value_type(1);scope["axis"]=function_arg_value_type(std::string("XY"));
    EXPECT_THROW(invoke("project",scope),std::invalid_argument);
}
TEST(Filter, ScalarFormatsAndStrictCombinedPredicates) {
    for(auto format:{voxel_desc_t(bit_t{}),voxel_desc_t(voxel_uint8_t{}),voxel_desc_t(voxel_uint32_t{})}) {
        chunked_voxel_storage input(0.,0.,0.,1.,8,8,8,4,format);
        for(uint32_t x=1;x<=3;++x) {
            auto p=make_vec<size_t>(x,2,3);
            if(input.value_bits()==1) input.Set(p);
            else if(input.value_bits()==8) {uint8_t v=uint8_t(x);input.Set(p,&v);}
            else input.Set(p,&x);
        }
        scope_map scope;scope["input"]=&input;
        scope["equal"]=function_arg_value_type(1);
        auto equal=invoke("filter",scope);
        EXPECT_EQ(equal->count(),input.value_bits()==1?3:1);
        EXPECT_EQ(equal->value_bits(),input.value_bits());
        scope.erase("equal");scope["more"]=function_arg_value_type(1.0);scope["less"]=function_arg_value_type(3);
        auto range=invoke("filter",scope);
        EXPECT_EQ(range->count(),input.value_bits()==1?0:1);
        if(input.value_bits()==32) {uint32_t v=0;range->Get(make_vec<size_t>(2,2,3),&v);EXPECT_EQ(v,2);}
        EXPECT_EQ(input.count(),3);
    }
}
TEST(Filter, DecodedNormalFieldsAndValidation) {
    normal_and_curvature_t format;
    chunked_voxel_storage input(0.,0.,0.,1.,8,8,8,4,format);
    normal_and_curvature<int16_t> a(-32766,0,0,0),b(32766,0,0,16383);
    b.nxyz_curv[4]=16383;b.nxyz_curv[5]=16383;b.nxyz_curv[6]=16383;
    input.Set(make_vec<size_t>(1,2,3),&a);input.Set(make_vec<size_t>(4,2,3),&b);
    scope_map scope;scope["input"]=&input;scope["equal"]=function_arg_value_type(.5);
    for(const char* field:{"curvature","linearity","planarity","scattering"}) {
        scope["field"]=function_arg_value_type(std::string(field));
        auto out=invoke("filter",scope);EXPECT_EQ(out->count(),1);
        normal_and_curvature<int16_t> value;out->Get(make_vec<size_t>(4,2,3),&value);EXPECT_EQ(value,b);
    }
    scope["equal"]=function_arg_value_type(-1);scope["field"]=function_arg_value_type(std::string("nx"));
    EXPECT_EQ(invoke("filter",scope)->count(),1);
    scope.erase("equal");EXPECT_THROW(invoke("filter",scope),std::invalid_argument);
    scope["equal"]=function_arg_value_type(0);scope["field"]=function_arg_value_type(std::string("invalid"));
    EXPECT_THROW(invoke("filter",scope),std::invalid_argument);
}
TEST(Filter, UnsignedRangeEmptyAndNonfiniteThresholds) {
    voxel_uint32_t format;
    chunked_voxel_storage input(0.,0.,0.,1.,8,8,8,4,format);
    const auto position=make_vec<size_t>(1,2,3);
    uint32_t maximum=std::numeric_limits<uint32_t>::max();input.Set(position,&maximum);
    scope_map scope;scope["input"]=&input;scope["equal"]=function_arg_value_type(double(maximum));
    auto output=invoke("filter",scope);
    ASSERT_EQ(output->count(),1);
    uint32_t value=0;output->Get(position,&value);EXPECT_EQ(value,maximum);
    scope["equal"]=function_arg_value_type(0);EXPECT_EQ(invoke("filter",scope)->count(),0);
    scope["equal"]=function_arg_value_type(std::numeric_limits<double>::infinity());
    EXPECT_THROW(invoke("filter",scope),std::invalid_argument);
    scope["equal"]=function_arg_value_type(std::numeric_limits<double>::quiet_NaN());
    EXPECT_THROW(invoke("filter",scope),std::invalid_argument);
    std::unique_ptr<chunked_voxel_storage> empty(input.empty_copy());scope["input"]=empty.get();
    scope["equal"]=function_arg_value_type(1);EXPECT_EQ(invoke("filter",scope)->count(),0);
}
}
