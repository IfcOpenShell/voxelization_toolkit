#include "../voxec.h"
#include <gtest/gtest.h>

namespace {
struct length_probe : voxel_operation {
    std::vector<argument_spec> arg_names() const {
        return {{true,"dx","length"},{false,"limit","integer"},{false,"depth","length"}};
    }
    symbol_value invoke(const scope_map& scope) const { return function_arg_value_type(scope.get_length("dx")); }
};
TEST(LengthArguments, ExpansionPreservesPositionsAndNormalizesExplicitTypes) {
    voxel_operation_entry op(length_probe{});
    const auto& specs=op.arg_names();
    ASSERT_EQ(specs.size(),7);
    EXPECT_EQ(specs[0].name,"dx");EXPECT_EQ(specs[0].type,"integer|real");EXPECT_TRUE(specs[0].required);
    EXPECT_EQ(specs[1].name,"limit");EXPECT_EQ(specs[2].name,"depth");
    EXPECT_EQ(specs[3].name,"dxi");EXPECT_EQ(specs[3].type,"integer");EXPECT_FALSE(specs[3].required);
    EXPECT_EQ(specs[4].name,"dxf");EXPECT_EQ(specs[4].type,"real");EXPECT_EQ(specs[4].alias_for,"dx");
    scope_map scope;scope["VOXELSIZE"]=function_arg_value_type(.25);
    scope["dxi"]=function_arg_value_type(1);
    EXPECT_TRUE(op.argument_supplied(specs[0],scope));
    EXPECT_EQ(get_value_<int>(op.invoke(scope)),1);
    scope.erase("dxi");scope["dxf"]=function_arg_value_type(1);
    EXPECT_EQ(get_value_<int>(op.invoke(scope)),4);
    scope["dxf"]=function_arg_value_type(.3);
    EXPECT_EQ(get_value_<int>(op.invoke(scope)),2);
    scope.erase("dxf");scope["dx"]=function_arg_value_type(-1);
    EXPECT_EQ(get_value_<int>(op.invoke(scope)),-1);
    scope["dx"]=function_arg_value_type(-.5);
    EXPECT_EQ(get_value_<int>(op.invoke(scope)),-2);
    scope.erase("dx");scope["dxi"]=function_arg_value_type(1.5);
    EXPECT_THROW(op.invoke(scope),std::invalid_argument);
    scope["dxi"]=function_arg_value_type(1);scope["dxf"]=function_arg_value_type(1.);
    EXPECT_THROW(op.invoke(scope),std::invalid_argument);
    scope.erase("dxf");scope["dx"]=function_arg_value_type(1);
    EXPECT_THROW(op.invoke(scope),std::invalid_argument);
    scope.erase("dx");scope.erase("dxi");
    EXPECT_THROW(op.invoke(scope),std::invalid_argument);
    EXPECT_THROW(expand_length_arguments({{true,"dx","length"},{false,"dxi","integer"}}),std::logic_error);
}
TEST(LengthArguments, InterpreterSupportsExplicitUnitsAndRejectsConflicts) {
    scope_map context;context["VOXELSIZE"]=function_arg_value_type(.25);
    context["CHUNKSIZE"]=function_arg_value_type(4);context["THREADS"]=function_arg_value_type(1);
    auto execute=[&](const std::string& code) {
        auto first=code.begin(),last=code.end();
        voxelfile_parser<decltype(first)> parser;
        std::vector<statement_or_function_def> tree;
        EXPECT_TRUE(phrase_parse(first,last,parser,blank,tree));
        EXPECT_EQ(first,last);
        const auto& statement=boost::get<statement_type>(tree.at(0));
        voxel_operation_runner runner(statement);runner.silent=true;
        return std::unique_ptr<chunked_voxel_storage>(boost::get<chunked_voxel_storage*>(runner.run(statement,context)));
    };
    auto result=execute("p = set(xf=1, yf=1, zf=1)\n");
    EXPECT_TRUE(result->Get(make_vec<size_t>(8,8,8)));
    EXPECT_THROW(execute("p = set(x=1, xf=1, yf=1, zf=1)\n"),std::invalid_argument);
}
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
    static_assert(sizeof(normal_and_curvature<int16_t>)==8,"Normal records must contain four packed int16 components");
    normal_and_curvature_t format;
    chunked_voxel_storage input(0.,0.,0.,1.,8,8,8,4,format);
    normal_and_curvature<int16_t> a(-32766,0,0,0),b(32766,0,0,16383);
    input.Set(make_vec<size_t>(1,2,3),&a);input.Set(make_vec<size_t>(4,2,3),&b);
    scope_map scope;scope["input"]=&input;scope["equal"]=function_arg_value_type(.5);
    for(const char* field:{"curvature"}) {
        scope["field"]=function_arg_value_type(std::string(field));
        auto out=invoke("filter",scope);EXPECT_EQ(out->count(),1);
        normal_and_curvature<int16_t> value;out->Get(make_vec<size_t>(4,2,3),&value);EXPECT_EQ(value,b);
    }
    scope["equal"]=function_arg_value_type(-1);scope["field"]=function_arg_value_type(std::string("nx"));
    EXPECT_EQ(invoke("filter",scope)->count(),1);
    scope.erase("equal");EXPECT_THROW(invoke("filter",scope),std::invalid_argument);
    scope["equal"]=function_arg_value_type(0);scope["field"]=function_arg_value_type(std::string("invalid"));
    EXPECT_THROW(invoke("filter",scope),std::invalid_argument);
    for(const char* removed:{"linearity","planarity","scattering"}) {
        scope["field"]=function_arg_value_type(std::string(removed));
        EXPECT_THROW(invoke("filter",scope),std::invalid_argument);
    }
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
TEST(FilterNormal, SignAgnosticStrictPredicatePreservesRecords) {
    normal_and_curvature_t format;
    chunked_voxel_storage input(0.,0.,0.,1.,8,8,8,4,format);
    std::vector<normal_and_curvature<int16_t>> records{
        {32766,0,0,100},{-32766,0,0,200},{0,0,32766,300},
        {0,0,-32766,400},{28377,0,16383,500},{-28377,0,-16383,600},{0,0,0,32766}};
    for(size_t i=0;i<records.size();++i) {
        input.Set(make_vec<size_t>(i,2,3),&records[i]);
    }
    scope_map scope;scope["input"]=&input;
    scope["nx"]=function_arg_value_type(0.);scope["ny"]=function_arg_value_type(0.);
    scope["tol"]=function_arg_value_type(.5);
    for(const double nz:{1.,-1.,1e300,1e-300}) {
        scope["nz"]=function_arg_value_type(nz);
        auto out=invoke("filter_normal",scope);
        EXPECT_EQ(out->count(),2);
        EXPECT_EQ(out->value_bits(),64);
        for(size_t i=0;i<records.size();++i) {
            const auto p=make_vec<size_t>(i,2,3);
            EXPECT_EQ(out->Get(p),i<2);
            if(i<2) {normal_and_curvature<int16_t> value;out->Get(p,&value);EXPECT_EQ(value,records[i]);}
        }
    }
    scope["tol"]=function_arg_value_type(.5001);
    EXPECT_EQ(invoke("filter_normal",scope)->count(),4);
    scope["tol"]=function_arg_value_type(0.);
    EXPECT_EQ(invoke("filter_normal",scope)->count(),0);
    scope["tol"]=function_arg_value_type(1.);
    EXPECT_EQ(invoke("filter_normal",scope)->count(),4);
    scope["nx"]=function_arg_value_type(1.);scope["ny"]=function_arg_value_type(1.);scope["nz"]=function_arg_value_type(0.);
    scope["tol"]=function_arg_value_type(.71);
    EXPECT_EQ(invoke("filter_normal",scope)->count(),6);
    EXPECT_EQ(input.count(),records.size());
    std::unique_ptr<chunked_voxel_storage> empty(input.empty_copy());scope["input"]=empty.get();
    EXPECT_EQ(invoke("filter_normal",scope)->count(),0);
}
TEST(FilterNormal, RejectsInvalidTypesDirectionsAndThresholds) {
    normal_and_curvature_t format;
    chunked_voxel_storage input(0.,0.,0.,1.,8,8,8,4,format),bits(0.,0.,0.,1.,8,8,8,4);
    scope_map scope;scope["input"]=&input;
    scope["nx"]=function_arg_value_type(0.);scope["ny"]=function_arg_value_type(0.);
    scope["nz"]=function_arg_value_type(0.);scope["tol"]=function_arg_value_type(.1);
    EXPECT_THROW(invoke("filter_normal",scope),std::invalid_argument);
    for(double nz:{std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
        scope["nz"]=function_arg_value_type(nz);EXPECT_THROW(invoke("filter_normal",scope),std::invalid_argument);
    }
    scope["nz"]=function_arg_value_type(1.);
    for(double tol:{-.1,1.1,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
        scope["tol"]=function_arg_value_type(tol);EXPECT_THROW(invoke("filter_normal",scope),std::invalid_argument);
    }
    scope["tol"]=function_arg_value_type(.1);scope["input"]=&bits;
    EXPECT_THROW(invoke("filter_normal",scope),std::invalid_argument);
}
TEST(Exterior, AllCornerNamesEmptyInputAndSeedValidation) {
    chunked_voxel_storage grid(-8.,-8.,-8.,1.,8,8,8,4);
    scope_map scope;scope["input"]=&grid;
    EXPECT_EQ(invoke("exterior",scope)->count(),0);
    scope["test_bounds"]=function_arg_value_type(0);
    EXPECT_EQ(invoke("exterior",scope)->count(),512);
    for(size_t x=0;x<8;++x) for(size_t y=0;y<8;++y) grid.Set(make_vec<size_t>(x,y,4));
    for(const char* x:{"minx","maxx"}) for(const char* y:{"miny","maxy"}) for(const char* z:{"minz","maxz"}) {
        scope["seed"]=function_arg_value_type(std::string(x)+"_"+y+"_"+z);
        auto fill=invoke("exterior",scope);
        EXPECT_EQ(fill->count(),size_t(std::string(z)=="minz"?256:192));
    }
    for(const char* invalid:{"", "minx_miny", "minx_minz_miny", "minx_miny_mid_z", "MINX_MINY_MINZ"}) {
        scope["seed"]=function_arg_value_type(std::string(invalid));
        EXPECT_THROW(invoke("exterior",scope),std::invalid_argument);
    }
    scope["seed"]=function_arg_value_type(std::string("minx_miny_minz"));
    grid.Set(make_vec<size_t>(0,0,0));
    EXPECT_THROW(invoke("exterior",scope),std::runtime_error);
}
#ifndef WITH_OCCT
TEST(Exterior, OppositeCornerFillsAndMidplaneCoverFullDomain) {
    constexpr size_t NX=16,NY=16,NZ=16;
    chunked_voxel_storage grid(0.,0.,0.,1.,NX,NY,NZ,4);
    scope_map plane_scope;plane_scope["input"]=&grid;
    plane_scope["a"]=function_arg_value_type(0.);plane_scope["b"]=function_arg_value_type(0.);
    plane_scope["c"]=function_arg_value_type(1.);plane_scope["d"]=function_arg_value_type(-double(NZ)/2);
    auto plane=invoke("plane",plane_scope);
    scope_map scope;scope["input"]=plane.get();
    EXPECT_THROW(invoke("exterior",scope),std::runtime_error);
    scope["test_bounds"]=function_arg_value_type(0);
    scope["seed"]=function_arg_value_type(std::string("minx_miny_minz"));
    auto low=invoke("exterior",scope);
    scope["seed"]=function_arg_value_type(std::string("minx_miny_maxz"));
    auto high=invoke("exterior",scope);
    EXPECT_EQ(low->count(),NX*NY*(NZ/2));
    EXPECT_EQ(high->count(),NX*NY*(NZ/2-1));
    std::unique_ptr<chunked_voxel_storage> overlap(low->boolean_intersection(high.get()));
    EXPECT_EQ(overlap->count(),0);
    std::unique_ptr<chunked_voxel_storage> covered(plane->boolean_union(low.get()));
    covered->boolean_union_inplace(high.get());
    EXPECT_EQ(covered->count(),NX*NY*NZ);
    for(size_t x=0;x<NX;++x) for(size_t y=0;y<NY;++y) for(size_t z=0;z<NZ;++z)
        ASSERT_TRUE(covered->Get(make_vec(x,y,z)));
    scope.erase("seed");
    EXPECT_EQ(invoke("exterior",scope)->count(),low->count());
}
TEST(Plane, NativeMasksMatchIndependentCellAndCenterTests) {
    chunked_voxel_storage input(-4.,-8.,-12.,.5,8,8,8,4);
    const std::vector<std::array<double,4>> planes{{1,0,0,2.25},{0,1,0,6.25},
        {0,0,1,10.25},{1,0,0,2.},{1,-2,3,20.},{-1,2,-3,-20.},{1,0,0,100.}};
    for(const auto& plane:planes) for(const char* name:{"plane","halfspace"}) {
        scope_map scope;scope["input"]=&input;
        for(size_t a=0;a<4;++a) scope[std::string(1,"abcd"[a])]=function_arg_value_type(plane[a]);
        auto output=invoke(name,scope);
        EXPECT_EQ(output->value_bits(),1);
        size_t expected_count=0;
        for(size_t z=0;z<8;++z) for(size_t y=0;y<8;++y) for(size_t x=0;x<8;++x) {
            double cx,cy,cz;input.GetCenter(x,y,z,cx,cy,cz);
            bool expected;
            if(std::string(name)=="halfspace") expected=plane[0]*cx+plane[1]*cy+plane[2]*cz+plane[3]<=0;
            else {
                double minimum=std::numeric_limits<double>::infinity(),maximum=-minimum;
                for(int dx:{-1,1}) for(int dy:{-1,1}) for(int dz:{-1,1}) {
                    const double v=plane[0]*(cx+dx*.25)+plane[1]*(cy+dy*.25)+plane[2]*(cz+dz*.25)+plane[3];
                    minimum=std::min(minimum,v);maximum=std::max(maximum,v);
                }
                const bool minimum_attained=plane[0]>=0 && plane[1]>=0 && plane[2]>=0;
                const bool maximum_attained=plane[0]<=0 && plane[1]<=0 && plane[2]<=0;
                expected=(minimum<0 || (minimum==0 && minimum_attained))
                    && (maximum>0 || (maximum==0 && maximum_attained));
            }
            EXPECT_EQ(output->Get(make_vec<size_t>(x,y,z)),expected) << name << ": " << x << "," << y << "," << z;
            expected_count+=expected;
        }
        EXPECT_EQ(output->count(),expected_count);
    }
    EXPECT_EQ(input.count(),0);
}
TEST(Plane, NativeMaskCoefficientValidation) {
    chunked_voxel_storage input(0.,0.,0.,1.,8,8,8,4);
    scope_map scope;scope["input"]=&input;
    for(const auto* key:{"a","b","c","d"}) scope[key]=function_arg_value_type(0.);
    for(const char* name:{"plane","halfspace"}) {
        EXPECT_THROW(invoke(name,scope),std::invalid_argument);
        scope["a"]=function_arg_value_type(1.);scope["d"]=function_arg_value_type(std::numeric_limits<double>::infinity());
        EXPECT_THROW(invoke(name,scope),std::invalid_argument);
        scope["a"]=function_arg_value_type(0.);scope["d"]=function_arg_value_type(0.);
    }
}
#endif
}
