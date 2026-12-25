#include "../storage.h"
#include "../sweep.h"
#include "../shift.h"
#include <gtest/gtest.h>

TEST(VoxelValues, BufferRoundTripsAndMovesEverySupportedFormat) {
    static_assert(MAX_VOXEL_VALUE_SIZE>=sizeof(normal_and_curvature<int16_t>),"Buffer must fit normals");
    for(const auto format:{voxel_desc_t(bit_t{}),voxel_desc_t(voxel_uint8_t{}),
                          voxel_desc_t(voxel_uint32_t{}),voxel_desc_t(normal_and_curvature_t{}),voxel_desc_t(voxel_float32_t{}),voxel_desc_t(eigenvalues_t{})}) {
        chunked_voxel_storage input(0,0,0,1,16,16,16,4,format);
        voxel_value_buffer expected{};
        if(input.has_value_type(bit_t{})) { bool v=true;std::memcpy(expected.data(),&v,sizeof(v)); }
        else if(input.has_value_type(voxel_uint8_t{})) { uint8_t v=201;std::memcpy(expected.data(),&v,sizeof(v)); }
        else if(input.has_value_type(voxel_uint32_t{})) { uint32_t v=3;std::memcpy(expected.data(),&v,sizeof(v)); }
        else if(input.has_value_type(voxel_float32_t{})) { auto v=float_record<1>::occupied({0});std::memcpy(expected.data(),&v,sizeof(v)); }
        else if(input.has_value_type(eigenvalues_t{})) { auto v=float_record<3>::occupied({0,.25f,.5f});std::memcpy(expected.data(),&v,sizeof(v)); }
        else { normal_and_curvature<int16_t> v(-12345,23456,-30000,16383);std::memcpy(expected.data(),&v,sizeof(v)); }
        const auto seed=make_vec<size_t>(3,3,3);
        input.Set(seed,expected);
        voxel_value_buffer actual;actual.fill(255);
        input.Get(seed,actual);EXPECT_EQ(actual,expected);
        input.Get(make_vec<size_t>(15,15,15),actual);EXPECT_EQ(actual,voxel_value_buffer{});
        auto* chunk=input.get_chunk(make_vec<size_t>(0,0,0));
        chunk->Get(seed,actual);EXPECT_EQ(actual,expected);
        auto it=input.begin();it.value(actual);EXPECT_EQ(actual,expected);
        it.neighbour_value(make_vec<long>(0,0,-1),actual);EXPECT_EQ(actual,voxel_value_buffer{});
        std::unique_ptr<chunked_voxel_storage> shifted(shift{}(&input,2,-1,1));
        EXPECT_TRUE(shifted->has_value_type(format));
        EXPECT_EQ(shifted->count(),1);
        shifted->Get(make_vec<size_t>(5,2,4),actual);EXPECT_EQ(actual,expected);
        std::unique_ptr<chunked_voxel_storage> swept(sweep{}(&input,0,0,3));
        const size_t count=input.has_value_type(voxel_uint32_t{})?9:3;
        EXPECT_TRUE(swept->has_value_type(format));EXPECT_EQ(swept->count(),count);
        for(size_t z=3;z<3+count;++z) {
            swept->Get(make_vec<size_t>(3,3,z),actual);EXPECT_EQ(actual,expected);
        }
        input.Get(seed,actual);EXPECT_EQ(actual,expected);EXPECT_EQ(input.count(),1);
    }
}

TEST(VoxelValues, PrimitiveReadbackMaterializationAndUnalignedRawBuffers) {
    const auto p=make_vec<size_t>(1,1,2);
    voxel_value_buffer buffer;buffer.fill(255);
    constant_voxel_storage<voxel_uint32_t> constant(0,0,0,1,4,4,4,42);
    constant.Get(p,buffer);
    uint32_t value=0;std::memcpy(&value,buffer.data(),sizeof(value));EXPECT_EQ(value,42);
    for(size_t i=sizeof(value);i<buffer.size();++i) EXPECT_EQ(buffer[i],0);
    EXPECT_THROW(constant.Set(p,buffer),std::runtime_error);
    planar_voxel_storage<normal_and_curvature_t> planar(0,0,0,1,4,4,4,2,2);
    planar.Get(p,buffer);
    normal_and_curvature<int16_t> normal;std::memcpy(&normal,buffer.data(),sizeof(normal));
    EXPECT_EQ(normal,(normal_and_curvature<int16_t>(1,1,1,1)));
    planar.Get(make_vec<size_t>(1,1,3),buffer);EXPECT_EQ(buffer,voxel_value_buffer{});
    chunked_voxel_storage grid(0,0,0,1,8,8,8,4,voxel_uint32_t{});
    grid.create_constant(make_vec<size_t>(0,0,0),42);
    value=123456;std::memcpy(buffer.data(),&value,sizeof(value));grid.Set(p,buffer);
    grid.Get(p,buffer);uint32_t read=0;std::memcpy(&read,buffer.data(),sizeof(read));EXPECT_EQ(read,value);
    continuous_voxel_storage<voxel_uint32_t> explicit_chunk(0,0,0,1,4,4,4);
    std::array<uint8_t,sizeof(value)+1> unaligned{};
    std::memcpy(unaligned.data()+1,&value,sizeof(value));explicit_chunk.Set(p,unaligned.data()+1);
    unaligned.fill(0);explicit_chunk.Get(p,unaligned.data()+1);
    std::memcpy(&read,unaligned.data()+1,sizeof(read));EXPECT_EQ(read,value);
}

TEST(VoxelValues, OversizedDescriptorsFailBeforeBufferAccess) {
    struct oversized : continuous_voxel_storage<voxel_uint32_t> {
        oversized() : continuous_voxel_storage(0,0,0,1,4,4,4) {}
        voxel_desc_t value_type() const override {
            auto desc=voxel_uint32_t{};desc.bits=(MAX_VOXEL_VALUE_SIZE+1)*8;return desc;
        }
    } chunk;
    voxel_chunk& base=chunk;
    std::array<uint8_t,MAX_VOXEL_VALUE_SIZE> value{};
    EXPECT_THROW(base.Get(make_vec<size_t>(0,0,0),value),std::length_error);
    EXPECT_THROW(base.Set(make_vec<size_t>(0,0,0),value),std::length_error);
}

TEST(Sweep, SweepWithMax) {
	const double d = 1;
	auto a = new chunked_voxel_storage(0, 0, 0, d, 20, 20, 20, 10);
	a->Set(make_vec<size_t>(1U, 1U, 1U));
	auto b = new chunked_voxel_storage(0, 0, 0, d, 20, 20, 20, 10);
	b->Set(make_vec<size_t>(1U, 1U, 10U));

	{
		sweep s;
		s.until = b;
		ASSERT_EQ(s(a, 0, 0, 1)->count(), 10 - 1);
	}
	{
		sweep s;
		s.until = b;
		s.max_depth = 3;
		ASSERT_EQ(s(a, 0, 0, 1)->count(), 1 + 3);
	}
}
