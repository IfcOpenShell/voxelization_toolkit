#ifndef VOXEL_CHUNK_H
#define VOXEL_CHUNK_H

#include "util.h"
#include "dim3.h"
#include "factory.h"
#include "storage_arena.h"
#include "voxel_descriptor.h"

#include <set>
#include <algorithm>
#include <cmath>
#include <array>
#include <tuple>
#include <vector>
#include <bitset>
#include <limits>
#include <cstring>
#include <fstream>
#include <iostream>

#define BEGIN_LOOP(i0, i1, j0, j1, k0, k1) {\
	vec_n<3, typename std::remove_reference<decltype(i0)>::type> ijk;\
	for (ijk.get(0) = i0; ijk.get(0) < i1; ++ijk.get(0)) {\
		for (ijk.get(1) = j0; ijk.get(1) < j1; ++ijk.get(1)) {\
			for (ijk.get(2) = k0; ijk.get(2) < k1; ++ijk.get(2)) {

#define BEGIN_LOOP_I(i0, i1, j0, j1, k0, k1) {\
	vec_n<3, typename std::remove_reference<decltype(i0)>::type> ijk;\
	for (ijk.get(0) = i0; ijk.get(0) <= i1; ++ijk.get(0)) {\
		for (ijk.get(1) = j0; ijk.get(1) <= j1; ++ijk.get(1)) {\
			for (ijk.get(2) = k0; ijk.get(2) <= k1; ++ijk.get(2)) {

#define BEGIN_LOOP2(v0, v1) BEGIN_LOOP(v0.template get<0>(), v1.template get<0>(), v0.template get<1>(), v1.template get<1>(), v0.template get<2>(), v1.template get<2>())

#define BEGIN_LOOP_I2(v0, v1) BEGIN_LOOP_I(v0.template get<0>(), v1.template get<0>(), v0.template get<1>(), v1.template get<1>(), v0.template get<2>(), v1.template get<2>())

#define BEGIN_LOOP_ZERO_2(v1) BEGIN_LOOP2(make_vec<decltype(v1)::element_type>((decltype(v1)::element_type)0, (decltype(v1)::element_type)0, (decltype(v1)::element_type)0), v1)

#define END_LOOP }}}}

struct bit_t : public voxel_desc_t {
	typedef bool value_type;
	typedef bool value_type_non_ref;
	typedef uint8_t storage_type;
	static const int min_value = 0;
	static const int max_value = 1;
	static const size_t size_in_bits = 1;

	bit_t() : voxel_desc_t(typeid(bit_t),"bit",size_in_bits) {}
};

struct voxel_uint8_t : public voxel_desc_t {
	typedef const uint8_t& value_type;
	typedef uint8_t value_type_non_ref;
	typedef uint8_t storage_type;
	static const int min_value = 0;
	static const int max_value = 255;
	static const size_t size_in_bits = 8;

	voxel_uint8_t() : voxel_desc_t(typeid(voxel_uint8_t),"uint8",size_in_bits) {}
};

struct voxel_uint32_t : public voxel_desc_t {
	typedef const uint32_t& value_type;
	typedef uint32_t value_type_non_ref;
	typedef uint32_t storage_type;
	static const int min_value = 0;
	static const int max_value = std::numeric_limits<uint32_t>::max();
	static const size_t size_in_bits = 32;

	voxel_uint32_t() : voxel_desc_t(typeid(voxel_uint32_t),"uint32",size_in_bits) {}
};

template <typename T>
struct normal_and_curvature {
	std::array<T, 4> nxyz_curv;

	normal_and_curvature() {
		nxyz_curv.fill(0);
	}

	normal_and_curvature(int i) {
		nxyz_curv.fill(T(i));
	}

	normal_and_curvature(T a, T b, T c, T d) {
		nxyz_curv = { a,b,c,d };
	}

	normal_and_curvature& operator=(const normal_and_curvature<T>&) = default;

	normal_and_curvature& operator=(int i) {
		nxyz_curv.fill(T(i));
		return *this;
	};

	normal_and_curvature& operator&=(const normal_and_curvature&) {
		throw std::runtime_error("Not supported");
	};

	normal_and_curvature operator&(const normal_and_curvature&) const {
		throw std::runtime_error("Not supported");
	};

	normal_and_curvature& operator|=(const normal_and_curvature&) {
		throw std::runtime_error("Not supported");
	};

	bool operator==(const normal_and_curvature& other) const {
		return nxyz_curv == other.nxyz_curv;
	};

	bool operator!=(const normal_and_curvature& other) const {
		return !operator==(other);
	};

	normal_and_curvature& operator~() const {
		throw std::runtime_error("Not supported");
	};

	explicit operator bool() const {
		return nxyz_curv[0] != T(0) || nxyz_curv[1] != T(0) || nxyz_curv[2] != T(0) || nxyz_curv[3] != T(0);
	};

	bool operator!() const {
		return !this->operator bool();
	};

	template <typename U>
	normal_and_curvature<U> convert() const {
		const bool remap = std::is_integral<T>::value && !std::is_integral<U>::value;
        normal_and_curvature<U> result;
        for (size_t i=0;i<nxyz_curv.size();++i)
            result.nxyz_curv[i] = remap ? U(nxyz_curv[i]) / (std::numeric_limits<T>::max()-1) : U(nxyz_curv[i]);
        return result;
	}

	double curvature() const {
		return nxyz_curv[3];
	}

	vec_n<3, T> normal() const {
		return make_vec<T>(nxyz_curv[0], nxyz_curv[1], nxyz_curv[2]);
	}
};

// All-positive-zero is empty. A negative zero in component 0 represents an
// occupied all-zero record, preserving exact zero results without extra bytes.
template<size_t N> struct float_record {
    std::array<float,N> components{};
    float_record() = default;
    float_record(int value) { components.fill(float(value)); }
    static float_record occupied(std::array<float,N> values) {
        float_record result; result.components=values;
        if(std::all_of(values.begin(),values.end(),[](float v){return v==0;}))
            result.components[0]=-0.f;
        return result;
    }
    explicit operator bool() const {
        for(float v:components) if(v!=0 || std::signbit(v)) return true;
        return false;
    }
    bool operator!() const { return !bool(*this); }
    bool operator==(const float_record& other) const {
        return std::memcmp(components.data(),other.components.data(),sizeof(components))==0;
    }
    bool operator!=(const float_record& other) const { return !(*this==other); }
    float_record& operator&=(const float_record& other) {
        if(!other) *this=float_record{};
        return *this;
    }
    float_record& operator|=(const float_record& other) {
        if(other) *this=other;
        return *this;
    }
    float_record operator~() const { return float_record(bool(*this)?0:1); }
};

struct voxel_float32_t : voxel_desc_t {
    using storage_type=float_record<1>;
    using value_type_non_ref=storage_type;
    using value_type=const storage_type&;
    static constexpr size_t size_in_bits=32;
    voxel_float32_t():voxel_desc_t(typeid(voxel_float32_t),"float32",size_in_bits) {}
};

struct eigenvalues_t : voxel_desc_t {
    using storage_type=float_record<3>;
    using value_type_non_ref=storage_type;
    using value_type=const storage_type&;
    static constexpr size_t size_in_bits=96;
    eigenvalues_t():voxel_desc_t(typeid(eigenvalues_t),"eigenvalues",size_in_bits) {}
};
static_assert(sizeof(float_record<1>)==4 && sizeof(float_record<3>)==12);
static_assert(MAX_VOXEL_VALUE_SIZE>=sizeof(eigenvalues_t::storage_type),
    "MAX_VOXEL_VALUE_SIZE must fit eigenvalues");

struct normal_and_curvature_t : public voxel_desc_t {
	typedef const normal_and_curvature<int16_t>& value_type;
	typedef normal_and_curvature<int16_t> value_type_non_ref;
	typedef normal_and_curvature<int16_t> storage_type;
	static const int min_value = 0;
	static const int max_value = std::numeric_limits<uint32_t>::max();
	static const size_t size_in_bits = sizeof(normal_and_curvature<int16_t>) * 8;

	normal_and_curvature_t() : voxel_desc_t(typeid(normal_and_curvature_t),"normal_curvature",size_in_bits) {}
};

static_assert(MAX_VOXEL_VALUE_SIZE >= sizeof(normal_and_curvature_t::storage_type),
    "MAX_VOXEL_VALUE_SIZE must fit all supported voxel values");

enum file_part {
	file_part_meta,
	file_part_index,
	file_part_contents,
	file_part_primitives
};

enum chunk_implementations {
	CK_EMPTY, CK_EXPLICIT, CK_PLANAR, CK_CONSTANT
};

class voxel_chunk {
protected:
	mutable std::array< vec_n<3, size_t>, 2 > bounds_;

public:
	voxel_chunk() {
		const size_t mi = std::numeric_limits<size_t>::min();
		const size_t ma = std::numeric_limits<size_t>::max();
		bounds_[0] = make_vec(ma, ma, ma);
		bounds_[1] = make_vec(mi, mi, mi);
	}

	virtual voxel_desc_t value_type() const = 0;
    bool has_value_type(const voxel_desc_t& desc) const { return value_type()==desc; }
    int value_bits() const { return static_cast<int>(value_type().get_size_in_bits()); }

	virtual ~voxel_chunk() {}

	// virtual size_t size() const = 0;
	// virtual const char* const data() const = 0;

	virtual void write(file_part, std::ostream&) = 0;

	virtual void Get(const vec_n<3, size_t>& pos, void*) const = 0;
	virtual bool Get(const vec_n<3, size_t>& pos) const = 0;
	virtual void Set(const vec_n<3, size_t>& pos) = 0;
	virtual void Set(const vec_n<3, size_t>& pos, void*) = 0;
    void Get(const vec_n<3,size_t>& pos,voxel_value_buffer& value) const {
        value_type().validate_value_buffer();
        value.fill(0);
        Get(pos,value.data());
    }
    void Set(const vec_n<3,size_t>& pos,const voxel_value_buffer& value) {
        value_type().validate_value_buffer();
        auto copy=value;
        Set(pos,copy.data());
    }

	virtual bool GetVoxelX(double& x, size_t& i) const = 0;
	virtual bool GetVoxelY(double& y, size_t& j) const = 0;
	virtual bool GetVoxelZ(double& z, size_t& k) const = 0;

	virtual bool GetCenter(size_t i, size_t j, size_t k, double& x, double& y, double& z) = 0;

	virtual size_t GetNbX() const = 0;
	virtual size_t GetNbY() const = 0;
	virtual size_t GetNbZ() const = 0;
	vec_n<3, size_t> extents() const {
		return make_vec(GetNbX(), GetNbY(), GetNbZ());
	}

	virtual voxel_chunk* inverted(void* location = nullptr) const = 0;

	virtual voxel_chunk* boolean_union(const voxel_chunk* other) = 0;
	virtual voxel_chunk* boolean_subtraction(const voxel_chunk* other) = 0;
	virtual voxel_chunk* boolean_intersection(const voxel_chunk* other) = 0;

	virtual void boolean_union_inplace(const voxel_chunk* other) = 0;
	virtual void boolean_subtraction_inplace(const voxel_chunk* other) = 0;
	virtual void boolean_intersection_inplace(const voxel_chunk* other) = 0;

	virtual bool is_explicit() { return true; }
	virtual bool is_constant() { return false; }

	virtual voxel_chunk* make_explicit(void* location = nullptr) const = 0;
	virtual voxel_chunk* empty_copy() const = 0;
	virtual voxel_chunk* empty_copy_as(voxel_desc_t* fmt) const = 0;
	virtual voxel_chunk* copy(void* location = nullptr) const = 0;
	virtual voxel_chunk* copy_as(voxel_desc_t* fmt, void* location = nullptr) const = 0;

	virtual size_t ray_intersect_n(const vec_n<3, size_t>& pos, const vec_n<3, size_t>& dir) {
		// @todo implement more efficiently for subtypes
		vec_n<3, size_t> p = pos;
		auto& e = bounds();
		size_t n = 0;
		while (true) {
			if (Get(p)) {
				n += 1;
			}
			p += dir;
			if ((p > e[1]).any()) {
				break;
			}
			if ((p < e[0]).any()) {
				break;
			}
		}
		return n;
	}

	virtual long long unsigned int count() const = 0;

	virtual const std::array< vec_n<3, size_t>, 2 >& bounds() const {
		return bounds_;
	}

	virtual const std::array< vec_n<3, size_t>, 2 >& original_bounds() const {
		return bounds();
	}

	virtual uint32_t encode() const {
		throw std::runtime_error("Cannot encode this voxel block");
	}

	virtual void release(voxel_chunk* c) {
		// empty on purpose
	}
};

class regular_voxel_chunk : public voxel_chunk {
protected:
	double ox_, oy_, oz_, lx_, ly_, lz_;
	double d_;
	size_t dimx_, dimy_, dimz_;

	vec_n<3, double> origin_;

public:
	regular_voxel_chunk(double ox, double oy, double oz, double d, size_t dimx, size_t dimy, size_t dimz)
		: ox_(ox)
		, oy_(oy)
		, oz_(oz)
		, lx_(dimx * d)
		, ly_(dimy * d)
		, lz_(dimz * d)
		, d_(d)
		, dimx_(dimx)
		, dimy_(dimy)
		, dimz_(dimz)
		, origin_(ox_, oy_, oz_)
	{}

	bool GetVoxelX(double& x, size_t& i) const {
		i = (size_t)std::floor((x - ox_) / d_);
		return true;
	}

	bool GetVoxelY(double& y, size_t& j) const {
		j = (size_t)std::floor((y - oy_) / d_);
		return true;
	}

	bool GetVoxelZ(double& z, size_t& k) const {
		k = (size_t)std::floor((z - oz_) / d_);
		return true;
	}

	bool GetCenter(size_t i, size_t j, size_t k, double& x, double& y, double& z) {
		x = ox_ + i * d_ + d_ / 2.;
		y = oy_ + j * d_ + d_ / 2.;
		z = oz_ + k * d_ + d_ / 2.;
		return true;
	}

	size_t GetNbX() const { return dimx_; }
	size_t GetNbY() const { return dimy_; }
	size_t GetNbZ() const { return dimz_; }

	double voxel_size() const { return d_; }

	const vec_n<3, double>& origin() const { return origin_; }


	virtual ~regular_voxel_chunk() {}
};

template<typename U>
bool RefOrBoolImpl(std::true_type, const U& u, size_t r) {
	return !!(u & (1 << r));
}

template<typename U>
const U& RefOrBoolImpl(std::false_type, const U& u, size_t r) {
	return u;
}

namespace {
	size_t size_in_bytes(size_t n, size_t in_bits) {
		if (in_bits >= 8U) {
			return n * in_bits / 8U;
		} else {
			return integer_ceil_div(n, 8U / in_bits);
		}
	}

	template <typename T>
	size_t voxel_element_count(const T&) {
		return 1;
	}

	template <>
	size_t voxel_element_count(const uint8_t& v) {
		return std::bitset<8>(v).count();
	}
}

template <typename T>
class continuous_voxel_storage : public regular_voxel_chunk {
private:
	size_t dimz_bytes_;
	typename T::storage_type* data_;
	arena_vector<typename T::storage_type> owned_data_;
	long long unsigned int count_;
	bool mapped_;

	void calculate_count_() {
		count_ = 0;
		if constexpr (T::size_in_bits >= 8U) {
			BEGIN_LOOP(size_t(0), dimx_, 0U, dimy_, 0U, dimz_)
				if (Get(ijk)) {
					count_ += 1;
				}
			END_LOOP;
		} else {
			for (size_t i = 0; i < size(); ++i) {
				count_ += voxel_element_count(data_[i]);
			}
		}
	}

	void calculate_bounds_() {
		const size_t mi = std::numeric_limits<size_t>::min();
		const size_t ma = std::numeric_limits<size_t>::max();
		bounds_[0] = make_vec(ma, ma, ma);
		bounds_[1] = make_vec(mi, mi, mi);

		BEGIN_LOOP(size_t(0), dimx_, 0U, dimy_, 0U, dimz_)
			if (Get(ijk)) {
				bounds_[0].inplace_minimum(ijk);
				bounds_[1].inplace_maximum(ijk);
			}
		END_LOOP;

	}
public:
    using regular_voxel_chunk::Get;
    using regular_voxel_chunk::Set;
	virtual voxel_desc_t value_type() const { return T{}; }

	continuous_voxel_storage(double ox, double oy, double oz, double d, size_t dimx, size_t dimy, size_t dimz, void* location=nullptr)
		: regular_voxel_chunk(ox, oy, oz, d, dimx, dimy, dimz)
		, dimz_bytes_(size_in_bytes(dimz, T::size_in_bits))
		, count_(0)
	{
		if (location != nullptr) {
			data_ = new (location) typename T::storage_type[dimx_*dimy_*((T::size_in_bits == 1) ? dimz_bytes_ : dimz_)];
			mapped_ = true;

			// @todo: store these also in the mmap
			calculate_count_();
			calculate_bounds_();
		} else {
			owned_data_.resize(dimx_*dimy_*((T::size_in_bits == 1) ? dimz_bytes_ : dimz_));
			data_ = owned_data_.data();
			// Not entirely understood, but this was necessary to initialize the normal_and_curvature data to zeros
			memset(data_, 0, size() * ((T::size_in_bits == 1) ? 1 : sizeof(typename T::storage_type)));
			mapped_ = owned_data_.get_allocator().arena->mapped();
		}
	}

	void unmap() {
		arena_vector<typename T::storage_type> heap_data(
			arena_allocator<typename T::storage_type>(std::make_shared<storage_arena>("", 1)));
		const auto n = dimx_*dimy_*((T::size_in_bits == 1) ? dimz_bytes_ : dimz_);
		heap_data.assign(data_, data_ + n);
		owned_data_ = std::move(heap_data);
		data_ = owned_data_.data();
		mapped_ = false;
	}

	virtual ~continuous_voxel_storage() = default;

	const typename T::storage_type* const data() const {
		return data_;
	}

	typename T::storage_type* data() {
		return data_;
	}

    // Import packed occupancy (X fastest, then Y, then groups of eight Z voxels).
    // Preserve existing values; rebuild metadata only after the bulk write.
    void merge_occupancy(const unsigned char* mask) {
        if constexpr (T::size_in_bits == 1) {
            for (size_t i = 0; i < size(); ++i) data_[i] |= mask[i];
        } else {
            for (size_t z = 0; z < dimz_; ++z)
                for (size_t y = 0; y < dimy_; ++y)
                    for (size_t x = 0; x < dimx_; ++x) {
                        const size_t i = x + dimx_*(y + dimy_*z);
                        if ((mask[x + dimx_*(y + dimy_*(z/8))] & (1u << (z%8))) && !data_[i])
                            data_[i] = typename T::value_type_non_ref(1);
                    }
        }
        calculate_count_();
        calculate_bounds_();
    }

	size_t size() const {
		return dimx_ * dimy_ * ((T::size_in_bits == 1) ? dimz_bytes_ : dimz_);
	}

	voxel_chunk* copy(void* location = nullptr) const {
		continuous_voxel_storage* c = new continuous_voxel_storage(ox_, oy_, oz_, d_, dimx_, dimy_, dimz_, location);
		memcpy(c->data_, data_, size() * ((T::size_in_bits == 1) ? 1 : sizeof(typename T::storage_type)));
		c->bounds_ = bounds_;
		c->count_ = count_;
		return c;
	}

	voxel_chunk* copy_as(voxel_desc_t* fmt, void* location = nullptr) const {
		if (*fmt == bit_t{}) {
			continuous_voxel_storage<bit_t>* c = new continuous_voxel_storage<bit_t>(ox_, oy_, oz_, d_, dimx_, dimy_, dimz_, location);
			BEGIN_LOOP(size_t(0), dimx_, 0U, dimy_, 0U, dimz_)
				if (Get(ijk)) {
					c->Set(ijk);
				}
			END_LOOP;
			return c;
		} else {
			throw std::runtime_error("Not implemented");
		}
	}

	voxel_chunk* empty_copy() const {
		// @todo is this safe?
		return nullptr;
	}

	voxel_chunk* empty_copy_as(voxel_desc_t* fmt) const {
		// @todo is this safe?
		return nullptr;
	}

	voxel_chunk* make_explicit(void* location = nullptr) const {
		// @todo other code depends on this returning nullptr, but perhaps
		// that code should call is_explicit() instead?
		return nullptr;
	}

	void write(file_part p, std::ostream& os) {
		if (p == file_part_meta) {
			os << "CONT" << std::endl
				<< GetNbX() << std::endl
				<< GetNbY() << std::endl
				<< GetNbZ() << std::endl;
		} else if (p == file_part_contents) {
			os.write((char*) data(), size() * sizeof(typename T::storage_type));
		}
	}

	void Set(const vec_n<3, size_t>& xyz) {
		Set(xyz, typename T::value_type_non_ref(1));
	}

	void Set(const vec_n<3, size_t>& pos, void* ptr) {
        typename T::value_type_non_ref value;
        std::memcpy(&value,ptr,sizeof(value));
		Set(pos,value);
	}

	void Set(const vec_n<3, size_t>& xyz, const typename T::value_type_non_ref& v) {
		const size_t& x = xyz.get<0>();
		const size_t& y = xyz.get<1>();
		const size_t& z = xyz.get<2>();

		bool updated = false;
		if constexpr (T::size_in_bits >= 8U) {
			auto& is_set = data_[x + y * dimx_ + z * dimx_ * dimy_];
			if (!is_set && !!v) ++count_;
            else if (!!is_set && !v) --count_;
			if (is_set != v) {
				is_set = v;
				updated = true;
			}
		} else {
			size_t z8 = z / (8U / T::size_in_bits);
			uint8_t r = z % (8U / T::size_in_bits);
			auto& addr = data_[x + y * dimx_ + z8 * dimx_ * dimy_];
			if (v) {
				if (!(addr & (1 << r))) {
					count_ += 1;
					addr |= 1 << r;
					updated = true;
				}
			} else {
				if ((addr & (1 << r))) {
					count_ -= 1;
					addr &= ~(1u << r);
					updated = true;
				}
			}
		}
		if (updated) {
			bounds_[0].inplace_minimum(make_vec(x, y, z));
			bounds_[1].inplace_maximum(make_vec(x, y, z));
		}
	}

	typename T::value_type ValueAt(const vec_n<3, size_t>& xyz) const {
		const size_t& x = xyz.get<0>();
		const size_t& y = xyz.get<1>();
		const size_t& z = xyz.get<2>();

		if constexpr (T::size_in_bits >= 8U) {
			return data_[x + y * dimx_ + z * dimx_ * dimy_];
		} else if constexpr (T::size_in_bits < 8U)  {
			size_t z8 = z / (8U / T::size_in_bits);
			uint8_t r = z % (8U / T::size_in_bits);
			// @todo why this integral_constant, isn't size_in_bits always < 8U
			return RefOrBoolImpl(std::integral_constant<bool, T::size_in_bits < 8U>{}, data_[x + y * dimx_ + z8 * dimx_ * dimy_], r);
		}
	}

	bool Get(const vec_n<3, size_t>& xyz) const {
		return !!ValueAt(xyz);
	}

	void Get(const vec_n<3, size_t>& pos, void* loc) const {
        const typename T::value_type_non_ref value=ValueAt(pos);
        std::memcpy(loc,&value,sizeof(value));
	}

	voxel_chunk* inverted(void* location = nullptr) const {
		continuous_voxel_storage* c = new continuous_voxel_storage(ox_, oy_, oz_, d_, dimx_, dimy_, dimz_, location);
		for (size_t i = 0; i < size(); ++i) {
			if constexpr (T::size_in_bits < 8U) {
				c->data_[i] = ~data_[i];
			} else {
				c->data_[i] = data_[i] ? 0 : 1;
			}
		}
		c->count_ = (dimx_ * dimy_ * dimz_) - count();
		c->calculate_bounds_();
		return c;
	}

	voxel_chunk* boolean_union(const voxel_chunk* other) {
		boolean_union_inplace(other);
		return nullptr;
	}

	void boolean_union_inplace(const voxel_chunk* other_) {
		const continuous_voxel_storage<T>* other = (const continuous_voxel_storage<T>*) other_;
		if (this->has_value_type(other_->value_type())) {
			for (size_t i = 0; i < size(); ++i) {
				if constexpr (T::size_in_bits < 8U) {
					data_[i] |= other->data_[i];
				} else if (other->data_[i]) {
					data_[i] = other->data_[i];
				}
			}
		} else if (this->has_value_type(voxel_uint32_t{}) && other_->has_value_type(bit_t{})) {
			throw std::runtime_error("Not implemented");
		} else {
			throw std::runtime_error("Not implemented");
		}

		calculate_count_();

		const auto& other_bounds = other_->bounds();
		bounds_[0].inplace_minimum(other_bounds[0]);
		bounds_[1].inplace_maximum(other_bounds[1]);
	}

	voxel_chunk* boolean_subtraction(const voxel_chunk* other) {
		boolean_subtraction_inplace(other);
		return nullptr;
	}

	void boolean_subtraction_inplace(const voxel_chunk* other_) {
		const continuous_voxel_storage<T>* other = (const continuous_voxel_storage<T>*) other_;
		if (this->has_value_type(other_->value_type())) {
			for (size_t i = 0; i < size(); ++i) {
				if constexpr (T::size_in_bits < 8U) {
					data_[i] &= ~other->data_[i];
				} else if (other->data_[i]) {
					data_[i] = 0;
				}
			}
		} else {
			typename T::value_type_non_ref zero{};
			BEGIN_LOOP(size_t(0), dimx_, 0U, dimy_, 0U, dimz_)
				if (other_->Get(ijk)) {
					Set(ijk, &zero);
				}
			END_LOOP;
		}
		calculate_count_();
		calculate_bounds_();
	}

	voxel_chunk* boolean_intersection(const voxel_chunk* other) {
		boolean_intersection_inplace(other);
		return nullptr;
	}

	void boolean_intersection_inplace(const voxel_chunk* other_) {
		if (this->has_value_type(other_->value_type())) {
			const continuous_voxel_storage<T>* other = (const continuous_voxel_storage<T>*) other_;
			for (size_t i = 0; i < size(); ++i) {
				data_[i] &= other->data_[i];
			}
		} else {
			typename T::value_type_non_ref zero{};
			BEGIN_LOOP(size_t(0), dimx_, 0U, dimy_, 0U, dimz_)
				if (!other_->Get(ijk)) {
					Set(ijk, &zero);
				}
			END_LOOP;
		}
		calculate_count_();
		calculate_bounds_();
	}

	long long unsigned int count() const {
		return count_;
	}

	bool is_mapped() const {
		return mapped_;
	}

	/*
	size_t ray_intersect_n(const vec_n<3, size_t>& pos, const vec_n<3, size_t>& dir) {
		if ((dir != {0U, 0U, 1U}).all()) {
			throw std::runtime_error("not implemented");
		}
		if constexpr (T::size_in_bits != 1) {
			throw std::runtime_error("not implemented");
		}
		size_t z8 = pos.get<2>() / 8;
	}
	*/
};

template <typename T>
class planar_voxel_storage : public regular_voxel_chunk {
private:
	size_t axis_;
	// @todo should become a map?
	std::set<size_t> offsets_;
	std::string text_;

	void build_(size_t offset) {
		if (!text_.empty()) {
			text_.push_back(',');
		}
		text_.push_back("XYZ"[axis_]);
		text_.push_back('=');
		char buff[10];
		sprintf(buff, "%d", (int)offset);
		text_ += buff;

		bounds_[0] = vec_n<3, size_t>(0U, 0U, 0U);
		bounds_[1] = extents() - make_vec<size_t>(1U, 1U, 1U);

		bounds_[0].get(axis_) = *offsets_.begin();
		bounds_[1].get(axis_) = *offsets_.rbegin();
	}

public:
    using regular_voxel_chunk::Get;
    using regular_voxel_chunk::Set;
	virtual voxel_desc_t value_type() const { return T{}; }

	planar_voxel_storage(double ox, double oy, double oz, double d, size_t dimx, size_t dimy, size_t dimz, size_t axis, size_t offset)
		: regular_voxel_chunk(ox, oy, oz, d, dimx, dimy, dimz)
		, axis_(axis)
	{
		add(offset);
	}

	const std::set<size_t>& offsets() const {
		return offsets_;
	}

	voxel_chunk* copy(void* location = nullptr) const {
		planar_voxel_storage* c = new planar_voxel_storage(ox_, oy_, oz_, d_, dimx_, dimy_, dimz_, axis_, *offsets_.begin());
		for (auto it = offsets_.begin(); it != offsets_.end(); ++it) {
			c->add(*it);
		}
		return c;
	}

	voxel_chunk* copy_as(voxel_desc_t* fmt, void* location = nullptr) const {
		if (*fmt == bit_t{}) {
			auto* c = new planar_voxel_storage<bit_t>(ox_, oy_, oz_, d_, dimx_, dimy_, dimz_, axis_, *offsets_.begin());
			for (auto it = offsets_.begin(); it != offsets_.end(); ++it) {
				c->add(*it);
			}
			return c;
		}
		else {
			throw std::runtime_error("Not implemented");
		}
	}

	voxel_chunk* empty_copy() const {
		// @todo is this safe?
		return nullptr;
	}

	voxel_chunk* empty_copy_as(voxel_desc_t* fmt) const {
		// @todo is this safe?
		return nullptr;
	}

	voxel_chunk* inverted(void* location = nullptr) const {
		throw std::runtime_error("Not implemented");
	}

	size_t axis() const {
		return axis_;
	}

	void add(size_t offset) {
		auto inserted = offsets_.insert(offset);
		if (inserted.second) {
			build_(offset);
		}
	}

	const char* const data() const {
		return text_.c_str();
	}

	size_t size() const {
		return text_.size();
	}

	void write(file_part p, std::ostream& os) {
		if (p == file_part_primitives) {
			os.write(data(), size());
		}
	}

	void Set(const vec_n<3, size_t>&) {
		throw std::runtime_error("Invalid");
	}

	void Set(const vec_n<3, size_t>&, void*) {
		throw std::runtime_error("Invalid");
	}

	bool Get(const vec_n<3, size_t>& xyz) const {
		const size_t& o = xyz.get(axis_);
		return offsets_.find(o) != offsets_.end();
	}

	void Get(const vec_n<3, size_t>& xyz, void* loc) const {
        typename T::value_type_non_ref value;
        value=Get(xyz);
        std::memcpy(loc,&value,sizeof(value));
	}

	voxel_chunk* boolean_union(const voxel_chunk* other_) {
		throw std::runtime_error("Invalid");
	}

	voxel_chunk* boolean_subtraction(const voxel_chunk* other_) {
		throw std::runtime_error("Invalid");
	}

	voxel_chunk* boolean_intersection(const voxel_chunk* other_) {
		throw std::runtime_error("Invalid");
	}

	void boolean_union_inplace(const voxel_chunk* other_) {
		throw std::runtime_error("Invalid");
	}

	void boolean_subtraction_inplace(const voxel_chunk* other_) {
		throw std::runtime_error("Invalid");
	}

	void boolean_intersection_inplace(const voxel_chunk* other_) {
		throw std::runtime_error("Invalid");
	}

	bool is_explicit() { return false; }

	continuous_voxel_storage<T>* make_explicit(void* location=nullptr) const {
		continuous_voxel_storage<T>* c = new continuous_voxel_storage<T>(ox_, oy_, oz_, d_, dimx_, dimy_, dimz_, location);

		std::vector<size_t> dims = { dimx_, dimy_, dimz_ };
		dims.erase(dims.begin() + axis_);

		std::vector<size_t> axes = { 0, 1, 2 };
		axes.erase(axes.begin() + axis_);

		vec_n<3, size_t> xyz;

		for (auto& offset : offsets_) {

			xyz.get(axis_) = offset;

			for (size_t i = 0; i < dims[0]; ++i) {
				xyz.get(axes[0]) = i;
				for (size_t j = 0; j < dims[1]; ++j) {
					xyz.get(axes[1]) = j;
					c->Set(xyz);
				}
			}

		}

		return c;
	}

	long long unsigned int count() const {
		std::vector<size_t> ex{ dimx_, dimy_, dimz_ };
		ex.erase(ex.begin() + axis_);
		return offsets_.size() * ex[0] * ex[1];
	}

	uint32_t encode() const {
		if (offsets_.size() > 3) {
			// @todo this is a bit silly, but probably wouldn't run into this. Except when inverting a plane!
			throw std::runtime_error("Too many plane definitions for storage in mmap");
		}
		std::array<size_t, 3> temp = { dimx_, dimy_, dimz_ };
		if (temp[axis_] >= (1 << 8)) {
			throw std::runtime_error("Planar storage dimensions too large for mmap");
		}
		uint32_t v = CK_PLANAR;
		int n = 1;
		for (auto& o : offsets_) {
			v |= o << (8 * n);
			n++;
		}
		return v;
	}

	virtual ~planar_voxel_storage() {}
};

template <typename T>
class constant_voxel_storage : public regular_voxel_chunk {
protected:
	size_t value_;
public:
    using regular_voxel_chunk::Get;
    using regular_voxel_chunk::Set;
	virtual voxel_desc_t value_type() const { return T{}; }

	constant_voxel_storage(double ox, double oy, double oz, double d, size_t dimx, size_t dimy, size_t dimz, size_t value)
		: regular_voxel_chunk(ox, oy, oz, d, dimx, dimy, dimz)
		, value_(value)
	{
		if (value != 0) {
			bounds_[0] = vec_n<3, size_t>(0U, 0U, 0U);
			bounds_[1] = extents() - make_vec<size_t>(1U, 1U, 1U);
		}
	}

	uint32_t encode() const {
		return value_ << 8 | CK_CONSTANT;
	}

	voxel_chunk* copy(void* location = nullptr) const {
		return new constant_voxel_storage(ox_, oy_, oz_, d_, dimx_, dimy_, dimz_, value_);
	}

	voxel_chunk* copy_as(voxel_desc_t* fmt, void* location = nullptr) const {
		if (*fmt == bit_t{}) {
			return new constant_voxel_storage<bit_t>(ox_, oy_, oz_, d_, dimx_, dimy_, dimz_, value_ > 1 ? 1 : value_);
		} else {
			throw std::runtime_error("Not implemented");
		}
	}

	voxel_chunk* empty_copy() const {
		// @todo is this safe?
		return nullptr;
	}

	voxel_chunk* empty_copy_as(voxel_desc_t* fmt) const {
		// @todo is this safe?
		return nullptr;
	}

	bool is_constant() { return true; }

	size_t value() const {
		return value_;
	}

	void Set(const vec_n<3, size_t>&) {
		throw std::runtime_error("Invalid");
	}

	void Set(const vec_n<3, size_t>&, void*) {
		throw std::runtime_error("Invalid");
	}

	bool Get(const vec_n<3, size_t>&) const {
		return !!value_;
	}

	void Get(const vec_n<3, size_t>& pos, void* loc) const {
        typename T::value_type_non_ref value;
        value=value_;
        std::memcpy(loc,&value,sizeof(value));
	}

	voxel_chunk* inverted(void* location = nullptr) const {
		throw std::runtime_error("Not implemented");
	}

	voxel_chunk* boolean_union(const voxel_chunk* other_) {
		throw std::runtime_error("Invalid");
	}

	voxel_chunk* boolean_subtraction(const voxel_chunk* other_) {
		throw std::runtime_error("Invalid");
	}

	voxel_chunk* boolean_intersection(const voxel_chunk* other_) {
		throw std::runtime_error("Invalid");
	}

	void boolean_union_inplace(const voxel_chunk* other_) {
		throw std::runtime_error("Invalid");
	}

	void boolean_subtraction_inplace(const voxel_chunk* other_) {
		throw std::runtime_error("Invalid");
	}

	void boolean_intersection_inplace(const voxel_chunk* other_) {
		throw std::runtime_error("Invalid");
	}

	bool is_explicit() { return false; }

	continuous_voxel_storage<T>* make_explicit(void* location = nullptr) const {
		continuous_voxel_storage<T>* c = new continuous_voxel_storage<T>(ox_, oy_, oz_, d_, dimx_, dimy_, dimz_, location);
		if (value_ != 0) {
			typename T::value_type_non_ref value;
			value = value_;
			BEGIN_LOOP(size_t(0), dimx_, 0U, dimy_, 0U, dimz_)
				c->Set(ijk, &value);
			END_LOOP;
		}

		return c;
	}

	void write(file_part p, std::ostream& os) {
		if (p == file_part_primitives) {
			os << "CONST(" << value_ << ")";
		}
	}

	long long unsigned int count() const {
		if (value_ == 0) {
			return 0;
		} else {
			return dimx_ * dimy_ * dimz_;
		}
	}

	virtual ~constant_voxel_storage() {}
};

#ifndef SWIG
template <typename T, size_t N>
class multi_dim_array {
private:
	T * ts_;
	std::array<size_t, N> dims_;
	bool mapped_;

	template<int i = 0, long long M = N, typename... Tp>
	inline typename std::enable_if < i == M || i < 0, size_t>::type reduce_multiply_() const {
		return 1;
	}

	template<int i = 0, long long M = N, typename... Tp>
	inline typename std::enable_if< i < M && i >= 0, size_t>::type reduce_multiply_() const {
		return dims_.at(i) * reduce_multiply_<i + 1, M>();
	}

	template<int i = 0, long long M = N, typename... Tp>
	inline typename std::enable_if<i == M, size_t>::type calculate_index_(const std::tuple<Tp...>& idx) const {
		return 0;
	}

	template<int i = 0, long long M = N, typename... Tp>
	inline typename std::enable_if< i < M, size_t>::type calculate_index_(const std::tuple<Tp...>& idx) const {
#ifndef NDEBUG
		if (std::get<i>(idx) >= dims_.at(i)) {
			throw std::runtime_error("Index out of bounds");
		}
#endif
		return reduce_multiply_<0, i>() * std::get<i>(idx) + calculate_index_<i + 1, M>(idx);
	}

public:
	typedef T element_type;

	multi_dim_array()
		: ts_(nullptr), mapped_(false) {}

	~multi_dim_array() {
		if (!mapped_) {
			delete[] ts_;
		}
	}

	template <typename... DimsT>
	void resize(void* location, DimsT... dims) {
		static_assert(N == sizeof...(dims), "Number of dimension does not match");
		dims_ = { dims... };
		size_t total = reduce_multiply_();

		if (!mapped_) {
			delete[] ts_;
		}

		if (location != nullptr) {
			ts_ = new (location) T[total];
			mapped_ = true;
		} else {
			ts_ = new T[total]{ 0 };
		}
	}

	template <typename... DimsT>
	multi_dim_array(void* location, DimsT... dims) {
		resize(location, dims...);
	}

	template <typename... PosT>
	T& get(PosT... i) {
		static_assert(N == sizeof...(i), "Number of dimension does not match");
		auto tup = std::make_tuple(i...);
		return ts_[calculate_index_(tup)];
	}

	template <typename... PosT>
	const T& get(PosT... i) const {
		static_assert(N == sizeof...(i), "Number of dimension does not match");
		auto tup = std::make_tuple(i...);
		return ts_[calculate_index_(tup)];
	}

	const std::array<size_t, N>& dimensions() const {
		return dims_;
	}

	T*& begin() {
		return &ts_[0];
	}

	T* cbegin() const {
		return &ts_[0];
	}

	T*& end() {
		return &ts_[reduce_multiply_() - 1];
	}

	T* cend() const {
		return &ts_[reduce_multiply_() - 1];
	}

	size_t count() const {
		return reduce_multiply_();
	}

	size_t size_bytes() const {
		return sizeof(element_type) * reduce_multiply_();
	}
};

#include <boost/iostreams/device/mapped_file.hpp>

namespace io = boost::iostreams;

#endif


#endif
