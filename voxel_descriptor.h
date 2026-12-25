#ifndef VOXEL_DESCRIPTOR_H
#define VOXEL_DESCRIPTOR_H

#include <cstddef>
#include <typeindex>
#include <array>
#include <cstdint>
#include <stdexcept>

#ifndef MAX_VOXEL_VALUE_SIZE
#define MAX_VOXEL_VALUE_SIZE 16
#endif

using voxel_value_buffer = std::array<uint8_t, MAX_VOXEL_VALUE_SIZE>;

// Nominal C++ type identity survives slicing/copying. The name is descriptive
// metadata with static lifetime; bit width describes layout, not identity.
class voxel_desc_t {
    std::type_index identity_;
    const char* name_;
public:
    size_t bits;
#ifndef SWIG
    voxel_desc_t() : identity_(typeid(void)), name_("unknown"), bits(0) {}
    voxel_desc_t(const std::type_info& identity,const char* name,size_t size)
        : identity_(identity), name_(name), bits(size) {}
#endif
    const char* name() const { return name_; }
    size_t get_size_in_bits() const { return bits; }
    size_t get_size_in_bytes() const { return bits/8+(bits%8!=0); }
    void validate_value_buffer() const {
        if(get_size_in_bytes()>MAX_VOXEL_VALUE_SIZE)
            throw std::length_error("Voxel value exceeds MAX_VOXEL_VALUE_SIZE");
    }
    bool operator==(const voxel_desc_t& other) const {
        return identity_==other.identity_ && bits==other.bits;
    }
    bool operator!=(const voxel_desc_t& other) const { return !(*this==other); }
};

#endif
