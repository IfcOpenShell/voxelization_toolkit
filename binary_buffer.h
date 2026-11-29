#ifndef VOXEL_BINARY_BUFFER_H
#define VOXEL_BINARY_BUFFER_H
#include <cstdint>
#include <cstring>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <vector>
#include "storage_arena.h"

// Immutable owned bytes. Copies of a voxec value share ownership, never a
// borrowed Python/JavaScript pointer. Scalar metadata is optional for raw bytes.
enum class buffer_scalar { bytes, float32, float64, uint8, uint16, uint32, int32 };
class binary_buffer {
    std::shared_ptr<const arena_vector<unsigned char>> bytes_;
    buffer_scalar scalar_ = buffer_scalar::bytes;
public:
    binary_buffer() = default;
    binary_buffer(const void* data, size_t size, buffer_scalar scalar = buffer_scalar::bytes) : scalar_(scalar) {
        if (size && !data) throw std::invalid_argument("Null buffer with nonzero length");
        auto bytes = std::make_shared<arena_vector<unsigned char>>(size);
        if (size) std::memcpy(bytes->data(),data,size);
        bytes_ = std::move(bytes);
    }
    const unsigned char* data() const { return bytes_ ? bytes_->data() : nullptr; }
    size_t size() const { return bytes_ ? bytes_->size() : 0; }
    buffer_scalar scalar() const { return scalar_; }
};
inline std::ostream& operator<<(std::ostream& stream,const binary_buffer& value) {
    return stream << "<buffer " << value.size() << " bytes>";
}
#endif
