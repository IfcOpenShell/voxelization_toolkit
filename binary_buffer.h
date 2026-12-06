#ifndef VOXEL_BINARY_BUFFER_H
#define VOXEL_BINARY_BUFFER_H
#include <memory>
#include <ostream>
#include <utility>
#include "storage_arena.h"

// Scalar format and shared immutable bytes; a null owner represents empty input.
enum class buffer_scalar { bytes, float32, float64, uint8, uint16, uint32, int32 };
using binary_buffer = std::pair<buffer_scalar, std::shared_ptr<const arena_vector<unsigned char>>>;

inline std::ostream& operator<<(std::ostream& stream,const binary_buffer& value) {
    return stream << "<buffer " << (value.second ? value.second->size() : 0) << " bytes>";
}
#endif
