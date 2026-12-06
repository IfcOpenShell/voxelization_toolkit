#ifndef VOXEL_INDEXED_GEOMETRY_H
#define VOXEL_INDEXED_GEOMETRY_H
#include "binary_buffer.h"
#include "voxel_triangles.h"
#include "voxelizer_options.h"
#include <span>
#include <memory>
#include <optional>
#include <string>
#include <algorithm>
#include <utility>
#include <stdexcept>
class chunked_voxel_storage;

// Immutable mesh-range AABB, computed from the decoded triangles rather than an
// IFC entity/BRep box. A range can describe an entire per-product mesh (possibly
// several disconnected pieces), or one explicitly contiguous mesh component.
class indexed_triangle_range {
    size_t first_,count_;
    std::array<double,3> lower_,upper_;
public:
    indexed_triangle_range(std::span<const std::array<std::array<double, 3>, 3>> triangles,size_t first,size_t count);
    size_t first() const { return first_; }
    size_t count() const { return count_; }
    const std::array<double,3>& lower() const { return lower_; }
    const std::array<double,3>& upper() const { return upper_; }
    bool intersects_domain(const chunked_voxel_storage&,double epsilon,voxelizer_execution_mode) const;
};
// Little-endian uint32 (first triangle, triangle count) pairs. A complete ordered
// partition is required, so malformed metadata cannot silently omit geometry.
arena_vector<indexed_triangle_range> decode_indexed_ranges(const binary_buffer&,
    std::span<const std::array<std::array<double, 3>, 3>> triangles);
void validate_indexed_ranges(std::span<const indexed_triangle_range>,size_t triangle_count);

template<class Fn> void for_each_enabled_range(std::span<const uint64_t> words,size_t count,Fn&& fn) {
    for(size_t word=0;word<words.size();++word) {
        const uint64_t bits=words[word];
        if(!bits) continue;
        const size_t base=word*64;
        const size_t remaining=std::min(size_t(64),count-base);
        for(size_t bit=0;bit<remaining;++bit) if(bits&(uint64_t(1)<<bit)) fn(base+bit);
    }
}

// One boolean bit per immutable mesh/component range. Bits can only be cleared,
// preserving rejected ranges across nested refinements without compacting IDs.
class indexed_range_mask {
    arena_vector<uint64_t> words_;
    size_t size_,active_;
public:
    explicit indexed_range_mask(size_t count)
        : words_(count/64+(count%64!=0),~uint64_t(0)),size_(count),active_(count) {
        if(count%64) words_.back()=(uint64_t(1)<<(count%64))-1;
    }
    size_t size() const { return size_; }
    size_t count() const { return active_; }
    std::span<const uint64_t> words() const { return words_; }
    bool enabled(size_t index) const {
        return index<size_ && (words_[index/64]&(uint64_t(1)<<(index%64)))!=0;
    }
    void disable(size_t index) {
        if(index>=size_) throw std::out_of_range("Triangle range mask index is outside its bounds");
        if(enabled(index)) { words_[index/64]&=~(uint64_t(1)<<(index%64));--active_; }
    }
    template<class Fn> void for_each_enabled(Fn&& fn) const {
        for_each_enabled_range(words(),size_,std::forward<Fn>(fn));
    }
};

// Borrowed triangle stream. A ranged source visits accepted blocks in original
// order without copying them; executors normalize only the selected triangles.
// The borrowed mask must remain unchanged until the synchronous executor returns.
class indexed_triangle_source {
    std::span<const std::array<std::array<double, 3>, 3>> triangles_;
    std::span<const indexed_triangle_range> ranges_{};
    std::span<const uint64_t> mask_{};
    size_t count_;
    bool ranged_=false;
public:
    explicit indexed_triangle_source(std::span<const std::array<std::array<double, 3>, 3>> triangles)
        : triangles_(triangles),count_(triangles.size()) {}
    indexed_triangle_source(std::span<const std::array<std::array<double, 3>, 3>> triangles,
        std::span<const indexed_triangle_range> ranges,std::span<const uint64_t> mask)
        : triangles_(triangles),ranges_(ranges),mask_(mask),count_(0),ranged_(true) {
        if(mask.size()!=ranges.size()/64+(ranges.size()%64!=0)
            || (ranges.size()%64 && (mask[mask.size()-1]>>(ranges.size()%64))))
            throw std::invalid_argument("Triangle range mask must have one bit per range and zero padding");
        size_t end=0;
        for_each_enabled_range(mask_,ranges_.size(),[&](size_t id) {
            const auto& range=ranges_[id];
            if(range.first()<end || range.first()>triangles_.size() || range.count()>triangles_.size()-range.first()
                || range.count()>triangles_.size()-count_)
                throw std::invalid_argument("Triangle range stream exceeds its input");
            count_+=range.count();end=range.first()+range.count();
        });
    }
    size_t size() const { return count_; }
    bool empty() const { return !count_; }
    template<class Fn> void for_each(Fn&& fn) const {
        if(!ranged_) { for(const auto& triangle:triangles_) fn(triangle); }
        else for_each_enabled_range(mask_,ranges_.size(),[&](size_t id) {
            const auto& range=ranges_[id];
            for(size_t i=range.first();i<range.first()+range.count();++i) fn(triangles_[i]);
        });
    }
};

// Packed little-endian scalars, XYZ vertices and three indices per triangle.
// Optional format names override raw-byte defaults and validate typed buffers.
arena_vector<std::array<std::array<double, 3>, 3>> decode_indexed_geometry(const binary_buffer& vertices,
    const binary_buffer& indices,const std::string& vertex_type = "",const std::string& index_type = "");
struct indexed_voxelization_options {
    double voxel_size = .05;
    size_t chunk_size = 16;
    size_t padding = 32;
    std::string type = "bit";
    std::string method = "surface";
    std::string vertex_type, index_type;
    // Caller-defined complete partition; each group is filled independently in volume mode.
    std::optional<binary_buffer> ranges;
    double epsilon = 0.;
    // Optional bounds template; only its grid geometry is used, never its values.
    const chunked_voxel_storage* grid = nullptr;
    voxelizer_options execution = select_voxelizer("two_pass");
};
std::unique_ptr<chunked_voxel_storage> voxelize_indexed_geometry(const binary_buffer& vertices,
    const binary_buffer& indices,const indexed_voxelization_options& options = {});
#endif
