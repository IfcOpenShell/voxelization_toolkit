#ifndef HIERARCHICAL_TRAVERSAL_H
#define HIERARCHICAL_TRAVERSAL_H

#include "voxel_triangles.h"
#include "voxelizer_options.h"
#include "storage.h"
#include <span>
#include "indexed_geometry.h"

struct hierarchical_refinement_statistics {
    size_t input_ranges=0,active_ranges=0,active_triangles=0,domain_chunks=0;
};
struct hierarchical_traversal_statistics {
    arena_vector<hierarchical_refinement_statistics> levels;
};

struct hierarchical_traversal_options {
    size_t factor = 2;
    size_t levels = 1;
    double epsilon = 1e-9;
    voxelizer_options voxelizer;
    std::span<const indexed_triangle_range> ranges{};
    hierarchical_traversal_statistics* statistics=nullptr;
};

// input contains the coarse surface barrier; seeds identify empty exterior cells.
// Returns a bit mask of exterior reachability at the final resolution. Non-null
// chunks define the refined domain, including allocated chunks with zero visits.
// Null chunks are outside that domain, not classified as interior.
std::unique_ptr<chunked_voxel_storage> hierarchical_traversal(
    std::span<const std::array<std::array<double, 3>, 3>> triangles, chunked_voxel_storage& input,
    chunked_voxel_storage& seeds, const hierarchical_traversal_options& options = {});

#endif
