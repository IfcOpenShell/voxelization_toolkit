#ifndef TRIANGLE_VOXELIZER_H
#define TRIANGLE_VOXELIZER_H
#include "voxel_triangles.h"
#include "voxelizer_options.h"
#include <span>
#include <memory>
#include <cstddef>
class chunked_voxel_storage;
class indexed_triangle_source;

// Synchronized wall times, including transfers in the corresponding kernel phase.
struct voxelization_statistics {
    double candidates_ms = 0, coarse_ms = 0, allocation_ms = 0;
    double detailed_ms = 0, import_ms = 0;
    size_t candidate_pairs = 0, active_chunks = 0;
};

bool triangle_voxelizer_available(voxelizer_backend backend = voxelizer_backend::cpu);
void rasterize_single_pass(std::span<const std::array<std::array<double, 3>, 3>>, chunked_voxel_storage&,
                          double epsilon = 0., const chunked_voxel_storage* domain = nullptr);
void rasterize_single_pass(const indexed_triangle_source&,chunked_voxel_storage&,
                          double epsilon = 0.,const chunked_voxel_storage* domain = nullptr);
void require_triangle_voxelizer(voxelizer_backend backend);

// Owns a device and reusable kernels; an instance is not thread-safe.
// Storage allocation, candidate generation and import are shared by all backends.
class triangle_voxelizer {
    struct implementation;
    std::unique_ptr<implementation> impl_;
public:
    explicit triangle_voxelizer(const voxelizer_options& = select_voxelizer("two_pass"));
    ~triangle_voxelizer();
    void Convert(std::span<const std::array<std::array<double, 3>, 3>>, chunked_voxel_storage&, double epsilon = 0.,
                 const chunked_voxel_storage* domain = nullptr,
                 voxelization_statistics* statistics = nullptr);
    void Convert(const indexed_triangle_source&,chunked_voxel_storage&,double epsilon = 0.,
                 const chunked_voxel_storage* domain = nullptr,
                 voxelization_statistics* statistics = nullptr);
};
#endif
