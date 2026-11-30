#ifndef VOXEL_INDEXED_GEOMETRY_H
#define VOXEL_INDEXED_GEOMETRY_H
#include "binary_buffer.h"
#include "voxel_triangles.h"
#include "voxelizer_options.h"
#include <memory>
#include <string>
class chunked_voxel_storage;

// Packed little-endian scalars, XYZ vertices and three indices per triangle.
// Optional format names override raw-byte defaults and validate typed buffers.
arena_vector<voxel_triangle> decode_indexed_geometry(const binary_buffer& vertices,
    const binary_buffer& indices,const std::string& vertex_type = "",const std::string& index_type = "");
struct indexed_voxelization_options {
    double voxel_size = .05;
    size_t chunk_size = 16;
    size_t padding = 32;
    std::string type = "bit";
    std::string method = "surface";
    std::string vertex_type, index_type;
    double epsilon = 0.;
    // Optional bounds template; only its grid geometry is used, never its values.
    const chunked_voxel_storage* grid = nullptr;
    voxelizer_options execution = select_voxelizer("two_pass");
};
std::unique_ptr<chunked_voxel_storage> voxelize_indexed_geometry(const binary_buffer& vertices,
    const binary_buffer& indices,const indexed_voxelization_options& options = {});
#endif
