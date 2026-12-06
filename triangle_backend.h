#ifndef TRIANGLE_BACKEND_H
#define TRIANGLE_BACKEND_H
#include <memory>
#include <string>
#include <span>

// Private pass-level boundary. No virtual calls occur inside a voxel loop.
// coarse retains geometry; prepare_details retains the compact triangle IDs.
struct triangle_backend {
    virtual ~triangle_backend() = default;
    virtual void coarse(std::span<const double> triangles, std::span<const int> ids,
                        std::span<const int> origins, int chunk_size, double epsilon,
                        std::span<unsigned char> hits) = 0;
    virtual void prepare_details(std::span<const int> ids) = 0;
    virtual void detailed(std::span<const int> offsets, std::span<const int> origins,
                          int chunk_size, double epsilon, std::span<unsigned char> occupancy) = 0;
};
std::unique_ptr<triangle_backend> make_raja_backend(int device = 0);
std::unique_ptr<triangle_backend> make_plugin_backend(int device);
bool cuda_plugin_available();
#endif
