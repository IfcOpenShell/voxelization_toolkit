#ifndef TRIANGLE_BACKEND_H
#define TRIANGLE_BACKEND_H
#include <memory>
#include <string>
#include "buffer_view.h"

// Private pass-level boundary. No virtual calls occur inside a voxel loop.
// coarse retains geometry; prepare_details retains the compact triangle IDs.
struct triangle_backend {
    virtual ~triangle_backend() = default;
    virtual void coarse(buffer_view<const double> triangles, buffer_view<const int> ids,
                        buffer_view<const int> origins, int chunk_size, double epsilon,
                        buffer_view<unsigned char> hits) = 0;
    virtual void prepare_details(buffer_view<const int> ids) = 0;
    virtual void detailed(buffer_view<const int> offsets, buffer_view<const int> origins,
                          int chunk_size, double epsilon, buffer_view<unsigned char> occupancy) = 0;
};
std::unique_ptr<triangle_backend> make_raja_backend(int device = 0);
std::unique_ptr<triangle_backend> make_plugin_backend(int device);
bool cuda_plugin_available();
#endif
