#ifndef TRIANGLE_BACKEND_H
#define TRIANGLE_BACKEND_H
#include <memory>
#include <string>
#include <vector>

// Private pass-level boundary. No virtual calls occur inside a voxel loop.
// coarse retains geometry; prepare_details retains the compact triangle IDs.
struct triangle_backend {
    virtual ~triangle_backend() = default;
    virtual void coarse(const std::vector<double>& triangles, const std::vector<int>& ids,
                        const std::vector<int>& origins, int chunk_size, double epsilon,
                        std::vector<unsigned char>& hits) = 0;
    virtual void prepare_details(const std::vector<int>& ids) = 0;
    virtual void detailed(const std::vector<int>& offsets, const std::vector<int>& origins,
                          int chunk_size, double epsilon, std::vector<unsigned char>& occupancy) = 0;
};
std::unique_ptr<triangle_backend> make_raja_backend(int device = 0);
std::unique_ptr<triangle_backend> make_plugin_backend(int device);
bool cuda_plugin_available();
#endif
