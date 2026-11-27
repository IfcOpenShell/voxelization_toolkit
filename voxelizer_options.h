#ifndef VOXELIZER_OPTIONS_H
#define VOXELIZER_OPTIONS_H
#include <string>
#include <stdexcept>
enum class voxelizer_algorithm { existing, two_pass };
enum class voxelizer_backend { cpu, cuda };
struct voxelizer_options {
    voxelizer_algorithm algorithm = voxelizer_algorithm::existing;
    voxelizer_backend backend = voxelizer_backend::cpu;
    int device = 0;
};
inline voxelizer_options select_voxelizer(const std::string& algorithm = "existing",
    const std::string& backend = "cpu", int device = 0) {
    voxelizer_options result;
    if (algorithm == "existing") result.algorithm = voxelizer_algorithm::existing;
    else if (algorithm == "two_pass") result.algorithm = voxelizer_algorithm::two_pass;
    else throw std::runtime_error("Unknown voxelizer algorithm: " + algorithm);
    if (backend == "cuda") result.backend = voxelizer_backend::cuda;
    else if (backend != "cpu") throw std::runtime_error("Unknown voxelizer backend: " + backend);
    if (device < 0) throw std::invalid_argument("Device must be non-negative");
    if (result.algorithm == voxelizer_algorithm::existing && result.backend != voxelizer_backend::cpu)
        throw std::invalid_argument("The existing algorithm supports CPU execution only");
    if (result.backend == voxelizer_backend::cpu && device != 0)
        throw std::invalid_argument("CPU execution has no device selection; use device 0");
    result.device = device;
    return result;
}
#endif
