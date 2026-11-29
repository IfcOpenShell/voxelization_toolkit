#ifndef VOXELIZER_OPTIONS_H
#define VOXELIZER_OPTIONS_H
#include <string>
#include <stdexcept>
enum class voxelizer_execution_mode { single_pass, two_pass };
enum class voxelizer_backend { cpu, cuda };
struct voxelizer_options {
    voxelizer_execution_mode execution_mode = voxelizer_execution_mode::single_pass;
    voxelizer_backend backend = voxelizer_backend::cpu;
    int device = 0;
};
inline voxelizer_options select_voxelizer(const std::string& execution_mode = "single_pass",
    const std::string& backend = "cpu", int device = 0) {
    voxelizer_options result;
    if (execution_mode == "single_pass") result.execution_mode = voxelizer_execution_mode::single_pass;
    else if (execution_mode == "two_pass") result.execution_mode = voxelizer_execution_mode::two_pass;
    else throw std::runtime_error("Unknown voxelizer execution mode: " + execution_mode);
    if (backend == "cuda") result.backend = voxelizer_backend::cuda;
    else if (backend != "cpu") throw std::runtime_error("Unknown voxelizer backend: " + backend);
    if (device < 0) throw std::invalid_argument("Device must be non-negative");
    if (result.execution_mode == voxelizer_execution_mode::single_pass && result.backend != voxelizer_backend::cpu)
        throw std::invalid_argument("The single_pass execution mode supports CPU execution only");
    if (result.backend == voxelizer_backend::cpu && device != 0)
        throw std::invalid_argument("CPU execution has no device selection; use device 0");
    result.device = device;
    return result;
}
#endif
