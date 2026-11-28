#include "triangle_backend.h"
#include <stdexcept>
bool cuda_plugin_available() { return false; }
std::unique_ptr<triangle_backend> make_plugin_backend(int) {
    throw std::runtime_error("CUDA plugins are unavailable in the WASM build");
}
