#include "backend_plugin.h"
extern "C" VOXEL_PLUGIN_EXPORT const voxel_backend_api* voxel_backend_get_api(uint32_t) {
    static const voxel_backend_api api{VOXEL_BACKEND_ABI+1,sizeof(voxel_backend_api)};
    return &api;
}
