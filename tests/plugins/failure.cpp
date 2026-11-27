#include "backend_plugin.h"
#include <cstdio>
namespace {
int create(int,void** ctx,char* error,size_t capacity) {
    *ctx=nullptr;
    std::snprintf(error,capacity,"fixture: device creation failed");
    return 1;
}
void destroy(void*) {}
int coarse(void*,const double*,size_t,const int*,size_t,const int*,int,double,unsigned char*,char*,size_t) { return 1; }
int prepare(void*,const int*,size_t,char*,size_t) { return 1; }
int detailed(void*,const int*,size_t,const int*,int,double,unsigned char*,size_t,char*,size_t) { return 1; }
}
extern "C" VOXEL_PLUGIN_EXPORT const voxel_backend_api* voxel_backend_get_api(uint32_t version) {
    static const voxel_backend_api api{VOXEL_BACKEND_ABI,sizeof(voxel_backend_api),create,destroy,coarse,prepare,detailed};
    return version == VOXEL_BACKEND_ABI ? &api : nullptr;
}
