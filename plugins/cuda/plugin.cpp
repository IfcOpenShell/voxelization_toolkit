#include "backend_plugin.h"
#include "triangle_backend.h"
#include <algorithm>
#include <cstdio>
#include <exception>
namespace {
template<class Work> int protect(char* error,size_t capacity,Work work) noexcept {
    try { work(); return 0; }
    catch (const std::exception& e) { if (capacity) std::snprintf(error,capacity,"%s",e.what()); }
    catch (...) { if (capacity) std::snprintf(error,capacity,"Unknown executor failure"); }
    return 1;
}
triangle_backend& backend(void* context) { return *static_cast<triangle_backend*>(context); }
int create(int device,void** context,char* error,size_t capacity) noexcept {
    *context=nullptr;
    return protect(error,capacity,[&]{ *context=make_raja_backend(device).release(); });
}
void destroy(void* context) noexcept { delete static_cast<triangle_backend*>(context); }
int coarse(void* ctx,const double* t,size_t nt,const int* ids,size_t n,
    const int* origins,int cs,double eps,unsigned char* output,char* error,size_t capacity) noexcept {
    return protect(error,capacity,[&]{
        std::vector<unsigned char> result(n);
        backend(ctx).coarse({t,t+nt},{ids,ids+n},{origins,origins+3*n},cs,eps,result);
        std::copy(result.begin(),result.end(),output);
    });
}
int prepare(void* ctx,const int* ids,size_t n,char* error,size_t capacity) noexcept {
    return protect(error,capacity,[&]{ backend(ctx).prepare_details({ids,ids+n}); });
}
int detailed(void* ctx,const int* offsets,size_t n,const int* origins,int cs,double eps,
    unsigned char* output,size_t size,char* error,size_t capacity) noexcept {
    return protect(error,capacity,[&]{
        std::vector<unsigned char> result(size);
        backend(ctx).detailed({offsets,offsets+n},{origins,origins+3*(n-1)},cs,eps,result);
        std::copy(result.begin(),result.end(),output);
    });
}
const voxel_backend_api api{VOXEL_BACKEND_ABI,sizeof(voxel_backend_api),create,destroy,coarse,prepare,detailed};
}
extern "C" VOXEL_PLUGIN_EXPORT const voxel_backend_api* voxel_backend_get_api(uint32_t version) noexcept {
    return version == VOXEL_BACKEND_ABI ? &api : nullptr;
}
