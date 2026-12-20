#ifndef VOXEL_BACKEND_PLUGIN_H
#define VOXEL_BACKEND_PLUGIN_H
#include <stddef.h>
#include <stdint.h>
/* Same-platform C ABI. Caller owns all arrays and the error buffer. No C++
   objects, allocation ownership or exceptions cross the module boundary.
   Each context is serially used and retains geometry between passes.
   Calls complete synchronously and return zero on success. On failure, write
   NUL-terminated error text when capacity is nonzero. create transfers a context
   only on success; destroy must not throw. Input pointers are borrowed only for
   the duration of the call; retain copies when needed between passes.

   Coordinates and epsilon are in voxel-grid units. Each triangle contains 12
   doubles: three XYZ vertices relative to a triangle-local integral anchor,
   followed by that anchor's three integral grid-local offsets. Each origin
   contains three grid-local voxel indices. Offsets stay separate until overlap.
   coarse outputs one hit byte per triangle/chunk pair and retains triangles.
   prepare retains compacted triangle IDs. detailed uses chunk_count+1 offsets
   into those IDs, and outputs chunk_size*chunk_size*ceil(chunk_size/8) bytes per
   chunk: X fastest, then Y, then groups of eight Z cells packed low-bit first. */
#define VOXEL_BACKEND_ABI 2u
#ifdef _WIN32
#define VOXEL_PLUGIN_EXPORT __declspec(dllexport)
#else
#define VOXEL_PLUGIN_EXPORT __attribute__((visibility("default")))
#endif
#ifdef __cplusplus
extern "C" {
#endif
typedef struct voxel_backend_api {
    uint32_t version;
    uint32_t size;
    int (*create)(int device, void** context, char* error, size_t capacity);
    void (*destroy)(void* context);
    int (*coarse)(void* context, const double* triangles, size_t triangle_values,
                  const int* triangle_ids, size_t pair_count, const int* origins,
                  int chunk_size, double epsilon, unsigned char* hits, char* error, size_t capacity);
    int (*prepare)(void* context, const int* triangle_ids, size_t id_count, char* error, size_t capacity);
    int (*detailed)(void* context, const int* offsets, size_t offset_count,
                    const int* origins, int chunk_size, double epsilon,
                    unsigned char* occupancy, size_t occupancy_bytes, char* error, size_t capacity);
} voxel_backend_api;
typedef const voxel_backend_api* (*voxel_backend_get_api_fn)(uint32_t version);
#ifdef __cplusplus
}
#endif
#endif
