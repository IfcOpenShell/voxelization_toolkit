#include "factory.h"
#include "storage.h"

chunked_voxel_storage* factory::create(double x1, double y1, double z1, double d, int nx, int ny, int nz) {
    return new chunked_voxel_storage(x1, y1, z1, d, nx, ny, nz, chunk_size_);
}