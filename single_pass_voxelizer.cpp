#include "operation_progress.h"
#include "triangle_voxelizer.h"
#include "indexed_geometry.h"
#include "storage.h"
#include <algorithm>
#include <cmath>

namespace {
#define VOXEL_KERNEL_INLINE inline
#include "kernels/triangle_overlap.h"
#undef VOXEL_KERNEL_INLINE
}

// Triangle-by-triangle rasterization, allocating chunks when a hit is found.
void rasterize_single_pass(std::span<const std::array<std::array<double, 3>, 3>> triangles, chunked_voxel_storage& barrier,
               double epsilon, const chunked_voxel_storage* domain) {
    rasterize_single_pass(indexed_triangle_source(triangles),barrier,epsilon,domain);
}
void rasterize_single_pass(const indexed_triangle_source& triangles,chunked_voxel_storage& barrier,
               double epsilon,const chunked_voxel_storage* domain) {
    if (!std::isfinite(epsilon) || epsilon < 0) throw std::invalid_argument("Invalid voxelizer epsilon");
    triangles.for_each([&](const std::array<std::array<double, 3>, 3>& triangle) { for (const auto& vertex : triangle) for (double v : vertex)
        if (!std::isfinite(v)) throw std::invalid_argument("Triangle coordinates must be finite");
    });
    voxel_progress::reporter progress("rasterize",triangles.size());
    size_t processed=0;
    const size_t cs = barrier.chunk_size();
    const double size = barrier.voxel_size();
    const auto extent = barrier.extents();
    const double e = epsilon / size;
    if (!std::isfinite(e)) throw std::invalid_argument("Invalid voxelizer epsilon in voxel units");
    triangles.for_each([&](const std::array<std::array<double, 3>, 3>& triangle) {
        progress.update(processed++);
        double normalized[VOXEL_TRIANGLE_VALUES],anchor[3];
        for (int a=0;a<3;++a) {
            anchor[a]=std::floor(triangle[0][a]/size);
            normalized[9+a]=anchor[a]-double(barrier.grid_offset().get(a))*double(cs);
        }
        for (int i = 0; i < 3; ++i) for (int a = 0; a < 3; ++a) {
            normalized[3*i+a] = triangle[i][a]/size - anchor[a];
            if (!std::isfinite(normalized[3*i+a])) throw std::invalid_argument("Non-finite triangle coordinate");
        }
        vec_n<3,size_t> lo, hi;
        bool outside = false;
        for (int a = 0; a < 3; ++a) {
            const double low = normalized[9+a]+std::floor(std::min({normalized[a],normalized[3+a],normalized[6+a]})-e);
            const double high = normalized[9+a]+std::floor(std::max({normalized[a],normalized[3+a],normalized[6+a]})+e);
            if (high < 0 || low >= double(extent.get(a))) { outside = true; break; }
            lo.get(a) = size_t(std::max(0.,std::floor(low)));
            hi.get(a) = size_t(std::min(double(extent.get(a)-1),std::floor(high)));
        }
        if (outside) return;
        const auto first = lo/cs, last = hi/cs;
        for (size_t z = first.get(2); z <= last.get(2); ++z)
            for (size_t y = first.get(1); y <= last.get(1); ++y)
                for (size_t x = first.get(0); x <= last.get(0); ++x) {
                    const auto c = make_vec(x,y,z);
                    if (domain && !domain->get_chunk(c)) continue;
                    const auto begin = lo.maximum(c*cs);
                    const auto end = hi.minimum((c+size_t(1))*cs-size_t(1));
                    for (size_t k = begin.get(2); k <= end.get(2); ++k)
                        for (size_t j = begin.get(1); j <= end.get(1); ++j)
                            for (size_t i = begin.get(0); i <= end.get(0); ++i) {
                                const auto p = make_vec(i,j,k);
                                if (barrier.Get(p)) continue;
                                if (overlaps(normalized,0,double(i)+.5,double(j)+.5,double(k)+.5,.5+e)) barrier.Set(p);
                            }
                }
    });
    progress.finish();
}
