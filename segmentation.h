// This file was generated with the assistance of an AI coding tool.

#ifndef VOXEL_SEGMENTATION_H
#define VOXEL_SEGMENTATION_H
#include "operation_progress.h"
#include "storage.h"
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

namespace voxel_segments {
using packed_normal=normal_and_curvature<int16_t>;
struct seed_record { vec_n<3,size_t> position; int16_t curvature; };

// Clamp before converting to int, including the no-values-pass sentinel.
inline int curvature_cutoff(double maximum) {
    return int(std::clamp(std::floor(maximum*32766.),-32769.,32767.));
}

template<class Fn> void for_each_normal(chunked_voxel_storage* grid,Fn&& fn) {
    // A bounds view shares chunks outside its iterator's slice.
    if(grid->base()) {
        for(const auto p:*grid) { packed_normal value;grid->Get(p,&value);fn(p,value); }
        return;
    }
    const auto n=grid->num_chunks(); const size_t cs=grid->chunk_size();
    for(size_t x=0;x<n.get(0);++x) for(size_t y=0;y<n.get(1);++y) for(size_t z=0;z<n.get(2);++z) {
        auto* chunk=grid->get_chunk(make_vec(x,y,z));
        if(!chunk || !chunk->count()) continue;
        for(size_t a=0;a<cs;++a) for(size_t b=0;b<cs;++b) for(size_t c=0;c<cs;++c) {
            packed_normal value;chunk->Get(make_vec(a,b,c),&value);
            if(value) fn(make_vec(x*cs+a,y*cs+b,z*cs+c),value);
        }
    }
}

inline std::vector<seed_record> gather_seeds(chunked_voxel_storage* grid,int cutoff) {
    std::vector<seed_record> seeds;seeds.reserve(grid->count());
    for_each_normal(grid,[&](const auto& p,const packed_normal& value) {
        if(value.nxyz_curv[3]<=cutoff) seeds.push_back({p,value.nxyz_curv[3]});
    });
    return seeds;
}
inline std::vector<size_t> seed_order(const std::vector<seed_record>& seeds) {
    std::vector<size_t> counts(65536,0),order(seeds.size());
    for(const auto& seed:seeds) ++counts[int(seed.curvature)+32768];
    size_t offset=0;
    for(auto& count:counts) { const auto n=count;count=offset;offset+=n; }
    for(size_t i=0;i<seeds.size();++i) order[counts[int(seeds[i].curvature)+32768]++]=i;
    return order;
}

inline bool within_angle(const normal_and_curvature<float>& seed,const packed_normal& candidate,double cosine) {
    const auto value=candidate.convert<float>();
    Eigen::Map<const Eigen::Vector3f> a(seed.nxyz_curv.data()),b(value.nxyz_curv.data());
    return double(std::abs(a.dot(b)))>=cosine;
}

inline std::unique_ptr<chunked_voxel_storage> segment(chunked_voxel_storage* grid,double angle=.1,double maximum=.01,int connectedness=26) {
    if(!grid->has_value_type(normal_and_curvature_t{})) throw std::invalid_argument("Expected normal and curvature voxel type");
    if(connectedness!=6 && connectedness!=26) throw std::invalid_argument("Connectedness should be 6 or 26");
    if(!std::isfinite(angle) || angle<0 || !std::isfinite(maximum)) throw std::invalid_argument("Segmentation tolerances must be finite and angle nonnegative");
    const int cutoff=curvature_cutoff(maximum);
    voxel_progress::reporter preparation("seeds",1,0,.1);
    const auto seeds=gather_seeds(grid,cutoff);
    const auto order=seed_order(seeds);
    preparation.finish();
    voxel_progress::reporter progress("region_growth",seeds.size(),.1,1);
    size_t completed=0;
    voxel_uint32_t format;
    std::unique_ptr<chunked_voxel_storage> result(grid->empty_copy_as(&format));
    const auto extents=grid->extents();
    // Absolute dot products accept every orientation at angles >= pi/2.
    const double cosine=angle>=std::acos(0.) ? 0. : std::cos(angle);
    std::vector<vec_n<3,size_t>> queue;
    queue.reserve(std::min(seeds.size(),size_t(65536)));
    uint32_t component=0;
    for(const auto id:order) {
        const auto seed=seeds[id].position;
        if(result->Get(seed)) continue;
        if(component==UINT32_MAX) throw std::overflow_error("Too many segments");
        ++component;
        packed_normal packed;grid->Get(seed,&packed);
        const auto reference=packed.convert<float>();
        // Always claim the seed, even if quantization makes its self-dot < 1.
        queue.clear();queue.push_back(seed);result->Set(seed,&component);
        // Claim accepted cells at enqueue time. Each claimed cell is expanded
        // once; rejected cells remain available to another segment's seed.
        for(size_t head=0;head<queue.size();++head) {
            progress.update(++completed);
            const auto p=queue[head];
            for(int dx=-1;dx<=1;++dx) for(int dy=-1;dy<=1;++dy) for(int dz=-1;dz<=1;++dz) {
                const int axes=(dx!=0)+(dy!=0)+(dz!=0);
                if(!axes || (connectedness==6 && axes!=1)) continue;
                const int64_t x=int64_t(p.get(0))+dx,y=int64_t(p.get(1))+dy,z=int64_t(p.get(2))+dz;
                if(x<0 || y<0 || z<0 || uint64_t(x)>=extents.get(0) || uint64_t(y)>=extents.get(1) || uint64_t(z)>=extents.get(2)) continue;
                const auto q=make_vec<size_t>(x,y,z);
                if(result->Get(q)) continue;
                packed_normal value;grid->Get(q,&value);
                if(!value || value.nxyz_curv[3]>cutoff || !within_angle(reference,value,cosine)) continue;
                result->Set(q,&component);queue.push_back(q);
            }
        }
    }
    progress.finish();
    return result;
}
}
#endif
