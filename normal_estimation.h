// This file was generated with the assistance of an AI coding tool.

#ifndef VOXEL_NORMAL_ESTIMATION_H
#define VOXEL_NORMAL_ESTIMATION_H
#include "operation_progress.h"

#include "traversal.h"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <atomic>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <thread>
#include <vector>

namespace voxel_normals {
using packed_normal = normal_and_curvature<int16_t>;
enum class neighbourhood { topological, window };

// Seed-relative integer coordinates keep moments well conditioned even when
// the grid is far from the origin. No Nx3 Eigen matrices are needed.
struct moments {
    size_t count = 0;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d second = Eigen::Matrix3d::Zero();
    void add(double x, double y, double z) {
        const Eigen::Vector3d p(x,y,z);
        ++count;
        sum += p;
        second.selfadjointView<Eigen::Lower>().rankUpdate(p);
    }
    template<bool Eigenvalues> auto evaluate(double spacing=1.) const {
        using value_type=std::conditional_t<Eigenvalues,eigenvalues_t::storage_type,packed_normal>;
        value_type result{};
        if constexpr(Eigenvalues) result=value_type::occupied({0,0,0});
        else result.nxyz_curv={0,0,0,32766};
        if(count<2) return result;
        Eigen::Matrix3d covariance=second.selfadjointView<Eigen::Lower>();
        covariance-=sum*sum.transpose()/double(count);
        const double trace=covariance.trace();
        if(!(trace>0) || !std::isfinite(trace)) return result;
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance,
            Eigenvalues?Eigen::EigenvaluesOnly:Eigen::ComputeEigenvectors);
        if(eig.info()!=Eigen::Success) return result;
        if constexpr(Eigenvalues) {
            for(int i=0;i<3;++i) result.components[i]=float(std::max(0.,eig.eigenvalues()[i])*spacing*spacing/double(count));
            // Clamp roundoff negatives but retain all-zero samples as occupied.
            result=value_type::occupied(result.components);
        } else {
            const auto n=eig.eigenvectors().col(0).normalized();
            const double curvature=std::clamp(eig.eigenvalues()[0]/trace,0.,1.);
            result.nxyz_curv={int16_t(n.x()*32766),int16_t(n.y()*32766),int16_t(n.z()*32766),int16_t(curvature*32766)};
        }
        return result;
    }
    packed_normal normal() const { return evaluate<false>(); }
    eigenvalues_t::storage_type eigenvalues(double spacing) const { return evaluate<true>(spacing); }

};

// Axis-aligned cube: includes occupied samples across gaps and disconnected
// components. Radius is measured in voxels, including the seed and both ends.
inline moments window_moments(chunked_voxel_storage* grid,const vec_n<3,size_t>& seed,int radius) {
    moments result;
    const auto extents=grid->extents();
    auto lo=seed,hi=seed;
    for(size_t a=0;a<3;++a) {
        lo.get(a)=seed.get(a)>size_t(radius)?seed.get(a)-radius:0;
        hi.get(a)=seed.get(a)+std::min(size_t(radius),extents.get(a)-1-seed.get(a));
    }
    BEGIN_LOOP_I2(lo,hi)
        if(grid->Get(ijk)) result.add(double(ijk.get(0))-double(seed.get(0)),
            double(ijk.get(1))-double(seed.get(1)),double(ijk.get(2))-double(seed.get(2)));
    END_LOOP;
    return result;
}

inline moments visitor_moments(chunked_voxel_storage* grid, const vec_n<3,size_t>& seed, int depth) {
    moments result;
    visitor<26> traversal;
    traversal.max_depth = depth;
    traversal([&](const tagged_index& p) {
        result.add(double(p.pos.get(0))-double(seed.get(0)),
            double(p.pos.get(1))-double(seed.get(1)),double(p.pos.get(2))-double(seed.get(2)));
    }, grid, seed);
    return result;
}

// A reusable, bounded Dijkstra scratch pad replaces visitor's per-seed full
// chunk-table scan, visited voxel grid and allocating multiset queue. Distances
// remain sums of 1, sqrt(2), sqrt(3), not BFS steps or Euclidean distance.
class local_neighbourhood {
    struct node { double distance; size_t index; };
    struct farther { bool operator()(const node& a,const node& b) const { return a.distance > b.distance; } };
    int radius_, side_;
    size_t cells_;
    std::vector<uint8_t> occupancy_;
    std::vector<double> distances_;
    std::vector<node> queue_;
    std::array<double,4> lengths_{0.,1.,std::sqrt(2.),std::sqrt(3.)};
public:
    explicit local_neighbourhood(int radius) : radius_(radius),side_(2*radius+1),
        cells_(size_t(side_)*side_*side_),occupancy_(cells_),distances_(cells_) {
        queue_.reserve(cells_);
    }
    moments gather(chunked_voxel_storage* grid,const vec_n<3,size_t>& seed) {
        moments result;
        const auto extents = grid->extents();
        auto occupied = [&](int x,int y,int z,size_t index) {
            auto& cached = occupancy_[index];
            if (!cached) {
                const int64_t a=int64_t(seed.get(0))+x-radius_, b=int64_t(seed.get(1))+y-radius_, c=int64_t(seed.get(2))+z-radius_;
                const bool valid=a>=0 && b>=0 && c>=0 && uint64_t(a)<extents.get(0) && uint64_t(b)<extents.get(1) && uint64_t(c)<extents.get(2);
                cached = valid && grid->Get(make_vec<size_t>(a,b,c)) ? 2 : 1;
            }
            return cached == 2;
        };
        std::fill(occupancy_.begin(),occupancy_.end(),0);
        std::fill(distances_.begin(),distances_.end(),std::numeric_limits<double>::infinity());
        queue_.clear();
        const size_t center=(size_t(radius_)*side_+radius_)*side_+radius_;
        distances_[center]=0;
        queue_.push_back({0,center});
        while(!queue_.empty()) {
            std::pop_heap(queue_.begin(),queue_.end(),farther{});
            const auto current=queue_.back(); queue_.pop_back();
            if(current.distance > distances_[current.index]) continue;
            const int x=int(current.index % side_), y=int(current.index / side_ % side_), z=int(current.index / (side_*side_));
            result.add(x-radius_,y-radius_,z-radius_);
            for(int dz=-1;dz<=1;++dz) for(int dy=-1;dy<=1;++dy) for(int dx=-1;dx<=1;++dx) {
                const int axes=(dx!=0)+(dy!=0)+(dz!=0);
                if(!axes) continue;
                const double distance=current.distance+lengths_[axes];
                if(distance > double(radius_)+1e-9) continue;
                const int a=x+dx,b=y+dy,c=z+dz;
                if(a<0 || b<0 || c<0 || a>=side_ || b>=side_ || c>=side_) continue;
                const size_t index=(size_t(c)*side_+b)*side_+a;
                if(distance >= distances_[index] || !occupied(a,b,c,index)) continue;
                distances_[index]=distance;
                queue_.push_back({distance,index});
                std::push_heap(queue_.begin(),queue_.end(),farther{});
            }
        }
        return result;
    }
};

template<bool Eigenvalues=false>
inline std::unique_ptr<chunked_voxel_storage> estimate(chunked_voxel_storage* grid,int depth,int threads=1,
        neighbourhood mode=neighbourhood::topological) {
    if(depth < 0) throw std::invalid_argument("Normal estimation depth must be nonnegative");
    if(threads < 1) throw std::invalid_argument("Normal estimation threads must be positive");
    using format_type=std::conditional_t<Eigenvalues,eigenvalues_t,normal_and_curvature_t>;
    using value_type=typename format_type::storage_type;
    format_type format;
    std::unique_ptr<chunked_voxel_storage> result(grid->empty_copy_as(&format));
    auto compute = [&](const vec_n<3,size_t>& seed,local_neighbourhood& scratch) {
        const auto samples=mode==neighbourhood::window ? window_moments(grid,seed,depth) :
            (depth<=16 ? scratch.gather(grid,seed) : visitor_moments(grid,seed,depth));
        if constexpr(Eigenvalues) return samples.eigenvalues(grid->voxel_size());
        else return samples.normal();
    };
    voxel_progress::reporter progress(Eigenvalues ? "eigenvalues" : "normals",grid->count());
    if(threads==1) {
        size_t completed=0;
        local_neighbourhood scratch(std::min(depth,16));
        for(const auto seed:*grid) { auto value=compute(seed,scratch); result->Set(seed,&value); progress.update(++completed); }
    } else {
        // Workers only read input and write disjoint output-array elements.
        // Commit grid writes serially: Set may allocate chunks/update bounds.
        std::vector<vec_n<3,size_t>> seeds;
        seeds.reserve(grid->count());
        for(const auto seed:*grid) seeds.push_back(seed);
        std::vector<value_type> values(seeds.size());
        const size_t workers=std::min(size_t(threads),seeds.size());
        std::vector<std::thread> pool;
        std::atomic<size_t> completed{0};
        for(size_t t=0;t<workers;++t) pool.emplace_back([&,t] {
            local_neighbourhood scratch(std::min(depth,16));
            for(size_t i=seeds.size()*t/workers;i<seeds.size()*(t+1)/workers;++i) {
                values[i]=compute(seeds[i],scratch);
                if((i-seeds.size()*t/workers+1)%256==0) progress.update(completed.fetch_add(256)+256);
            }
        });
        for(auto& thread:pool) thread.join();
        for(size_t i=0;i<seeds.size();++i) result->Set(seeds[i],&values[i]);
    }
    progress.finish();
    return result;
}
}
#endif
