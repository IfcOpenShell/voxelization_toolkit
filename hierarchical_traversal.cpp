#include "hierarchical_traversal.h"
#include "triangle_voxelizer.h"
#include "traversal.h"
#include "polyfill.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>

namespace {
using grid_index = vec_n<3, size_t>;

template<class Fn> void neighbours(const grid_index& p, const grid_index& extents, Fn fn) {
    for (int axis = 0; axis < 3; ++axis) {
        if (p.get(axis) > 0) { auto q = p; --q.get(axis); fn(q); }
        if (p.get(axis)+1 < extents.get(axis)) { auto q = p; ++q.get(axis); fn(q); }
    }
}

template<class Fn> void face(const grid_index& chunk, size_t cs, int axis, int side, Fn fn) {
    for (size_t u = 0; u < cs; ++u)
        for (size_t v = 0; v < cs; ++v) {
            auto p = chunk*cs;
            p.get(axis) += side ? cs-1 : 0;
            p.get((axis+1)%3) += u;
            p.get((axis+2)%3) += v;
            fn(p);
        }
}

size_t multiply(size_t a, size_t b) {
    if (b && a > std::numeric_limits<size_t>::max()/b)
        throw std::overflow_error("Hierarchical traversal grid is too large");
    return a*b;
}

std::unique_ptr<chunked_voxel_storage> finer_grid(const chunked_voxel_storage& parent, size_t factor) {
    auto counts = parent.num_chunks();
    auto offset = parent.grid_offset();
    for (int a = 0; a < 3; ++a) {
        counts.get(a) = multiply(counts.get(a),factor);
        multiply(counts.get(a),parent.chunk_size());
        const long double next = static_cast<long double>(offset.get(a))*factor;
        if (next < std::numeric_limits<long>::min() || next > std::numeric_limits<long>::max())
            throw std::overflow_error("Hierarchical traversal grid offset overflow");
        offset.get(a) = static_cast<long>(next);
    }
    multiply(multiply(multiply(counts.get(0),counts.get(1)),counts.get(2)),sizeof(voxel_chunk*));
    const double size = parent.voxel_size()/factor;
    if (!std::isfinite(size) || size <= 0.) throw std::overflow_error("Invalid refined voxel size");
    return std::make_unique<chunked_voxel_storage>(offset,size,parent.chunk_size(),counts);
}

struct level {
    std::unique_ptr<chunked_voxel_storage> exterior;
    std::vector<grid_index> chunks;
};

// A null fine chunk inherits its coarse classification. This supplies boundary
// conditions across holes in the refined domain without traversing those holes.
bool known_exterior(const std::vector<level>& history, size_t at, grid_index p, size_t factor) {
    for (;;) {
        const auto& grid = *history[at].exterior;
        if ((p >= grid.extents()).any()) return false;
        if (!at || grid.get_chunk(p/grid.chunk_size())) return grid.Get(p);
        p = p/factor;
        --at;
    }
}

// CPU counterpart for the existing algorithm. Restrict the existing triangle/box
// predicate to preallocated domain chunks; never rasterize the whole fine grid.
void rasterize(const std::vector<voxel_triangle>& triangles, chunked_voxel_storage& barrier,
               const chunked_voxel_storage& domain, double epsilon) {
    const size_t cs = barrier.chunk_size();
    const double size = barrier.voxel_size();
    const auto extent = barrier.extents();
    double half[3] = {size/2+epsilon,size/2+epsilon,size/2+epsilon};
    for (const auto& triangle : triangles) {
        grid_index lo, hi;
        bool outside = false;
        for (int a = 0; a < 3; ++a) {
            const double low = (std::min({triangle[a],triangle[3+a],triangle[6+a]})-barrier.origin().get(a)-epsilon)/size;
            const double high = (std::max({triangle[a],triangle[3+a],triangle[6+a]})-barrier.origin().get(a)+epsilon)/size;
            if (high < 0 || low > double(extent.get(a))) { outside = true; break; }
            lo.get(a) = size_t(std::max(0.,std::ceil(low)-1.));
            hi.get(a) = size_t(std::min(double(extent.get(a)-1),std::floor(high)));
        }
        if (outside) continue;
        const auto first = lo/cs, last = hi/cs;
        double vertices[3][3];
        for (int i = 0; i < 3; ++i) for (int a = 0; a < 3; ++a) vertices[i][a] = triangle[3*i+a];
        for (size_t z = first.get(2); z <= last.get(2); ++z)
            for (size_t y = first.get(1); y <= last.get(1); ++y)
                for (size_t x = first.get(0); x <= last.get(0); ++x) {
                    const auto c = make_vec(x,y,z);
                    if (!domain.get_chunk(c)) continue;
                    const auto begin = lo.maximum(c*cs);
                    const auto end = hi.minimum((c+size_t(1))*cs-size_t(1));
                    for (size_t k = begin.get(2); k <= end.get(2); ++k)
                        for (size_t j = begin.get(1); j <= end.get(1); ++j)
                            for (size_t i = begin.get(0); i <= end.get(0); ++i) {
                                const auto p = make_vec(i,j,k);
                                if (barrier.Get(p)) continue;
                                double center[3];
                                barrier.GetCenter(i,j,k,center[0],center[1],center[2]);
                                if (triBoxOverlap(center,half,vertices)) barrier.Set(p);
                            }
                }
    }
}
}

std::unique_ptr<chunked_voxel_storage> hierarchical_traversal(
    const std::vector<voxel_triangle>& triangles, chunked_voxel_storage& input,
    chunked_voxel_storage& seeds, const hierarchical_traversal_options& options) {
    if (options.factor < 2 || options.factor > size_t(std::numeric_limits<int>::max()))
        throw std::invalid_argument("Refinement factor must be an integer of at least two");
    if (!std::isfinite(options.epsilon) || options.epsilon < 0.)
        throw std::invalid_argument("Invalid hierarchical traversal epsilon");
    if (input.base()) throw std::invalid_argument("Hierarchical traversal requires an owning input grid");
    for (const auto& t : triangles) for (double v : t)
        if (!std::isfinite(v)) throw std::invalid_argument("Non-finite triangle coordinate");

    bit_t bits;
    std::unique_ptr<chunked_voxel_storage> aligned_seeds(input.empty_copy_as(&bits));
    std::vector<grid_index> original_seeds;
    for (auto p : seeds) {
        grid_index q;
        for (int a = 0; a < 3; ++a) {
            const double world = seeds.origin().get(a)+(double(p.get(a))+0.5)*seeds.voxel_size();
            const double coordinate = std::floor((world-input.origin().get(a))/input.voxel_size());
            if (!std::isfinite(coordinate) || coordinate < 0. || coordinate >= double(input.extents().get(a)))
                throw std::invalid_argument("Exterior seed is outside the input grid");
            q.get(a) = size_t(coordinate);
        }
        if (input.Get(q)) throw std::invalid_argument("Exterior seed lies on the voxelized barrier");
        aligned_seeds->Set(q);
        original_seeds.push_back(q);
    }
    if (original_seeds.empty()) throw std::invalid_argument("Hierarchical traversal requires an exterior seed");

    std::vector<level> history;
    level coarse;
    coarse.exterior.reset(input.empty_copy_as(&bits));
    visitor<6> visit;
    visit([&](const tagged_index& p) {
        if (p.which == tagged_index::CHUNK) coarse.exterior->create_constant(p.pos,1);
        else coarse.exterior->Set(p.pos);
    },&input,aligned_seeds.get());
    const auto counts = input.num_chunks();
    for (size_t z = 0; z < counts.get(2); ++z)
        for (size_t y = 0; y < counts.get(1); ++y)
            for (size_t x = 0; x < counts.get(0); ++x) coarse.chunks.push_back(make_vec(x,y,z));
    history.push_back(std::move(coarse));

    std::unique_ptr<triangle_voxelizer> portable;
    if (options.levels && options.voxelizer.algorithm == voxelizer_algorithm::two_pass)
        portable = std::make_unique<triangle_voxelizer>(options.voxelizer);
    size_t scale = 1;
    const size_t cs = input.chunk_size(), capacity = multiply(multiply(cs,cs),cs);

    for (size_t iteration = 0; iteration < options.levels; ++iteration) {
        const auto& parent = *history.back().exterior;
        const auto extent = parent.extents();
        std::vector<grid_index> selected;
        for (const auto& c : history.back().chunks) {
            const auto chunk = parent.get_chunk(c);
            const auto reached = chunk ? chunk->count() : 0;
            bool refine = reached > 0 && reached < capacity;
            if (!reached) {
                // Include the zero-visited side of a chunk-aligned interface.
                for (int axis = 0; axis < 3 && !refine; ++axis)
                    for (int side = 0; side < 2 && !refine; ++side)
                        face(c,cs,axis,side,[&](grid_index p) {
                            if (refine || (!side && !p.get(axis)) || (side && p.get(axis)+1 == extent.get(axis))) return;
                            if (side) ++p.get(axis); else --p.get(axis);
                            refine = known_exterior(history,history.size()-1,p,options.factor);
                        });
            }
            if (refine) selected.push_back(c);
        }

        level fine;
        fine.exterior = finer_grid(parent,options.factor);
        scale = multiply(scale,options.factor);
        for (const auto& c : selected)
            for (size_t z = 0; z < options.factor; ++z)
                for (size_t y = 0; y < options.factor; ++y)
                    for (size_t x = 0; x < options.factor; ++x) {
                        const auto child = c*options.factor+make_vec(x,y,z);
                        fine.chunks.push_back(child);
                        fine.exterior->ensure_continuous_chunk(child);
                    }
        if (fine.chunks.empty()) return std::move(fine.exterior);
        std::unique_ptr<chunked_voxel_storage> barrier(fine.exterior->empty_copy());
        for (const auto& c : fine.chunks) barrier->ensure_continuous_chunk(c);
        if (portable) portable->Convert(triangles,*barrier,options.epsilon,fine.exterior.get());
        else rasterize(triangles,*barrier,*fine.exterior,options.epsilon);

        auto& exterior = *fine.exterior;
        const auto fine_extent = exterior.extents();
        std::deque<grid_index> queue;
        auto enqueue = [&](const grid_index& p) {
            if (!exterior.get_chunk(p/cs) || barrier->Get(p) || exterior.Get(p)) return;
            exterior.Set(p); // Mark on insertion; never queue a voxel twice.
            queue.push_back(p);
        };
        // Only domain faces bordering a certified exterior region supply seeds.
        // Neighbours in another active fine chunk are handled by the traversal.
        for (const auto& c : fine.chunks)
            for (int axis = 0; axis < 3; ++axis)
                for (int side = 0; side < 2; ++side)
                    face(c,cs,axis,side,[&](const grid_index& p) {
                        if ((!side && !p.get(axis)) || (side && p.get(axis)+1 == fine_extent.get(axis))) return;
                        auto q = p;
                        if (side) ++q.get(axis); else --q.get(axis);
                        if (!exterior.get_chunk(q/cs) && known_exterior(history,history.size()-1,q/options.factor,options.factor))
                            enqueue(p);
                    });
        // If the original exterior point itself is refined, retain that anchor.
        for (const auto& p : original_seeds) enqueue(p*scale+scale/size_t(2));
        while (!queue.empty()) {
            const auto p = queue.front(); queue.pop_front();
            neighbours(p,fine_extent,enqueue);
        }
        history.push_back(std::move(fine));
    }
    return std::move(history.back().exterior);
}
