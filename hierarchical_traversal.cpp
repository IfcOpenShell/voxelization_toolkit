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


}

std::unique_ptr<chunked_voxel_storage> hierarchical_traversal(
    std::span<const std::array<std::array<double, 3>, 3>> triangles, chunked_voxel_storage& input,
    chunked_voxel_storage& seeds, const hierarchical_traversal_options& options) {
    if (options.factor < 2 || options.factor > size_t(std::numeric_limits<int>::max()))
        throw std::invalid_argument("Refinement factor must be an integer of at least two");
    if (!std::isfinite(options.epsilon) || options.epsilon < 0.)
        throw std::invalid_argument("Invalid hierarchical traversal epsilon");
    if (input.base()) throw std::invalid_argument("Hierarchical traversal requires an owning input grid");
    if (!options.ranges.empty()) validate_indexed_ranges(options.ranges,triangles.size());
    if (options.statistics) options.statistics->levels.clear();
    for (const auto& t : triangles) for (const auto& vertex : t) for (double v : vertex)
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
    if (options.levels && options.voxelizer.execution_mode == voxelizer_execution_mode::two_pass)
        portable = std::make_unique<triangle_voxelizer>(options.voxelizer);
    size_t scale = 1;
    const size_t cs = input.chunk_size(), capacity = multiply(multiply(cs,cs),cs);
    indexed_range_mask active_ranges(options.ranges.size());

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
                        // A zero primitive records the domain without a dense payload.
                        // Traversal materializes it only when an exterior cell is reached.
                        fine.exterior->create_constant(child,0);
                    }
        hierarchical_refinement_statistics statistics;
        statistics.input_ranges=active_ranges.count();statistics.domain_chunks=fine.chunks.size();
        if (fine.chunks.empty()) {
            if(options.statistics) options.statistics->levels.push_back(statistics);
            return std::move(fine.exterior);
        }
        indexed_triangle_source fine_triangles(triangles);
        if(!options.ranges.empty()) {
            // Domains are nested. A disabled component/range bit stays clear;
            // no triangle payload or range-ID array is compacted between levels.
            size_t triangle_count=0;
            active_ranges.for_each_enabled([&](size_t id) {
                const auto& range=options.ranges[id];
                if(!range.intersects_domain(*fine.exterior,options.epsilon,options.voxelizer.execution_mode)) {
                    active_ranges.disable(id);return;
                }
                triangle_count+=range.count();
            });
            // One borrowed stream and one global executor call, never one call
            // per product. Avoid an intermediate world-coordinate packing copy.
            if(triangle_count!=triangles.size())
                fine_triangles=indexed_triangle_source(triangles,options.ranges,active_ranges.words());
        }
        statistics.active_ranges=active_ranges.count();statistics.active_triangles=fine_triangles.size();
        if(options.statistics) options.statistics->levels.push_back(statistics);
        std::unique_ptr<chunked_voxel_storage> barrier(fine.exterior->empty_copy());
        // The domain lives in fine.exterior. Empty barrier chunks remain null;
        // the voxelizer allocates only chunks touched by the original triangles.
        if (portable) portable->Convert(fine_triangles,*barrier,options.epsilon,fine.exterior.get());
        else rasterize_single_pass(fine_triangles,*barrier,options.epsilon,fine.exterior.get());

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
